"""Client WebSocket DÉDIÉ vers `/ws/calib` — assistant d'étalonnage.

Pourquoi une troisième socket plutôt qu'un ajout à `/ws/gimbal` : une vignette
d'aperçu fait ~50 ko et il en part deux par tick. Le broadcast gimbal est
séquentiel à 50 Hz et `camera_state` y est répété à chaque tick de rapport ; y
greffer ce trafic est exactement la faute que `depth_link.py` a été écrit pour
éviter. Le squelette réseau (thread daemon → asyncio → reconnexion à `RETRY_S` →
journalisation à débit limité) est recopié de `depth_link.py`, qui l'a éprouvé.

Trois règles, reprises telles quelles :

  * **aucune file** — un aperçu en retard est perdu, jamais accumulé ;
  * **rien n'est émis quand personne ne regarde** — le serveur tient le compte
    d'abonnés à jour, et hors session d'étalonnage il n'y a ni détection ni
    encodage, donc aucun coût CPU sur le publisher ;
  * **le serveur ne décode jamais une image** — la détection vit ici, où cv2 est
    déjà présent. `server.py` ne manipule que des listes de points 2D.

Ce module est utilisé par les DEUX publishers (`mediamtx_publisher.py` en rôle
`calib_color`, `depth_publisher.py` en rôle `calib_depth`). C'est délibéré : les
caméras GigE s'ouvrent en accès exclusif (CALIBRATION.md §1.3), donc un
processus d'étalonnage séparé devrait les arracher aux publishers — et couperait
le flux vidéo au moment précis où l'opérateur en a besoin pour viser.
"""
import asyncio
import json
import logging
import os
import struct
import threading
import time

import aiohttp
import cv2
import numpy as np

from calib import calib_detect

logger = logging.getLogger("calib_link")

RETRY_S = 1.0                  # même valeur que depth_link.py / server_link.py
FAIL_LOG_EVERY_S = 60.0

# Cadence des aperçus. 3 Hz suffit à viser une mire tenue à la main, et chaque
# tick coûte une détection pleine résolution sur chacun des deux publishers.
PREVIEW_HZ = float(os.environ.get("CALIB_PREVIEW_HZ", "3") or 3)

# Géométrie de la mire. Ce sont les valeurs de `capture_metadata.json`, donc du
# carton réellement imprimé : 8×5 coins INTÉRIEURS pour 9×6 cases de 40 mm.
# Expédiées dans le `hello` pour que le serveur puisse refuser une session où
# les deux publishers ne parleraient pas de la même mire.
ROWS = int(os.environ.get("CALIB_ROWS", "8") or 8)
COLS = int(os.environ.get("CALIB_COLS", "5") or 5)
FIELD_SIZE_MM = float(os.environ.get("CALIB_FIELD_SIZE_MM", "40") or 40)

# §6.2 : trois frames consécutives, et rejet si un coin dérive de plus de
# 0,3 px. Les deux caméras tournent librement dans deux process sans trigger
# commun ; on ne peut pas mesurer leur désynchronisation, mais on peut refuser
# une pose prise pendant que la mire bougeait, ce qui protège de la même erreur.
CAPTURE_FRAMES = 3
MAX_DRIFT_PX = float(os.environ.get("CALIB_MAX_DRIFT_PX", "0.3") or 0.3)

# Délai de garde d'une capture. Au-delà, le serveur considère la pose perdue.
CAPTURE_TIMEOUT_S = 4.0

# --- Protocole d'aperçu ------------------------------------------------------
#
# En-tête de 14 octets, little-endian, suivi d'un JPEG. Le facteur d'échelle
# voyage DANS l'en-tête, et non dans un message d'accompagnement, pour la même
# raison que les intrinsèques voyagent dans chaque frame de profondeur : un
# onglet qui se connecte en cours de session rend sa première vignette sans état
# de handshake, et un changement de résolution est auto-descriptif. Sans lui, un
# frontend qui supposerait l'échelle 1 dessinerait les coins hors de l'image
# sans qu'aucune erreur ne le signale.
PREVIEW_MAGIC = b"CALP"
PREVIEW_VERSION = 1
PREVIEW_HEADER_FMT = "<4sBBBBHf"
PREVIEW_HEADER_SIZE = struct.calcsize(PREVIEW_HEADER_FMT)
assert PREVIEW_HEADER_SIZE == 14, PREVIEW_HEADER_SIZE

ROLE_IDS = {"calib_color": 1, "calib_depth": 2}


def pack_preview(role, seq, scale, found, jpeg):
    return struct.pack(PREVIEW_HEADER_FMT, PREVIEW_MAGIC, PREVIEW_VERSION,
                       ROLE_IDS.get(role, 0), 1 if found else 0, 0,
                       seq & 0xFFFF, float(scale)) + jpeg


def unpack_preview(buf):
    """Miroir de `pack_preview`, pour les tests et le miroir TypeScript. Rend
    `None` si la signature ou la version ne correspond pas — la charnière de
    compatibilité, comme `depth_link.unpack_header`."""
    if len(buf) < PREVIEW_HEADER_SIZE:
        return None
    magic, version, role, found, _res, seq, scale = struct.unpack(
        PREVIEW_HEADER_FMT, buf[:PREVIEW_HEADER_SIZE])
    if magic != PREVIEW_MAGIC or version != PREVIEW_VERSION:
        return None
    names = {v: k for k, v in ROLE_IDS.items()}
    return {"role": names.get(role), "found": bool(found), "seq": seq,
            "scale": scale, "jpeg": buf[PREVIEW_HEADER_SIZE:]}


class CalibLink:
    """Pousse aperçus et poses détectées de `source` vers `/ws/calib`.

    `source` doit exposer `describe_device()`, `read_gray_stamped()` et, si elle
    en a besoin, `select_pose()` / `enter_calibration_mode()` /
    `exit_calibration_mode()` — voir `calib_replay.FixtureCalibSource` pour
    l'implémentation de référence.
    """

    def __init__(self, url, role, source, hz=PREVIEW_HZ):
        if role not in ROLE_IDS:
            raise ValueError("Rôle d'étalonnage inconnu : %r" % (role,))
        self._url = url
        self._role = role
        self._source = source
        self._period = 1.0 / float(hz or PREVIEW_HZ)
        self._running = False
        self._thread = None
        self._loop = None
        self._stop_evt = None
        self._last_fail_log = 0.0
        self._fail_logged = False
        # Réconciliation AU NIVEAU sur l'identifiant de session, idiome du
        # `_config_seq` de depth_link : entrer deux fois en mode étalonnage
        # rebasculerait les composants de la blaze pour rien.
        self._session_id = None
        self._subscribers = 0
        self._preview_seq = 0

    # --- API -----------------------------------------------------------------

    @property
    def calibrating(self):
        return self._session_id is not None

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._main, name="lien-etalonnage",
                                        daemon=True)
        self._thread.start()
        logger.info("Lien d'étalonnage démarré vers %s (rôle %s)", self._url, self._role)

    def stop(self, timeout=2.0):
        self._running = False
        if self._loop is not None and self._stop_evt is not None:
            try:
                self._loop.call_soon_threadsafe(self._stop_evt.set)
            except RuntimeError:
                pass                          # boucle déjà fermée
        if self._thread is not None:
            self._thread.join(timeout)
        # Sortir du mode étalonnage même si le réseau est tombé : sinon la blaze
        # resterait en Intensity, et le flux de profondeur ne reviendrait jamais
        # — une panne silencieuse bien pire que l'arrêt lui-même.
        self._leave_calibration()
        logger.info("Lien d'étalonnage arrêté (rôle %s)", self._role)

    # --- Thread réseau --------------------------------------------------------

    def _main(self):
        try:
            asyncio.run(self._run())
        except Exception:
            logger.exception("Le thread réseau du lien d'étalonnage s'est arrêté")

    def _log_failure(self, exc):
        now = time.monotonic()
        if not self._fail_logged:
            self._fail_logged = True
            self._last_fail_log = now
            logger.warning("Lien d'étalonnage indisponible (%s) — nouvelle tentative "
                           "chaque %.0fs", exc, RETRY_S)
        elif now - self._last_fail_log > FAIL_LOG_EVERY_S:
            self._last_fail_log = now
            logger.warning("Lien d'étalonnage toujours indisponible (%s)", exc)

    async def _run(self):
        self._loop = asyncio.get_running_loop()
        self._stop_evt = asyncio.Event()
        timeout = aiohttp.ClientTimeout(total=None, sock_connect=3, sock_read=None)
        async with aiohttp.ClientSession(timeout=timeout) as session:
            while self._running and not self._stop_evt.is_set():
                try:
                    async with session.ws_connect(self._url, heartbeat=20) as ws:
                        await ws.send_json({
                            "cmd": "hello", "role": self._role,
                            "device": self._describe(),
                            "board": {"rows": ROWS, "cols": COLS,
                                      "field_size_mm": FIELD_SIZE_MM},
                        })
                        # Le serveur oublie les rôles avec la socket : une
                        # reconnexion en pleine session doit repartir d'un état
                        # propre, pas croire qu'elle est encore en mode
                        # étalonnage d'une session que le serveur a oubliée.
                        self._leave_calibration()
                        self._subscribers = 0
                        if self._fail_logged:
                            logger.info("Lien d'étalonnage rétabli")
                            self._fail_logged = False
                        await self._pump(ws)
                except Exception as exc:
                    self._log_failure(exc)
                if self._running and not self._stop_evt.is_set():
                    try:
                        await asyncio.wait_for(self._stop_evt.wait(), timeout=RETRY_S)
                    except asyncio.TimeoutError:
                        pass

    async def _pump(self, ws):
        rx = asyncio.create_task(self._rx(ws))
        tx = asyncio.create_task(self._tx(ws))
        stop = asyncio.create_task(self._stop_evt.wait())
        try:
            await asyncio.wait({rx, tx, stop}, return_when=asyncio.FIRST_COMPLETED)
        finally:
            for task in (rx, tx, stop):
                task.cancel()
            await asyncio.gather(rx, tx, stop, return_exceptions=True)

    async def _rx(self, ws):
        async for msg in ws:
            if msg.type != aiohttp.WSMsgType.TEXT:
                continue
            try:
                data = json.loads(msg.data)
            except ValueError:
                continue
            cmd = data.get("cmd")
            if cmd == "calib_mode":
                await self._on_mode(ws, data)
            elif cmd == "calib_capture":
                await self._on_capture(ws, data)
            elif cmd == "calib_preview_subscribers":
                self._subscribers = int(data.get("n", 0) or 0)

    async def _on_mode(self, ws, data):
        session_id = data.get("session_id") if data.get("on") else None
        if session_id == self._session_id:
            return                              # réconciliation au niveau
        if session_id is None:
            self._leave_calibration()
            await ws.send_json({"cmd": "calib_status", "role": self._role,
                                "status": "idle"})
            return
        await ws.send_json({"cmd": "calib_status", "role": self._role,
                            "status": "entering"})
        try:
            # La bascule de composant de la blaze prend ~1 s et touche des nœuds
            # GenICam ; hors du thread de boucle, pour que les heartbeats
            # continuent pendant ce temps.
            await asyncio.to_thread(self._enter_calibration)
        except Exception as exc:
            logger.exception("Entrée en mode étalonnage refusée")
            await ws.send_json({"cmd": "calib_status", "role": self._role,
                                "status": "idle", "error": "enter_failed",
                                "detail": str(exc)})
            return
        self._session_id = session_id
        await ws.send_json({"cmd": "calib_status", "role": self._role,
                            "status": "ready"})

    def _enter_calibration(self):
        enter = getattr(self._source, "enter_calibration_mode", None)
        if enter is not None:
            enter()

    def _leave_calibration(self):
        if self._session_id is None:
            return
        self._session_id = None
        leave = getattr(self._source, "exit_calibration_mode", None)
        if leave is None:
            return
        try:
            leave()
        except Exception:
            logger.exception("Échec de la sortie du mode étalonnage")

    # --- Capture d'une pose ---------------------------------------------------

    async def _on_capture(self, ws, data):
        pose_id = int(data.get("pose_id", -1))
        directory = data.get("dir") or ""
        if self._session_id is None:
            await ws.send_json({"cmd": "calib_pose", "role": self._role,
                                "pose_id": pose_id, "ok": False,
                                "reject": "not_calibrating"})
            return
        try:
            pose = await asyncio.wait_for(
                asyncio.to_thread(self._capture_pose, pose_id, directory),
                CAPTURE_TIMEOUT_S)
        except asyncio.TimeoutError:
            pose = {"ok": False, "reject": "timeout"}
        except Exception as exc:
            logger.exception("Échec de la capture de la pose %d", pose_id)
            pose = {"ok": False, "reject": "capture_failed", "detail": str(exc)}
        pose.update({"cmd": "calib_pose", "role": self._role, "pose_id": pose_id})
        await ws.send_json(pose)

    def _capture_pose(self, pose_id, directory):
        """Les trois frames de §6.2, puis l'écriture du PNG. Bloquant, appelé
        dans un thread.

        L'ordre compte : positionner le curseur de la source AVANT de lire, sinon
        une source rejouée servirait la pose précédente et l'appariement
        `color_N` / `blaze_N` serait faux d'un cran — plausible et faux, le
        genre de défaut qui ne se voit qu'à la reprojection.
        """
        select = getattr(self._source, "select_pose", None)
        if select is not None and not select(pose_id):
            return {"ok": False, "reject": "exhausted"}

        # SAISIR D'ABORD, DÉTECTER ENSUITE. Entrelacer la détection entre les
        # saisies étirerait la fenêtre de capture de trois périodes de trame
        # (~150 ms à 20 Hz) à trois fois « période + détection » — or une
        # détection plein cadre coûte plusieurs dizaines de millisecondes, et
        # c'est la LARGEUR DE CETTE FENÊTRE que §6.2 cherche à réduire. Pire, le
        # surcoût est asymétrique : la couleur 1280×1024 détecte bien plus
        # lentement que la blaze 640×480, si bien que l'entrelacement décalait
        # les deux rôles de ~90 ms — au-delà du seuil de 60 ms, et pour une
        # raison entièrement fabriquée par le code de capture.
        frames, stamps = [], []
        seen = set()
        deadline = time.monotonic() + CAPTURE_TIMEOUT_S * 0.75
        while len(frames) < CAPTURE_FRAMES and time.monotonic() < deadline:
            seq, raw, ts_ms = self._source.read_gray_stamped()
            if raw is None or seq in seen:
                time.sleep(0.005)
                continue
            seen.add(seq)
            frames.append(calib_detect.to_u8(raw))
            stamps.append(ts_ms)
        if len(frames) < CAPTURE_FRAMES:
            return {"ok": False, "reject": "no_frames"}

        detections = []
        for gray in frames:
            found, corners = calib_detect.detect(gray, ROWS, COLS, subpix=True)
            if not found:
                return {"ok": False, "reject": "not_found"}
            detections.append(corners)

        drift = max(calib_detect.drift_px(detections[0], other)
                    for other in detections[1:])
        if drift > MAX_DRIFT_PX:
            return {"ok": False, "reject": "drift", "drift_px": drift}

        # Moyenner les trois jeux : c'est le gain sous-pixel que §6.2 attend EN
        # PLUS de la preuve d'immobilité. Saisir trois frames pour n'en garder
        # qu'une paierait le coût sans le bénéfice.
        corners = calib_detect.mean_corners(detections)
        # La frame ÉCRITE est celle du milieu, et le PNG garde le format
        # attendu par `calibration.py`, qui re-détectera depuis le disque. Les
        # coins moyennés servent au guidage de couverture en direct, pas au
        # solveur — qui refait son propre sous-pixel.
        path = None
        if directory:
            prefix = "color" if self._role == "calib_color" else "blaze"
            path = os.path.join(directory, "%s_%d.png" % (prefix, pose_id))
            os.makedirs(directory, exist_ok=True)
            if not cv2.imwrite(path, frames[len(frames) // 2]):
                return {"ok": False, "reject": "write_failed"}

        return {"ok": True, "path": path, "drift_px": drift,
                "ts_ms": stamps[len(stamps) // 2],
                "width": frames[0].shape[1], "height": frames[0].shape[0],
                "corners": [[float(x), float(y)] for x, y in corners]}

    # --- Aperçus --------------------------------------------------------------

    def _describe(self):
        describe = getattr(self._source, "describe_device", None)
        if describe is None:
            return None
        try:
            return describe()
        except Exception:
            logger.exception("Échec de la description de la source d'étalonnage")
            return None

    async def _tx(self, ws):
        while True:
            await asyncio.sleep(self._period)
            if self._session_id is None or self._subscribers <= 0:
                continue
            seq, raw, _ts = self._source.read_gray_stamped()
            if raw is None:
                continue
            try:
                blob, corners, scale, found = await asyncio.to_thread(
                    self._render_preview, raw)
            except Exception:
                logger.exception("Échec de la production d'un aperçu")
                continue
            self._preview_seq += 1
            await ws.send_bytes(pack_preview(self._role, self._preview_seq,
                                             scale, found, blob))
            # Les coins voyagent en TEXT, dans le repère de la VIGNETTE : c'est
            # là que le frontend les dessine, et les convertir côté navigateur
            # ferait dépendre le tracé d'une échelle qu'il aurait à deviner.
            await ws.send_json({"cmd": "calib_corners", "role": self._role,
                                "seq": self._preview_seq, "found": found,
                                "corners": corners})

    def _render_preview(self, raw):
        """Détection sans sous-pixel + vignette JPEG. Bloquant, appelé dans un
        thread : `findChessboardCorners` sur 1280×1024 coûte plusieurs dizaines
        de millisecondes, et la boucle de ce lien doit rester réactive au
        `calib_capture` qui peut arriver à tout moment."""
        gray = calib_detect.to_u8(raw)
        found, corners = calib_detect.detect(gray, ROWS, COLS, subpix=False)
        blob, scale = calib_detect.encode_preview(gray)
        if not found:
            return blob, [], scale, False
        scaled = np.asarray(corners, np.float64) * scale
        return blob, [[float(x), float(y)] for x, y in scaled], scale, True

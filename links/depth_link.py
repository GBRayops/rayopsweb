"""Client WebSocket DÉDIÉ vers `/ws/depth` de `server.py` — profondeur ToF.

Pourquoi un second lien plutôt que `server_link.py` : `Slot._tx` y est câblé
sur `send_json`, et toute la machinerie « participants enregistrés » existe
pour mutualiser UNE socket entre le suivi et les réglages caméra. Ici on veut
exactement l'inverse — un socket séparé, porteur de binaire. Surtout,
`server_link.py` est dans le chemin de production du suivi : y greffer une
branche binaire ferait courir un risque à la seule chose qui fonctionne déjà.
Le squelette réseau (thread daemon → asyncio → reconnexion à RETRY_S →
journalisation d'échec à débit limité) en est en revanche recopié tel quel,
il a fait ses preuves.

Deux règles de conception, toutes deux au service de la latence :

  * **Aucune file, nulle part.** `send_bytes` attend le drain du transport ;
    l'itération suivante relit *la dernière* frame disponible. Un consommateur
    lent perd donc des frames au lieu d'accumuler du retard. Ajouter une
    `Queue` ici transformerait une perte de fraîcheur (bénigne) en latence
    croissante sans borne (le défaut qu'on cherche précisément à éviter).
  * **Rien n'est émis quand personne ne regarde.** Le toggle « nuage de
    points » du HUD est éteint par défaut : le cas courant est zéro abonné, et
    en densité `full` ce serait 12,3 Mo/s brûlés en pure perte. Le serveur
    tient le compte à jour via `depth_subscribers`.
"""
import asyncio
import json
import logging
import struct
import threading
import time

import aiohttp
import numpy as np

logger = logging.getLogger("depth_link")

RETRY_S = 1.0              # même valeur que server_link.py / useGimbalLink.ts
FAIL_LOG_EVERY_S = 60.0
DEFAULT_HZ = 20.0          # = cadence native de la blaze-101

# --- Protocole binaire ------------------------------------------------------
#
# En-tête de 56 octets, little-endian, suivi de cols*rows uint16 (ligne par
# ligne, origine haut-gauche). Voir docs/ et le décodeur miroir dans
# `frontend/src/lib/depthFrame.ts` — TOUTE modification doit toucher les deux.
#
# Les INTRINSÈQUES voyagent dans CHAQUE frame plutôt que dans un `hello`. Ça
# coûte 24 octets à 20 Hz (480 o/s, rien) et ça rapporte trois propriétés :
# un onglet qui se connecte en cours de flux rend sa toute première frame sans
# état de handshake ; un changement de densité est auto-descriptif (pas besoin
# de corréler un accusé de réception avec la frame où il prend effet) ; la
# reconnexion n'a aucune contrainte d'ordre.
MAGIC = b"RDP1"
VERSION = 1
FORMAT_U16_RAW = 0         # 1 = f32 en mm, réservé
RANGE_KIND_Z = 0           # 1 = distance radiale, réservé (la blaze rend du Z)
HEADER_FMT = "<4sBBBBHHHHffffIdHHff"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
assert HEADER_SIZE == 56, HEADER_SIZE

# Grilles proposées. Ce sont des DIMENSIONS, pas des pas d'échantillonnage :
# `_sample_indices` gère les rapports non entiers (640/44 n'en est pas un), ce
# qui permet de conserver la grille 44×26 héritée du nuage simulé.
DENSITIES = {
    "low": (44, 26),        # 2,3 ko/frame  — 46 ko/s à 20 Hz
    "medium": (160, 120),   # 38,4 ko/frame — 768 ko/s
    "full": (640, 480),     # 614 ko/frame  — 12,3 Mo/s (98 Mbit/s) : DIAGNOSTIC
}
DEFAULT_DENSITY = "medium"


def _sample_indices(count, source):
    """Indices des `count` colonnes (ou lignes) à prélever sur `source` pixels,
    échantillonnés au CENTRE de chaque cellule.

    Le frontend reconstruit exactement la même correspondance cellule → pixel
    capteur pour appliquer les intrinsèques (`u = (col+0.5)*src_cols/cols`) :
    les deux formules doivent rester identiques, sinon le nuage se déforme.
    """
    return np.clip(((np.arange(count) + 0.5) * source / count).astype(np.int32),
                   0, source - 1)


def pack_frame(range_raw, cols, rows, intr, seq, ts_ms):
    """Construit une frame du protocole à partir d'un tableau Range brut.

    Sous-échantillonnage, JAMAIS de moyenne : moyenner à travers un 0
    (« aucune mesure ») ou une discontinuité de profondeur fabriquerait une
    distance qui n'existe nulle part dans la scène — un mélange avant/arrière
    plan qui se lit à l'écran comme une surface pleine flottant entre les deux.
    Un sous-échantillon rend toujours une mesure réellement effectuée.
    """
    src_rows, src_cols = range_raw.shape
    if (cols, rows) == (src_cols, src_rows):
        grid = range_raw
    else:
        grid = range_raw[np.ix_(_sample_indices(rows, src_rows),
                                _sample_indices(cols, src_cols))]
    header = struct.pack(
        HEADER_FMT,
        MAGIC, VERSION, FORMAT_U16_RAW, RANGE_KIND_Z, 0,
        cols, rows, src_cols, src_rows,
        intr.get("scale_mm", 1.0), intr.get("fx", 0.0),
        intr.get("cx", src_cols / 2.0), intr.get("cy", src_rows / 2.0),
        seq & 0xFFFFFFFF, ts_ms,
        intr.get("invalid_raw", 0), 0,
        intr.get("near_mm", 0.0), intr.get("far_mm", 10000.0),
    )
    # `np.ascontiguousarray` : `np.ix_` rend déjà du contigu, mais le chemin
    # `full` renvoie la vue d'origine — et `tobytes()` sur une vue non contiguë
    # copierait silencieusement dans le mauvais ordre si l'appelant venait à
    # passer un tableau tranché.
    return header + np.ascontiguousarray(grid, dtype=np.uint16).tobytes()


def unpack_header(buf):
    """Miroir de `pack_frame`, pour les tests et le client de fumée. Rend
    `None` si la signature ou la version ne correspond pas — c'est la charnière
    de compatibilité si le protocole évolue."""
    if len(buf) < HEADER_SIZE:
        return None
    (magic, version, fmt, range_kind, flags, cols, rows, src_cols, src_rows,
     scale_mm, fx, cx, cy, seq, t_ms, invalid_raw, _res,
     near_mm, far_mm) = struct.unpack(HEADER_FMT, buf[:HEADER_SIZE])
    if magic != MAGIC or version != VERSION:
        return None
    return {
        "format": fmt, "range_kind": range_kind, "flags": flags,
        "cols": cols, "rows": rows, "src_cols": src_cols, "src_rows": src_rows,
        "scale_mm": scale_mm, "fx": fx, "cx": cx, "cy": cy,
        "seq": seq, "t_ms": t_ms, "invalid_raw": invalid_raw,
        "near_mm": near_mm, "far_mm": far_mm,
    }


class DepthLink:
    """Pousse les frames de profondeur de `capture` vers `/ws/depth`.

    `capture` doit exposer `read_range() -> (seq, raw|None, ts_ms)` et
    `intrinsics` (voir `blaze_camera.BlazeCameraCapture`).
    """

    def __init__(self, url, capture, density=DEFAULT_DENSITY, hz=DEFAULT_HZ):
        self._url = url
        self._capture = capture
        self._period = 1.0 / float(hz)
        self._density = density if density in DENSITIES else DEFAULT_DENSITY
        if density not in DENSITIES:
            logger.warning("Densité inconnue %r — repli sur %r", density, self._density)
        # Réconciliation AU NIVEAU sur `seq` (idiome de camera_link.py) : on
        # applique un changement de densité une seule fois, pas à chaque tick.
        self._config_seq = -1
        self._subscribers = 0
        self._running = False
        self._thread = None
        self._loop = None
        self._stop_evt = None
        self._last_fail_log = 0.0
        self._fail_logged = False
        self._sent_seq = 0
        # Revision des capacites deja publiee : le rapport ne repart que quand
        # les reglages ont VRAIMENT change, pas a chaque tick.
        self._reported_rev = -1
        self._frames_sent = 0
        self._bytes_sent = 0

    # --- API ---------------------------------------------------------------

    @property
    def stats(self):
        return {"frames": self._frames_sent, "bytes": self._bytes_sent,
                "density": self._density, "subscribers": self._subscribers}

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._main, name="lien-profondeur", daemon=True)
        self._thread.start()
        logger.info("Lien profondeur démarré vers %s (densité %s)", self._url, self._density)

    def stop(self, timeout=2.0):
        self._running = False
        if self._loop is not None and self._stop_evt is not None:
            try:
                self._loop.call_soon_threadsafe(self._stop_evt.set)
            except RuntimeError:
                pass                          # boucle déjà fermée
        if self._thread is not None:
            self._thread.join(timeout)
            if self._thread.is_alive():
                logger.warning("Le thread réseau du lien profondeur ne s'est pas arrêté à temps")
        logger.info("Lien profondeur arrêté (%d frames, %.1f Mo)",
                    self._frames_sent, self._bytes_sent / 1e6)

    # --- Thread réseau ------------------------------------------------------

    def _main(self):
        try:
            asyncio.run(self._run())
        except Exception:
            logger.exception("Le thread réseau du lien profondeur s'est arrêté")

    def _log_failure(self, exc):
        now = time.monotonic()
        if not self._fail_logged:
            self._fail_logged = True
            self._last_fail_log = now
            logger.warning("Lien profondeur indisponible (%s) — nouvelle tentative chaque %.0fs",
                           exc, RETRY_S)
        elif now - self._last_fail_log > FAIL_LOG_EVERY_S:
            self._last_fail_log = now
            logger.warning("Lien profondeur toujours indisponible (%s)", exc)

    async def _run(self):
        self._loop = asyncio.get_running_loop()
        self._stop_evt = asyncio.Event()
        timeout = aiohttp.ClientTimeout(total=None, sock_connect=3, sock_read=None)
        async with aiohttp.ClientSession(timeout=timeout) as session:
            while self._running and not self._stop_evt.is_set():
                try:
                    async with session.ws_connect(self._url, heartbeat=20) as ws:
                        # Le serveur oublie les rôles avec le socket : le hello
                        # repart à CHAQUE reconnexion, intrinsèques comprises.
                        await ws.send_json({"cmd": "hello", "role": "depth",
                                            **self._capture.intrinsics,
                                            "tof": self._describe()})
                        self._reported_rev = self._capture_rev()
                        # Le compte d'abonnés appartient au serveur : le
                        # remettre à 0 ici évite d'émettre dans le vide juste
                        # après une reconnexion, avant son premier décompte.
                        self._subscribers = 0
                        self._config_seq = -1
                        if self._fail_logged:
                            logger.info("Lien profondeur rétabli")
                            self._fail_logged = False
                        else:
                            logger.info("Lien profondeur connecté à %s", self._url)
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
            if cmd == "depth_config":
                seq = int(data.get("seq", 0))
                if seq == self._config_seq:
                    continue                  # déjà appliqué — voir _config_seq
                self._config_seq = seq
                density = data.get("density")
                if density in DENSITIES:
                    if density != self._density:
                        logger.info("Densité : %s -> %s %s", self._density, density,
                                    DENSITIES[density])
                    self._density = density
                else:
                    logger.warning("Densité inconnue reçue : %r (ignorée)", density)
            elif cmd == "depth_camera_set":
                params = data.get("params")
                if isinstance(params, dict) and params:
                    logger.info("Reglages ToF demandes : %s", params)
                    self._capture.apply(params)
                else:
                    logger.warning("depth_camera_set ignore : parametres invalides (%r)", params)
            elif cmd == "depth_subscribers":
                n = int(data.get("n", 0))
                if (n == 0) != (self._subscribers == 0):
                    logger.info("Abonnés profondeur : %d — émission %s", n,
                                "arrêtée" if n == 0 else "reprise")
                self._subscribers = n

    def _describe(self):
        """Capacites de reglage ToF, ou None si la capture ne les expose pas
        (mire de test, capture factice dans un test)."""
        describe = getattr(self._capture, "describe", None)
        if describe is None:
            return None
        try:
            return describe()
        except Exception:
            logger.exception("Echec de la lecture des capacites ToF")
            return None

    def _capture_rev(self):
        return getattr(self._capture, "param_rev", 0)

    async def _tx(self, ws):
        while True:
            await asyncio.sleep(self._period)
            # Republier les capacites APRES un changement de reglage : les
            # bornes d'exposition dependent du mode, donc l'UI doit les relire
            # plutot que de supposer qu'elles n'ont pas bouge.
            rev = self._capture_rev()
            if rev != self._reported_rev:
                self._reported_rev = rev
                report = self._describe()
                if report is not None:
                    await ws.send_json({"cmd": "depth_camera_report", "tof": report})
            if self._subscribers <= 0:
                continue
            seq, raw, ts_ms = self._capture.read_range()
            # Pas de frame neuve : ne pas réémettre la précédente. La caméra
            # peut caler (câble, exposition longue) sans qu'on inonde le lien
            # de doublons.
            if raw is None or seq == self._sent_seq:
                continue
            cols, rows = DENSITIES[self._density]
            buf = pack_frame(raw, cols, rows, self._capture.intrinsics, seq, ts_ms)
            # `await` = contre-pression : si le transport n'écoule pas, on
            # attend ICI, et la prochaine itération repartira de la frame la
            # plus fraîche. C'est le mécanisme anti-latence, pas un détail.
            await ws.send_bytes(buf)
            self._sent_seq = seq
            self._frames_sent += 1
            self._bytes_sent += len(buf)

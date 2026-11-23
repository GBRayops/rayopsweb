"""Enregistre les capteurs BRUTS (ToF blaze + RGB Basler) sur disque.

Objectif : capturer une fois, pendant une fenêtre matérielle rare, de quoi
rejouer indéfiniment à travers les mêmes pipelines (voir `replay_capture.py`).
Les caméras GigE Vision s'ouvrent en accès **exclusif** — donc même branchées,
une seule personne à la fois peut développer contre elles. C'est ce que le
rejeu supprime, et cet enregistreur est ce qui le rend possible.

⚠️ **Mutuellement exclusif** avec `mediamtx_publisher.py` en
`WEBRTC_CAMERA_BACKEND=basler|blaze` et avec `depth_publisher.py` : deux
processus ne peuvent pas détenir la même caméra. Même exclusion que celle
documentée en tête de `depth_publisher.py`.

## Un seul processus pour les DEUX caméras

La contrainte d'exclusivité est *par périphérique* : la blaze-101 et la
acA1300-75gc sont deux devices, et la production les détient déjà depuis deux
processus séparés. Un seul processus peut donc tenir les deux, ce qui achète
trois choses qu'aucun couple d'enregistrements indépendants ne donne :

  * une base `time.time()` partagée, sans dérive inter-processus — et c'est
    l'unique mécanisme de corrélation entre les deux flux ;
  * **une** `duration_ms` au manifeste, ce qui verrouille en phase les deux
    processus de rejeu sans qu'ils se parlent (voir `replay_capture.py`) ;
  * **une seule commande à lancer**, un jour où l'opérateur a des minutes.

## Pas un branchement sur le pipeline live

Injecter ~118 Mo/s d'E/S disque dans la boucle chaude de
`mediamtx_publisher.py` violerait sa règle cardinale (`camera_link.py`
consacre un paragraphe à pourquoi même une écriture GVCP y est interdite), et
ne donnerait de toute façon pas d'enregistrement de profondeur cohérent
puisque cette caméra vit dans un autre processus.

## `record()` prend ses sources par INJECTION

C'est ce qui rend l'ensemble testable sans caméra : `test_sensor_recording.py`
enregistre des sources synthétiques puis les rejoue et exige une égalité
bit-à-bit. Le format, l'index, FFV1, le décodeur et l'ordonnanceur sont donc
tous couverts sur un poste sans SDK Basler.

Usage :

    RECORD_SELFTEST=1 python record_session.py          # débit disque, sans caméra
    RECORD_NOTE="marche cible 1 m" python record_session.py
    RECORD_SENSORS=depth RECORD_SECONDS=30 python record_session.py
"""
import json
import logging
import os
import queue
import re
import shutil
import subprocess
import threading
import time
import unicodedata

import numpy as np

from record_replay import sensor_recording as sr

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("record_session")

ROOT = os.path.dirname(os.path.abspath(__file__))

# --- Configuration (variables d'environnement uniquement, comme tout le dépôt)
RECORD_DIR = os.environ.get("RECORD_DIR", os.path.join(ROOT, "recordings"))
RECORD_NOTE = os.environ.get("RECORD_NOTE", "")
# 20 s : assez long pour du mouvement réel, assez court pour qu'un mauvais
# plan coûte 20 s et ~1,3 Go, et assez court pour boucler sans lasser.
RECORD_SECONDS = float(os.environ.get("RECORD_SECONDS", "20"))
RECORD_SENSORS = [s.strip() for s in os.environ.get("RECORD_SENSORS", "rgb,depth").split(",")
                  if s.strip()]
RECORD_RGB_CODEC = os.environ.get("RECORD_RGB_CODEC", "ffv1")
RECORD_CRC = os.environ.get("RECORD_CRC", "1") not in ("0", "false", "")
RECORD_PREVIEW = os.environ.get("RECORD_PREVIEW", "") not in ("", "0", "false")
RECORD_SELFTEST = os.environ.get("RECORD_SELFTEST", "") not in ("", "0", "false")
# Composants blaze à activer. `Range` seul par défaut, identique à la
# production : les trois composants coûtent ~295 Mbit/s sur le fil (voir
# `blaze_camera.py`), à réserver à un plan dédié avec le RGB en pause.
RECORD_BLAZE_COMPONENTS = tuple(
    c.strip() for c in os.environ.get("RECORD_BLAZE_COMPONENTS", "Range").split(",") if c.strip())
RECORD_RGB_PARAMS = os.environ.get("RECORD_RGB_PARAMS", "")
RECORD_TOF_PARAMS = os.environ.get("RECORD_TOF_PARAMS", "")
# Sondage à 60 Hz : au-dessus de la cadence des deux capteurs (30 et 20 Hz),
# donc aucune frame n'attend plus d'une période de sondage avant d'être vue.
RECORD_POLL_HZ = float(os.environ.get("RECORD_POLL_HZ", "60"))
RECORD_RGB_FPS = os.environ.get("RECORD_RGB_FPS")
RECORD_QUEUE = int(os.environ.get("RECORD_QUEUE", "8"))

BASLER_SERIAL = os.environ.get("WEBRTC_BASLER_SERIAL") or None
BLAZE_SERIAL = os.environ.get("WEBRTC_BLAZE_SERIAL") or None
BASLER_PACKET_SIZE = int(os.environ.get("WEBRTC_BASLER_PACKET_SIZE", "1440"))
RGB_WIDTH = int(os.environ.get("WEBRTC_CAMERA_WIDTH", "1920"))
RGB_HEIGHT = int(os.environ.get("WEBRTC_CAMERA_HEIGHT", "1080"))
RGB_FPS = int(os.environ.get("WEBRTC_CAMERA_FPS", "30"))

# Géométries nominales pour l'estimation d'espace et l'auto-test, quand aucune
# caméra n'est ouverte pour les demander. Définies dans le jumeau stdlib pour
# que `server.py` puisse les lire sans importer numpy.
from record_replay.recording_format import NOMINAL_RGB, NOMINAL_DEPTH  # noqa: E402,F401


def slugify(text, maxlen=40):
    """`RECORD_NOTE` → composant de nom de répertoire sûr sur Windows et Linux."""
    text = unicodedata.normalize("NFKD", text or "").encode("ascii", "ignore").decode()
    text = re.sub(r"[^A-Za-z0-9]+", "-", text).strip("-").lower()
    return text[:maxlen] or "session"


def session_dir(base=RECORD_DIR, note=RECORD_NOTE, now=None):
    stamp = time.strftime("%Y%m%d-%H%M%S", time.localtime(now or time.time()))
    return os.path.join(base, "%s-%s" % (stamp, slugify(note)))


def hostname():
    """Nom de la machine, Windows comme Linux — la trace de QUELLE machine a
    enregistré compte le jour où un débit ou une gigue paraissent anormaux."""
    node = getattr(os, "uname", None)
    if node is not None:
        try:
            return os.uname().nodename
        except Exception:
            pass
    return os.environ.get("COMPUTERNAME", "")


def git_commit():
    try:
        out = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except Exception:
        return None


# --- Lecture uniforme des sources -------------------------------------------

def rgb_poller(source):
    """Rend un appelable `() -> (compteur, frame|None)`.

    `BaslerCameraCapture.read()` ne porte AUCUN numéro de séquence : un
    sondeur ne peut donc pas distinguer une frame neuve d'une frame re-servie,
    et enregistrerait des doublons horodatés à tort. D'où `read_latest()`,
    ajouté à cette classe — six lignes purement additives, `read()` inchangé.

    Repli sur `read()` pour les sources AUTO-CADENCÉES (`_TestPatternCapture`,
    les sources synthétiques des tests) : là, chaque `read()` rend par
    construction une frame neuve, donc compter les appels est exact.
    """
    read_latest = getattr(source, "read_latest", None)
    if read_latest is not None:
        return read_latest

    state = {"n": 0}

    def _poll():
        ok, frame = source.read()
        if not ok or frame is None:
            return state["n"], None
        state["n"] += 1
        return state["n"], frame

    return _poll


# --- Une piste = un capteur = une file + un thread d'écriture ---------------

class _Track:
    """File bornée + thread d'écriture pour un capteur.

    Les classes caméra ne conservent que la DERNIÈRE frame, donc un disque qui
    bloque coûte de la fraîcheur, jamais de la mémoire. Une file pleine est
    comptée comme perte et pose `GAP_BEFORE` sur la frame suivante — exactement
    la philosophie de contre-pression de `depth_link.py`, pour la même raison :
    mieux vaut perdre une frame que laisser croître une latence sans borne.
    """

    def __init__(self, name, writer, invalid_raw=None, maxsize=RECORD_QUEUE):
        self.name = name
        self.writer = writer
        self._invalid_raw = invalid_raw
        self._q = queue.Queue(maxsize=maxsize)
        self._running = True
        self.captured = 0
        self.dropped_queue = 0
        self.gaps = 0
        self.last_seq = -1
        self.pending_flags = 0
        self.valid_pct_sum = 0.0
        self.valid_pct_n = 0
        self.first_frame = None
        self._thread = threading.Thread(target=self._loop, name="ecriture-" + name,
                                        daemon=True)
        self._thread.start()

    def submit(self, array, seq, t_wall_ms, flags):
        try:
            self._q.put_nowait((array, seq, t_wall_ms, flags))
        except queue.Full:
            self.dropped_queue += 1
            self.pending_flags |= sr.FLAG_GAP_BEFORE
            return False
        return True

    def _loop(self):
        while True:
            item = self._q.get()
            if item is None:
                return
            array, seq, t_wall_ms, flags = item
            try:
                self.writer.append(array, seq, t_wall_ms, flags)
                self.captured += 1
                if self.first_frame is None:
                    self.first_frame = np.array(array, copy=True)
                # Le % de pixels valides est calculé ICI et pas dans la boucle
                # d'échantillonnage : c'est la métrique autour de laquelle la
                # docstring de `blaze_camera.py` est construite (28 % → 44 %
                # selon les filtres), et l'opérateur doit la voir à l'écran
                # AVANT de déplacer la scène. Mais elle n'a rien à faire dans
                # la boucle qui doit rester la plus courte possible.
                if self._invalid_raw is not None:
                    total = array.size
                    valid = total - int(np.count_nonzero(array == self._invalid_raw))
                    self.valid_pct_sum += 100.0 * valid / total
                    self.valid_pct_n += 1
            except Exception:
                logger.exception("Échec d'écriture (%s)", self.name)

    @property
    def valid_pct_mean(self):
        return (self.valid_pct_sum / self.valid_pct_n) if self.valid_pct_n else None

    def close(self):
        self._q.put(None)
        self._thread.join(timeout=30)
        self.writer.close()


# --- Enregistrement ---------------------------------------------------------

def record(sources, out_dir, seconds=RECORD_SECONDS, crc=RECORD_CRC,
           note=RECORD_NOTE, rgb_codec=RECORD_RGB_CODEC, rgb_fps=None,
           poll_hz=RECORD_POLL_HZ, preview=RECORD_PREVIEW, extras=None,
           components=RECORD_BLAZE_COMPONENTS, on_tick=None, stop_event=None):
    """Enregistre `sources` dans `out_dir` et rend le manifeste écrit.

    `sources` : `{"rgb": source_video, "depth": source_portee}`, l'une ou
    l'autre facultative. Contrats attendus, identiques à ceux de la production :
    `read()`/`read_latest()` + `width`/`height` côté vidéo, `read_range()` +
    `.intrinsics` côté portée.
    """
    os.makedirs(out_dir, exist_ok=True)
    tracks = {}
    t0_wall_ms = time.time() * 1000.0
    manifest_sensors = {}

    rgb = sources.get("rgb")
    depth = sources.get("depth")

    # --- ouverture des pistes -------------------------------------------
    if rgb is not None:
        width = int(getattr(rgb, "width", 0) or NOMINAL_RGB[0])
        height = int(getattr(rgb, "height", 0) or NOMINAL_RGB[1])
        fps = float(rgb_fps or getattr(rgb, "fps", None) or RGB_FPS)
        if rgb_codec == "raw":
            writer = sr.FlatWriter(os.path.join(out_dir, "rgb.bgr24"),
                                   os.path.join(out_dir, "rgb.idx"),
                                   width * height * 3, crc=crc)
            rgb_path, rgb_codec_name = "rgb.bgr24", "raw"
        else:
            writer = sr.VideoWriter(os.path.join(out_dir, "rgb.mkv"),
                                    os.path.join(out_dir, "rgb.idx"),
                                    width, height, fps, crc=crc,
                                    log_path=os.path.join(out_dir, "ffmpeg_record.log"))
            rgb_path, rgb_codec_name = "rgb.mkv", "ffv1"
        tracks["rgb"] = _Track("rgb", writer)
        manifest_sensors["rgb"] = {
            "kind": "video", "path": rgb_path, "index": "rgb.idx",
            "codec": rgb_codec_name, "pix_fmt": "bgr24",
            "width": width, "height": height, "fps_nominal": fps,
        }
        _dump_state(out_dir, "rgb", rgb, manifest_sensors["rgb"])

    if depth is not None:
        intr = dict(getattr(depth, "intrinsics", {}) or {})
        width = int(intr.get("width") or NOMINAL_DEPTH[0])
        height = int(intr.get("height") or NOMINAL_DEPTH[1])
        writer = sr.FlatWriter(os.path.join(out_dir, "depth.u16"),
                               os.path.join(out_dir, "depth.idx"),
                               width * height * 2, crc=crc)
        tracks["depth"] = _Track("depth", writer,
                                 invalid_raw=int(intr.get("invalid_raw", 0) or 0))
        manifest_sensors["depth"] = {
            "kind": "range", "path": "depth.u16", "index": "depth.idx",
            "dtype": "uint16", "width": width, "height": height,
            "components": list(components),
        }
        _dump_state(out_dir, "depth", depth, manifest_sensors["depth"])

    if not tracks:
        raise SystemExit("Aucun capteur à enregistrer (RECORD_SENSORS vide ?)")

    poll_rgb = rgb_poller(rgb) if rgb is not None else None
    period = 1.0 / max(poll_hz, 1.0)
    deadline = time.monotonic() + float(seconds)
    next_tick = time.monotonic()
    last_stat = time.monotonic()
    last_counts = {k: 0 for k in tracks}
    interrupted = False

    logger.info("Enregistrement de %.1f s dans %s (capteurs : %s, crc=%s)",
                seconds, out_dir, ", ".join(sorted(tracks)), "oui" if crc else "NON")
    try:
        while time.monotonic() < deadline:
            # Utilisé par l'interface. Contrairement à KeyboardInterrupt, un
            # arrêt demandé par l'opérateur est une fin valide et finalise le
            # manifeste sans marquer la session comme interrompue.
            if stop_event is not None and stop_event.is_set():
                logger.info("Arrêt demandé par l'interface — finalisation de la session")
                break
            now_mono = time.monotonic()
            if now_mono < next_tick:
                time.sleep(min(next_tick - now_mono, period))
            next_tick = max(next_tick + period, time.monotonic())

            if "depth" in tracks:
                track = tracks["depth"]
                seq, raw, ts_ms = depth.read_range()
                if raw is not None and seq != track.last_seq:
                    flags = track.pending_flags
                    if track.last_seq >= 0 and seq != track.last_seq + 1:
                        flags |= sr.FLAG_GAP_BEFORE
                        track.gaps += 1
                    track.pending_flags = 0
                    # `ts_ms` est l'horodatage MURAL posé par la caméra
                    # elle-même : la gigue enregistrée est donc celle du
                    # capteur, pas celle de ce sondage. Fidélité gratuite.
                    track.submit(raw, seq, ts_ms, flags)
                    track.last_seq = seq

            if "rgb" in tracks:
                track = tracks["rgb"]
                count, frame = poll_rgb()
                if frame is not None and count != track.last_seq:
                    flags = track.pending_flags
                    if track.last_seq >= 0 and count != track.last_seq + 1:
                        flags |= sr.FLAG_GAP_BEFORE
                        track.gaps += 1
                    track.pending_flags = 0
                    # Contrairement à la profondeur, l'horodatage est posé ICI
                    # (la caméra RGB n'en fournit pas) : une période de sondage
                    # de pessimisme, inscrite au manifeste (`rgb_timestamp_source`)
                    # plutôt que passée sous silence.
                    track.submit(frame, count, time.time() * 1000.0, flags)
                    track.last_seq = count

            if time.monotonic() - last_stat >= 1.0:
                elapsed_stat = time.monotonic() - last_stat
                last_stat = time.monotonic()
                parts = []
                for name in sorted(tracks):
                    t = tracks[name]
                    n = t.captured - last_counts[name]
                    last_counts[name] = t.captured
                    part = "%s %.1f fps (%d perte)" % (name, n / elapsed_stat,
                                                       t.dropped_queue + t.gaps)
                    if t.valid_pct_mean is not None:
                        part += " valides %.1f%%" % t.valid_pct_mean
                    parts.append(part)
                free_gb = shutil.disk_usage(out_dir).free / 1e9
                logger.info("t=%.0fs %s | disque %.1f Go",
                            seconds - max(deadline - time.monotonic(), 0.0),
                            " | ".join(parts), free_gb)
                if on_tick is not None:
                    on_tick(tracks)
    except KeyboardInterrupt:
        interrupted = True
        logger.info("Arrêt demandé — le manifeste est écrit malgré tout")
    finally:
        for track in tracks.values():
            track.close()

    # --- manifeste --------------------------------------------------------
    duration_ms = 0.0
    for name, track in tracks.items():
        info = manifest_sensors[name]
        info["frames"] = track.captured
        info["dropped"] = track.dropped_queue + track.gaps
        info["sensor_frames"] = (track.last_seq + 1) if track.last_seq >= 0 else 0
        if track.valid_pct_mean is not None:
            info["valid_pixel_pct_mean"] = round(track.valid_pct_mean, 2)
        try:
            index = sr.IndexReader(os.path.join(out_dir, info["index"]),
                                   t0_wall_ms=t0_wall_ms)
            info["fps_measured"] = round(index.measured_fps(), 2)
            duration_ms = max(duration_ms, index.last_t_rel_ms)
        except Exception:
            logger.exception("Index illisible pour %s", name)

    manifest = {
        "format": sr.FORMAT_ID,
        "created_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "note": note,
        "host": hostname(),
        "git_commit": git_commit(),
        "interrupted": interrupted,
        "t0_wall_ms": t0_wall_ms,
        "duration_ms": duration_ms,
        "poll_hz": poll_hz,
        "crc": bool(crc),
        # L'horodatage RGB est posé au sondage, celui de la profondeur par la
        # caméra : l'écart systématique est une propriété de l'enregistrement,
        # donc il est écrit ici plutôt que laissé à deviner.
        "rgb_timestamp_source": "poll",
        "depth_timestamp_source": "sensor",
        "sensors": manifest_sensors,
    }
    manifest.update(extras or {})
    _copy_calibration(out_dir, manifest)
    if preview:
        _write_previews(out_dir, tracks)
    sr.write_manifest(out_dir, manifest)
    logger.info("Manifeste écrit : %s (%.1f s, %s)",
                os.path.join(out_dir, sr.MANIFEST_NAME), duration_ms / 1000.0,
                ", ".join("%s %d frames" % (k, v.get("frames", 0))
                          for k, v in sorted(manifest_sensors.items())))
    return manifest


def _dump_state(out_dir, name, source, sensor_info):
    """`describe()` verbatim + intrinsèques → `state_<capteur>.json`.

    C'est ce qui permet au panneau caméra de répondre de façon plausible au
    rejeu plutôt que de rester noir, et c'est aussi la seule trace de « à
    quelle exposition ce plan a été tourné ». Ne lève jamais : une source
    synthétique n'a ni `describe()` ni `intrinsics`, et ça ne doit pas
    empêcher un enregistrement.
    """
    state = {}
    describe = getattr(source, "describe", None)
    if describe is not None:
        try:
            state["report"] = describe()
        except Exception:
            logger.exception("Échec de describe() pour %s", name)
    intr = getattr(source, "intrinsics", None)
    if intr:
        state["intrinsics"] = dict(intr)
        sensor_info.setdefault("serial", str(intr.get("serial", "")))
        sensor_info.setdefault("model", intr.get("model"))
    geometry = getattr(source, "_read_geometry", None)
    if geometry is not None:
        try:
            state["geometry"] = geometry()
        except Exception:
            pass
    device = ((state.get("report") or {}).get("device") or {})
    if device:
        sensor_info.setdefault("serial", str(device.get("serial", "")))
        sensor_info.setdefault("model", device.get("model"))
    if not state:
        return
    path = os.path.join(out_dir, "state_%s.json" % name)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(state, f, indent=2, ensure_ascii=False)
    sensor_info["state"] = os.path.basename(path)


def _copy_calibration(out_dir, manifest):
    """Copie l'étalonnage EN VIGUEUR à côté de l'enregistrement, avec son sha256.

    Sans ça, un enregistrement ne porte pas de quoi savoir dans quel repère il
    a été pris : au rejeu, `server.py` compare le numéro de série de la blaze
    à celui de l'étalonnage pour décider `fusion.status`, et un rejeu qui
    déclencherait `mismatch` ne vaut rien (voir `depth_replay.py`).
    """
    import hashlib
    from calib import fusion_calibration

    path, source, _ = fusion_calibration.discover_path(
        os.environ.get("FUSION_CALIB_FILE"), os.environ.get("FUSION_CALIB_DIR"),
        BLAZE_SERIAL)
    if not path:
        logger.warning("Aucun étalonnage trouvé (source=%s) — la fusion sera "
                       "indisponible au rejeu", source)
        return
    for src_path, key in ((path, "calibration"),
                          (os.path.join(os.path.dirname(path), "capture_metadata.json"),
                           "fusion_metadata")):
        if not os.path.exists(src_path):
            continue
        name = os.path.basename(src_path)
        shutil.copy2(src_path, os.path.join(out_dir, name))
        with open(src_path, "rb") as f:
            digest = hashlib.sha256(f.read()).hexdigest()
        manifest[key] = {"file": name, "sha256": digest, "source": source}
    logger.info("Étalonnage copié : %s (source=%s)", os.path.basename(path), source)


def _write_previews(out_dir, tracks):
    """Aperçus pour l'œil de l'opérateur. cv2 importé ICI seulement : le reste
    de ce script n'en a pas besoin, et un enregistrement ne doit pas échouer
    faute d'OpenCV."""
    try:
        import cv2
    except Exception:
        logger.warning("cv2 indisponible — pas d'aperçu")
        return
    if "rgb" in tracks and tracks["rgb"].first_frame is not None:
        cv2.imwrite(os.path.join(out_dir, "preview_rgb.jpg"), tracks["rgb"].first_frame)
    if "depth" in tracks and tracks["depth"].first_frame is not None:
        # PNG 16 bits : sans perte, et s'ouvre partout — donc vérifiable même
        # sans ce dépôt.
        cv2.imwrite(os.path.join(out_dir, "preview_depth.png"), tracks["depth"].first_frame)


# --- Ouverture des vraies caméras -------------------------------------------

def _open_sources(sensors=RECORD_SENSORS):
    """Ouvre les caméras demandées. Imports DIFFÉRÉS : `RECORD_SENSORS=depth`
    ne doit pas tirer le module RGB, et l'auto-test ne doit tirer ni l'un ni
    l'autre (donc pas pypylon du tout)."""
    sources = {}
    if "depth" in sensors:
        from cameras.blaze_camera import BlazeCameraCapture
        logger.info("Ouverture de la blaze%s — composants %s",
                    " serial=%s" % BLAZE_SERIAL if BLAZE_SERIAL else "",
                    ",".join(RECORD_BLAZE_COMPONENTS))
        cap = BlazeCameraCapture(serial_number=BLAZE_SERIAL, colorize=False,
                                 components=RECORD_BLAZE_COMPONENTS)
        if RECORD_TOF_PARAMS:
            cap.apply(json.loads(RECORD_TOF_PARAMS))
            time.sleep(0.5)                      # laisser `_apply_pending` passer
        sources["depth"] = cap
    if "rgb" in sensors:
        from cameras.basler_camera import BaslerCameraCapture
        logger.info("Ouverture de la caméra RGB%s",
                    " serial=%s" % BASLER_SERIAL if BASLER_SERIAL else "")
        cap = BaslerCameraCapture(serial_number=BASLER_SERIAL, width=RGB_WIDTH,
                                  height=RGB_HEIGHT, fps=RGB_FPS,
                                  packet_size=BASLER_PACKET_SIZE)
        if RECORD_RGB_PARAMS:
            cap.apply_params(json.loads(RECORD_RGB_PARAMS))
        sources["rgb"] = cap
    return sources


def _check_disk(path, needed_bytes):
    """Refuse de démarrer si l'espace libre est inférieur à 2× l'estimation.

    Le facteur 2 n'est pas de la superstition : il laisse la place à la copie
    de sauvegarde et à un plan de plus, et l'estimation elle-même suppose un
    taux de compression FFV1 optimiste.
    """
    os.makedirs(path, exist_ok=True)
    free = shutil.disk_usage(path).free
    logger.info("Espace disque : %.1f Go libres, ~%.1f Go estimés nécessaires",
                free / 1e9, needed_bytes / 1e9)
    if free < 2 * needed_bytes:
        raise SystemExit(
            "Espace insuffisant : %.1f Go libres pour %.1f Go estimés (2× exigé). "
            "Libérer de l'espace ou réduire RECORD_SECONDS." % (free / 1e9, needed_bytes / 1e9))


def _print_selftest(report):
    for name, r in sorted(report.items()):
        verdict = "OK" if r["ok"] else "INSUFFISANT"
        logger.info("Auto-test %s : %.1f Mo/s atteints pour %.1f Mo/s requis "
                    "(marge %.2f×) — %s", name, r["achieved_mb_s"],
                    r["required_mb_s"], r["headroom"], verdict)
        if "worst_mb_s" in r:
            logger.info("Auto-test %s : plancher sur contenu incompressible "
                        "%.1f Mo/s (marge %.2f×)", name, r["worst_mb_s"],
                        r["worst_headroom"])
    if not all(r["ok"] for r in report.values()):
        logger.warning(
            "Débit insuffisant sur cette machine et ce disque, sur du contenu "
            "RÉALISTE. Replis, dans l'ordre : RECORD_RGB_FPS=15, plans plus "
            "courts, RECORD_SENSORS=depth pour les plans où le RGB n'est pas le "
            "sujet, RECORD_CRC=0 en dernier recours (on perd la preuve du "
            "sans-perte).")
    elif min(r["headroom"] for r in report.values()) < 1.5:
        logger.warning("Marge inférieure à 1,5× sur du contenu réaliste — "
                       "insuffisant pour une journée de capture sereine. Voir "
                       "les replis ci-dessus.")
    worst = [(n, r) for n, r in report.items() if r.get("worst_headroom", 9) < 1.0]
    for name, r in worst:
        logger.warning("Auto-test %s : le PLANCHER est sous la cible (%.2f×). "
                       "Pas une raison de renoncer — mais une scène très "
                       "texturée (feuillage, gravier, mire fine) pourra faire "
                       "perdre des frames. À surveiller sur la ligne de stats.",
                       name, r["worst_headroom"])


def main():
    rgb_geom = (NOMINAL_RGB[0], NOMINAL_RGB[1],
                int(RECORD_RGB_FPS) if RECORD_RGB_FPS else NOMINAL_RGB[2])
    want_rgb = "rgb" in RECORD_SENSORS
    want_depth = "depth" in RECORD_SENSORS

    if RECORD_SELFTEST:
        logger.info("Auto-test de débit — AUCUNE caméra touchée")
        report = sr.selftest(os.path.join(RECORD_DIR, "_selftest"),
                             rgb=rgb_geom if want_rgb else None,
                             depth=NOMINAL_DEPTH if want_depth else None,
                             crc=RECORD_CRC)
        _print_selftest(report)
        return

    needed = sr.estimate_bytes(RECORD_SECONDS,
                               rgb=rgb_geom if want_rgb else None,
                               depth=NOMINAL_DEPTH if want_depth else None)
    _check_disk(RECORD_DIR, needed)

    logger.warning("⚠ Mutuellement exclusif avec mediamtx_publisher.py "
                   "(backend basler/blaze) et depth_publisher.py — les arrêter d'abord.")
    sources = _open_sources()
    out = session_dir()
    try:
        record(sources, out, seconds=RECORD_SECONDS, crc=RECORD_CRC, note=RECORD_NOTE,
               rgb_codec=RECORD_RGB_CODEC,
               rgb_fps=int(RECORD_RGB_FPS) if RECORD_RGB_FPS else None,
               preview=RECORD_PREVIEW)
    finally:
        for cap in sources.values():
            try:
                cap.release()
            except Exception:
                logger.exception("Échec de la libération d'une caméra")
    logger.info("Vérifier MAINTENANT, matériel encore branché : "
                "python verify_recording.py %s", out)


if __name__ == "__main__":
    main()

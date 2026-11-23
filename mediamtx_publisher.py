"""Capture caméra + horodatage en pixels, encodage H.264 → publie sur
MediaMTX (voir docs/MEDIAMTX.md).

Ce script capture la caméra (OpenCV ou pypylon), dessine l'horodatage en pixels
(`latency_overlay.draw_timestamp`), puis pousse les frames
brutes dans un process `ffmpeg` qu'il lance et gère lui-même (au lieu d'un
pipe shell externe) — ce qui permet de choisir l'encodeur (logiciel ou
matériel) via `WEBRTC_HW_ENCODER`, avec repli automatique sur logiciel si le
matériel choisi ne démarre pas (voir `_launch_ffmpeg`/`_ffmpeg_alive_after`).
Le patron « encoder une fois, diffuser à N spectateurs » de MediaMTX reste
intact : un seul ffmpeg, quel que soit le nombre de spectateurs WHEP. Sans
l'horodatage, `decodeTimestamp` côté navigateur (useLatencyTelemetry.ts) ne
lit que du bruit : latence/FPS restent vides, même si bitrate/jitter/pertes
(issus de getStats(), pas des pixels) s'affichent normalement.

Usage :
    python mediamtx_publisher.py
    # ou, matériel (Jetson) : WEBRTC_HW_ENCODER=nvenc python mediamtx_publisher.py

Voir ORIN_NANO.md pour le détail des encodeurs matériels disponibles.
"""
import logging
import os
import subprocess
import sys
import time

import cv2
import numpy as np

from cameras.latency_overlay import draw_timestamp

# `basler_camera` et `blaze_camera` sont importés DANS `_open_capture()`, pas
# ici : ils tirent pypylon, donc les backends qui ne touchent aucune caméra
# (`testpattern`, `replay`) échoueraient à l'import sur un poste sans SDK
# Basler. C'est précisément le poste sur lequel le rejeu doit tourner — voir
# `replay_capture.py`. Même idiome que les imports différés de `main()`.

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("mediamtx_publisher")

# "usb" (défaut, inchangé) : webcam via OpenCV/V4L2. "basler" : caméra GigE
# Vision RGB (ex. acA1300-75gc) via pypylon — voir basler_camera.py. "blaze" :
# caméra ToF (ex. blaze-101, carte de profondeur colorée) — voir
# blaze_camera.py. WIDTH/HEIGHT/FPS ci-dessous restent la résolution/fps
# *demandés* pour usb/basler ; la caméra Basler peut les clamper (voir
# _actual_dimensions plus bas, qui lit la résolution réellement appliquée
# plutôt que de supposer qu'elle correspond). blaze ignore WIDTH/HEIGHT/FPS
# (résolution native fixe 640×480, voir blaze_camera.py) — utiliser une
# instance séparée de ce script (RTSP_URL/FFMPEG_LOG distincts) pour streamer
# RGB et ToF en même temps, les deux caméras étant des devices GigE Vision
# indépendants.
# "testpattern" : AUCUNE caméra touchée — mire synthétique générée ici (voir
# _TestPatternCapture). Remplace le `WEBRTC_SOURCE=testpattern` de l'ancien
# `/offer`, supprimé avec lui. Le `testsrc2` d'ffmpeg ferait le même travail
# visuel mais SANS horodatage en pixels, donc sans télémétrie de latence/fps :
# en passant par une source `.read()` normale, `draw_timestamp` s'applique
# comme sur n'importe quelle caméra et la télémétrie fonctionne sans matériel.
CAMERA_BACKEND = os.environ.get("WEBRTC_CAMERA_BACKEND", "usb")
BASLER_SERIAL = os.environ.get("WEBRTC_BASLER_SERIAL") or None
BLAZE_SERIAL = os.environ.get("WEBRTC_BLAZE_SERIAL") or None
# Taille de paquet GVSP (GigE Vision) — voir basler_camera.py::_configure.
# 1440 (défaut) tient dans un MTU standard 1500 ; augmenter uniquement si le
# réseau supporte des jumbo frames de bout en bout (interface hôte ET switch).
BASLER_PACKET_SIZE = int(os.environ.get("WEBRTC_BASLER_PACKET_SIZE", "1440"))
DEVICE_INDEX = int(os.environ.get("WEBRTC_CAMERA_INDEX", "0"))
WIDTH = int(os.environ.get("WEBRTC_CAMERA_WIDTH", "1920"))
HEIGHT = int(os.environ.get("WEBRTC_CAMERA_HEIGHT", "1080"))
FPS = int(os.environ.get("WEBRTC_CAMERA_FPS", "30"))

# Encodeur : "" (défaut, logiciel x264, inchangé), "nvenc" ou "v4l2m2m" — même
# convention qu'à l'époque du pipeline `/offer` (voir ORIN_NANO.md). Ici c'est
# le binaire ffmpeg CLI qui encode — plus aucun encodage en process.
HW_ENCODER = os.environ.get("WEBRTC_HW_ENCODER", "")
FFMPEG_BIN = os.environ.get("MEDIAMTX_FFMPEG_BIN", "./mediamtx_test/ffmpeg")
RTSP_URL = os.environ.get("MEDIAMTX_RTSP_URL", "rtsp://localhost:8554/cam")
# Bitrate explicite pour les encodeurs matériels (nvenc en mode CBR en a
# besoin pour un débit cohérent) — le chemin logiciel garde son réglage par
# défaut existant (CRF x264 implicite), inchangé pour ne rien risquer là où
# ça fonctionne déjà.
HW_BITRATE = os.environ.get("MEDIAMTX_HW_BITRATE", "4M")
# Niveau H.264 du chemin logiciel (libx264). « 3.1 » codé en dur plafonnait à
# 3600 macroblocs/frame (1280x720) : un 1920x1080 (8160 MB) était hors norme,
# et certains décodeurs le refusent ou le décodent mal. 4.0 couvre jusqu'à
# 1920x1080 @ 30 fps. À forcer via MEDIAMTX_H264_LEVEL pour une autre caméra.
H264_LEVEL = os.environ.get("MEDIAMTX_H264_LEVEL", "4.0")
FFMPEG_LOG = os.environ.get("MEDIAMTX_FFMPEG_LOG", "mediamtx_test/ffmpeg.log")
# "nvv4l2" (Jetson uniquement) : encodage matériel réel via le plugin GStreamer
# propriétaire NVIDIA `nvv4l2h264enc` (paquet système `nvidia-l4t-gstreamer`,
# PAS installé par défaut par ce dépôt — voir ORIN_NANO.md). Contrairement à
# "nvenc"/"v4l2m2m" ci-dessus (confirmés non fonctionnels sur Jetson via
# ffmpeg — mauvaise API / device factice, voir ORIN_NANO.md), celui-ci engage
# vraiment le bloc NVENC du Tegra (confirmé : ~100x temps réel en test, contre
# ~1.7x en logiciel sur ce même Jetson).
GST_BIN = os.environ.get("MEDIAMTX_GST_BIN", "gst-launch-1.0")
# Fenêtre pendant laquelle une mort précoce de ffmpeg est traitée comme un
# échec d'ouverture de l'encodeur matériel (→ repli logiciel), pas comme un
# problème en cours de route.
HW_GRACE_SECONDS = 2.0

# Suivi de cible exécuté ICI, sur la frame brute EN AMONT de l'encodage (voir
# SUIVI_SERVEUR.md). Désactivé par défaut : tant que la variable n'est pas
# posée, le chemin vidéo est strictement celui d'avant — aucun thread, aucune
# socket, et `tracking_link`/`tracker_server` ne sont même pas importés (même
# prudence que WEBRTC_HW_ENCODER).
SERVER_TRACKING = os.environ.get("SERVER_TRACKING", "") not in ("", "0", "false")
# Pilotage des réglages caméra depuis le panneau « Caméra » (voir
# camera_link.py). Contrairement au suivi, ACTIF par défaut (opt-out) : c'est
# le seul chemin par lequel l'opérateur peut régler l'exposition, et il ne
# coûte qu'un thread à 10 Hz. Ne s'engage de toute façon que si la source est
# une caméra Basler — une webcam V4L2 n'a aucun de ces nœuds.
SERVER_CAMERA_CONTROL = os.environ.get("SERVER_CAMERA_CONTROL", "1") not in ("0", "false", "")
# `/ws/gimbal` de server.py. Le port suit WEBRTC_PORT s'il est dans
# l'environnement — les deux process sont lancés depuis le même shell en
# pratique, et README.md documente un déploiement sur 8080 : sans ça, une
# configuration non standard échouerait silencieusement.
TRACK_WS_URL = os.environ.get(
    "MEDIAMTX_TRACK_WS_URL",
    f"ws://localhost:{os.environ.get('WEBRTC_PORT', '8080')}/ws/gimbal")
# Racine des enregistrements — DOIT correspondre au RECORD_DIR de server.py.
# Le serveur n'envoie qu'un identifiant de session : son chemin absolu ne
# regarde pas les navigateurs, qui reçoivent eux aussi le broadcast gimbal.
RECORD_DIR = os.environ.get(
    "RECORD_DIR", os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings"))
# Cadence du suivi. Inutile de suivre à FPS : le gimbal glisse à vitesse
# angulaire finie, 15-20 Hz suffisent largement — et c'est ce qui borne le
# nombre de copies de frame par seconde (voir TrackingLink.submit).
TRACK_HZ = float(os.environ.get("MEDIAMTX_TRACK_HZ", "20"))
TRACK_PROC_W = int(os.environ.get("MEDIAMTX_TRACK_PROC_W", "480"))

_BACKEND = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_V4L2

_OUTPUT_ARGS = ["-f", "rtsp", "-rtsp_transport", "tcp", RTSP_URL]


def _common_args(width, height, fps):
    # width/height doivent être la résolution RÉELLEMENT délivrée par la
    # caméra (voir _actual_dimensions) : un décalage avec ce que la caméra
    # envoie corromprait le flux (ffmpeg réinterpréterait des octets bruts
    # avec les mauvaises dimensions).
    #
    # `fps` suit la même règle et vient de `_actual_fps` : une source de rejeu
    # porte la cadence ENREGISTRÉE, qui n'a aucune raison d'égaler
    # WEBRTC_CAMERA_FPS. Lire le global ici ferait jouer le flux à la mauvaise
    # vitesse, sans qu'aucune erreur ne le signale.
    return [
        "-f", "rawvideo", "-pixel_format", "bgr24",
        "-video_size", f"{width}x{height}", "-framerate", str(fps), "-i", "-",
    ]


def _encoder_args(hw_encoder):
    if hw_encoder == "nvenc":
        return ["-c:v", "h264_nvenc", "-preset", "p1", "-tune", "ll", "-rc", "cbr", "-b:v", HW_BITRATE, "-profile:v", "baseline", "-pix_fmt", "yuv420p"]
    if hw_encoder == "v4l2m2m":
        return ["-c:v", "h264_v4l2m2m", "-b:v", HW_BITRATE, "-pix_fmt", "yuv420p"]
    return ["-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency", "-profile:v", "baseline", "-level", H264_LEVEL, "-pix_fmt", "yuv420p", "-g", "60"]


def _launch_ffmpeg(hw_encoder, log_file, width, height, fps):
    args = [FFMPEG_BIN, *_common_args(width, height, fps), *_encoder_args(hw_encoder), *_OUTPUT_ARGS]
    return subprocess.Popen(args, stdin=subprocess.PIPE, stdout=log_file, stderr=subprocess.STDOUT)


def _parse_bitrate(value):
    # Même convention que MEDIAMTX_HW_BITRATE pour les encodeurs ffmpeg
    # ("4M", "500k"...) — nvv4l2h264enc veut un entier brut en bits/s.
    value = value.strip().upper()
    if value.endswith("M"):
        return int(float(value[:-1]) * 1_000_000)
    if value.endswith("K"):
        return int(float(value[:-1]) * 1_000)
    return int(value)


class _GstHwPipeline:
    """Bundle le process GStreamer (encodage matériel réel) et le process
    ffmpeg qui le suit (remuxage RTSP sans ré-encoder, `-c copy`) — exposé
    avec assez de l'interface de `subprocess.Popen` (`.stdin`, `.poll()`,
    `.kill()`, `.wait()`) pour rester interchangeable avec le `Popen` unique
    des autres chemins d'encodage, sans toucher à `_prime_and_check`/`main`.

    Un seul process ne suffit pas : ni `h264parse` ni `rtspclientsink` ne
    sont disponibles sur ce système (`gst-plugins-bad` absent) — GStreamer
    ne sait donc pas pousser vers RTSP lui-même. C'est ffmpeg qui s'en
    charge en aval, sans ré-encoder.
    """

    def __init__(self, gst_proc, ffmpeg_proc):
        self._gst_proc = gst_proc
        self._ffmpeg_proc = ffmpeg_proc
        self.stdin = gst_proc.stdin

    def poll(self):
        # Le premier des deux qui meurt signale l'échec du pipeline, peu
        # importe lequel — l'autre suit de toute façon (SIGPIPE en amont,
        # EOF en aval).
        return self._gst_proc.poll() if self._gst_proc.poll() is not None else self._ffmpeg_proc.poll()

    def kill(self):
        self._gst_proc.kill()
        self._ffmpeg_proc.kill()

    def wait(self, timeout=None):
        self._gst_proc.wait(timeout=timeout)
        self._ffmpeg_proc.wait(timeout=timeout)


def _launch_gst_hw_pipeline(log_file, width, height, fps):
    """Encodage matériel réel via le bloc NVENC du Tegra (voir ORIN_NANO.md
    pour le diagnostic complet de pourquoi `h264_nvenc`/`h264_v4l2m2m`
    d'ffmpeg ne l'engagent PAS). `rawvideoparse` lit les octets BGR24 bruts
    (mêmes frames que les autres chemins, mêmes dimensions) ; `nvvidconv`
    n'accepte pas `BGR` directement en entrée système (confirmé : seulement
    `BGRx`/`RGBA`/formats YUV — voir ses SINK caps), d'où le passage par
    `videoconvert` (logiciel, mais un simple réarrangement mémoire, pas un
    encodage — coût négligeable face à `nvv4l2h264enc`).
    """
    bitrate = _parse_bitrate(HW_BITRATE)
    gst_cmd = [
        GST_BIN, "-q",
        "fdsrc", "fd=0", "!",
        "rawvideoparse", "format=bgr", f"width={width}", f"height={height}", f"framerate={fps}/1", "!",
        "videoconvert", "!",
        "video/x-raw,format=BGRx", "!",
        "nvvidconv", "!",
        "video/x-raw(memory:NVMM),format=I420", "!",
        "nvv4l2h264enc", f"bitrate={bitrate}", "control-rate=1", "insert-sps-pps=true", "!",
        "fdsink", "fd=1",
    ]
    gst_proc = subprocess.Popen(gst_cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log_file)

    ffmpeg_cmd = [
        FFMPEG_BIN, "-f", "h264", "-framerate", str(fps), "-i", "-",
        "-c", "copy", "-use_wallclock_as_timestamps", "1",
        *_OUTPUT_ARGS,
    ]
    ffmpeg_proc = subprocess.Popen(ffmpeg_cmd, stdin=gst_proc.stdout, stdout=log_file, stderr=subprocess.STDOUT)
    gst_proc.stdout.close()  # laisser ffmpeg seul propriétaire de ce bout du tube

    return _GstHwPipeline(gst_proc, ffmpeg_proc)


def _launch_encoder(hw_encoder, log_file, width, height, fps):
    if hw_encoder == "nvv4l2":
        return _launch_gst_hw_pipeline(log_file, width, height, fps)
    return _launch_ffmpeg(hw_encoder, log_file, width, height, fps)


class _FramePacer:
    """Cadence la boucle read → write à la cadence ANNONCÉE à ffmpeg.

    ffmpeg lit un `rawvideo` sur un pipe avec `-framerate N` mais sans `-re` :
    il consomme aussi vite qu'il encode, et horodate chaque image à 1/N s. Tant
    que l'encodeur est plus lent que la source (x264 sur le Jetson), la
    contre-pression masque le défaut. Dès qu'il est plus rapide — un PC de
    développement au rejeu, ou un encodeur matériel — la boucle lui envoie des
    DOUBLONS à sa vitesse (les sources ne bloquent pas, voir replay_capture.py
    et BaslerCameraCapture.read) : mesuré 208 i/s annoncées à 30, soit des
    horodatages 6,9× trop rapides, que le tampon de gigue du navigateur jette —
    d'où ~6 fps affichés.

    L'attente a lieu AVANT la lecture : on lit l'image la plus fraîche juste
    avant de l'écrire, sans la latence d'un `-re` côté ffmpeg (qui ferait
    patienter une image déjà lue). En retard, on rattrape sans rafale.
    """

    def __init__(self, fps):
        self._period = 1.0 / float(fps) if fps and fps > 0 else 0.0
        self._next = 0.0

    def wait(self):
        if not self._period:
            return
        now = time.monotonic()
        if now < self._next:
            time.sleep(self._next - now)
        self._next = max(self._next + self._period, time.monotonic())


def _prime_and_check(proc, cap, seconds, fps):
    """Écrit de VRAIES frames caméra dans stdin pendant `seconds` — un
    encodeur matériel n'ouvre le codec qu'en recevant des données à encoder,
    donc c'est seulement en lui donnant des frames qu'on peut observer un
    échec d'ouverture (rester juste "endormi en attente" ne le déclenche
    jamais). Retourne False si le process meurt pendant cette fenêtre.

    ⚠️ NOTE : pas de hook de suivi ici, VOLONTAIREMENT — le suivi démarre APRÈS
    l'amorçage (voir main()). Cette fonction est un SECOND exemplaire du chemin
    read → draw_timestamp → write : toute logique par frame ajoutée à la boucle
    de main() ne passera PAS par ici. Rien à suivre pendant cette fenêtre de
    ≤ HW_GRACE_SECONDS de toute façon (aucune ROI désignée, lien WS pas encore
    ouvert, et le repli logiciel peut tuer puis relancer ffmpeg)."""
    deadline = time.time() + seconds
    pacer = _FramePacer(fps)
    while time.time() < deadline:
        pacer.wait()
        ok, frame = cap.read()
        if not ok:
            continue
        draw_timestamp(frame)
        try:
            proc.stdin.write(frame.tobytes())
            proc.stdin.flush()
        except (BrokenPipeError, OSError):
            return False
        if proc.poll() is not None:
            return False
    return proc.poll() is None


def _start_publisher_ffmpeg(cap, width, height, fps):
    """Lance l'encodeur demandé ; si celui-ci meurt (ou ne démarre même pas)
    pendant qu'on lui envoie de vraies frames dans les `HW_GRACE_SECONDS` qui
    suivent (échec d'ouverture matériel), relance en logiciel."""
    log_file = open(FFMPEG_LOG, "ab")
    active = HW_ENCODER if HW_ENCODER else None

    if active:
        try:
            proc = _launch_encoder(active, log_file, width, height, fps)
            primed_ok = _prime_and_check(proc, cap, HW_GRACE_SECONDS, fps)
        except Exception:
            logger.exception("Échec du lancement de l'encodeur matériel '%s'", active)
            proc, primed_ok = None, False

        if not primed_ok:
            logger.warning(
                "Encodeur matériel '%s' n'a pas démarré%s — repli sur libx264 (logiciel). Voir %s pour le détail.",
                active,
                f" (process terminé après réception de frames, code {proc.poll()})" if proc is not None else "",
                FFMPEG_LOG,
            )
            if proc is not None:
                try:
                    proc.kill()
                    proc.wait(timeout=3)
                except Exception:
                    pass
            proc = _launch_ffmpeg(None, log_file, width, height, fps)
        else:
            logger.info("Encodeur vidéo matériel actif : %s", active)
        return proc

    return _launch_ffmpeg(None, log_file, width, height, fps)


class _TestPatternCapture:
    """Mire de test synthétique à l'interface `cv2.VideoCapture` — pour
    exercer tout le pipeline (encodage, MediaMTX, WHEP, télémétrie, HUD) sans
    aucune caméra branchée. Porté du `TestPatternVideoStreamTrack` de l'ancien
    pipeline `/offer`, moins la dépendance à PyAV/aiortc.

    N'horodate PAS elle-même : c'est la boucle de `main()` qui appelle
    `draw_timestamp`, comme pour toute autre source.
    """

    def __init__(self, width, height, fps):
        self._width, self._height = int(width), int(height)
        self._period = 1.0 / float(fps)
        self._next_due = 0.0

    def read(self):
        # Cadencée à FPS : sans cette attente la boucle appelante génèrerait des
        # frames à plein CPU pour les jeter dans un ffmpeg qui n'en veut pas
        # plus. Une VRAIE caméra ne doit jamais bloquer dans `read()` (voir
        # `BaslerCameraCapture.read`) ; ici la source EST l'horloge.
        now = time.monotonic()
        if now < self._next_due:
            time.sleep(self._next_due - now)
        self._next_due = max(self._next_due + self._period, time.monotonic())

        w, h = self._width, self._height
        now_ms = int(time.time() * 1000)
        # Fond qui dérive lentement en teinte → permet de juger la fluidité à l'œil.
        hue = (now_ms // 20) % 180
        hsv = np.full((h, w, 3), (hue, 200, 60), dtype=np.uint8)
        img = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        clock = time.strftime("%H:%M:%S", time.localtime(now_ms / 1000)) + f".{now_ms % 1000:03d}"
        cv2.putText(img, clock, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (255, 255, 255), 3, cv2.LINE_AA)
        cv2.putText(img, "mire de test (sans camera)", (20, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        return True, img

    def release(self):
        pass

    stop = release


def _open_capture(backend=None, replay_dir=None, replay_anchor_ms=0.0):
    backend = backend or CAMERA_BACKEND
    if backend == "testpattern":
        logger.info("Source vidéo : mire de test synthétique (aucune caméra) %dx%d @ %d fps",
                    WIDTH, HEIGHT, FPS)
        return _TestPatternCapture(WIDTH, HEIGHT, FPS)

    if backend == "replay":
        # AUCUNE caméra touchée, et pas de pypylon : ce backend rejoue un
        # enregistrement RÉEL (voir replay_capture.py / record_session.py).
        # Contrairement à `testpattern`, les pixels sont ceux d'une vraie
        # scène — donc le suivi, la profondeur et la fusion ont quelque chose
        # à se mettre sous la dent.
        from record_replay.replay_capture import RecordedVideoCapture
        logger.info("Source vidéo : REJEU d'un enregistrement")
        return RecordedVideoCapture(replay_dir, anchor_ms=replay_anchor_ms)

    if backend == "blaze":
        from cameras.blaze_camera import BlazeCameraCapture
        logger.info(
            "Source vidéo : caméra Basler blaze (ToF, GigE Vision)%s",
            f" — serial={BLAZE_SERIAL}" if BLAZE_SERIAL else "",
        )
        return BlazeCameraCapture(serial_number=BLAZE_SERIAL)

    if backend == "basler":
        from cameras.basler_camera import BaslerCameraCapture
        logger.info(
            "Source vidéo : caméra Basler (GigE Vision)%s",
            f" — serial={BASLER_SERIAL}" if BASLER_SERIAL else "",
        )
        return BaslerCameraCapture(
            serial_number=BASLER_SERIAL, width=WIDTH, height=HEIGHT, fps=FPS,
            packet_size=BASLER_PACKET_SIZE,
        )

    cap = cv2.VideoCapture(DEVICE_INDEX, _BACKEND)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    if not cap.isOpened():
        raise RuntimeError(f"Impossible d'ouvrir la caméra (device_index={DEVICE_INDEX})")
    return cap


def _actual_dimensions(cap):
    # La résolution demandée (WIDTH/HEIGHT) peut être clampée par la caméra
    # (voir basler_camera.py::_configure) — on lit ici ce qui est vraiment
    # configuré plutôt que de supposer que la demande a été honorée telle
    # quelle, pour que _common_args() donne à ffmpeg les vraies dimensions.
    #
    # Interrogation par CANARD plutôt que par `isinstance` : toute source qui
    # connaît sa propre taille la déclare, et c'est le cas des trois qui
    # comptent (Basler, blaze, rejeu). La chaîne d'`isinstance` d'avant forçait
    # ce module à importer chaque classe concrète — donc pypylon — et faisait
    # du 640×480 de la blaze un fait DUPLIQUÉ ici alors que `intrinsics` le
    # porte déjà.
    width, height = getattr(cap, "width", None), getattr(cap, "height", None)
    if width and height:
        return int(width), int(height)
    if isinstance(cap, _TestPatternCapture):
        return WIDTH, HEIGHT
    return int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))


def _actual_fps(cap):
    """Cadence à annoncer à ffmpeg.

    Une source de rejeu porte la cadence RÉELLEMENT enregistrée, qui n'a aucune
    raison d'égaler `WEBRTC_CAMERA_FPS` : sans ça le flux jouerait trop vite ou
    trop lentement, et rien ne le signalerait. Les caméras réelles ne déclarent
    pas de `fps` (leur cadence de livraison est dictée par la contre-pression
    d'ffmpeg, pas par le capteur), donc elles retombent sur le réglage demandé
    — comportement inchangé.
    """
    fps = getattr(cap, "fps", None)
    return float(fps) if fps else FPS


# --- Assistant d'étalonnage ---------------------------------------------------
#
# Le mode étalonnage vit DANS ce process pour la même raison que dans
# `depth_publisher.py` : les GigE s'ouvrent en accès exclusif. Mais ici l'
# argument est plus fort encore — l'opérateur a besoin de VOIR le flux couleur
# pour savoir où poser la mire, et c'est exactement ce flux qu'un process
# d'étalonnage séparé viendrait de couper en prenant la caméra.
#
# Conséquence : contrairement à la profondeur, LE FLUX VIDÉO NE S'ARRÊTE JAMAIS
# pendant une session. Rien n'est reconfiguré sur la acA1300 ; on ne fait que
# lire, en plus, la dernière frame déjà capturée pour le pipeline.
CALIB_ENABLED = os.environ.get("CALIB_ENABLED", "1") not in ("0", "", "false", "False")
CALIB_WS_URL = os.environ.get(
    "CALIB_WS_URL", TRACK_WS_URL.replace("/ws/gimbal", "/ws/calib"))


class ColorCalibSource:
    """Adapte la caméra couleur DÉJÀ OUVERTE au protocole de `calib_link`.

    Elle n'ouvre rien et ne configure rien : elle relit la dernière frame que la
    boucle vidéo a de toute façon capturée. Le coût pour le pipeline est un
    `copy()` à 3 Hz.
    """

    def __init__(self, capture):
        self._capture = capture

    def describe_device(self):
        # `BaslerCameraCapture` n'expose ni `.geometry`, ni `.serial_number`,
        # ni `.model_name` (les précédents noms utilisés ici) -- seulement
        # `.describe()["device"]` (voir basler_camera.py, déjà utilisé plus
        # bas dans ce fichier pour le log de démarrage). Le mauvais nom
        # d'attribut ne levait pas d'exception (`getattr(..., None)`), donc
        # ça envoyait silencieusement model=None/serial=None/largeur-hauteur
        # de repli au lieu des vraies valeurs -- vu dans l'assistant
        # d'étalonnage comme "? · ? · 1920×1080".
        try:
            device = self._capture.describe()["device"]
        except Exception:
            device = {}
        return {"role": "calib_color", "source": "live",
                "serial": device.get("serial"),
                "model": device.get("model"),
                "width": device.get("width") or WIDTH,
                "height": device.get("height") or HEIGHT}

    def read_gray_stamped(self):
        return self._capture.read_latest_stamped()

    def enter_calibration_mode(self):
        """Rien à faire : la acA1300 diffuse déjà ce qu'il faut.

        C'est l'asymétrie qui rend l'étape H risquée côté blaze et triviale ici
        — là-bas il faut basculer un composant GenICam et suspendre la
        profondeur, ici la mire est visible dans le flux de production tel quel.
        """
        return True

    def exit_calibration_mode(self):
        return True


def _open_calib_source(cap, backend=None):
    """Source d'étalonnage assortie au backend vidéo.

    Les backends sans matériel rejouent les paires versionnées, par le MÊME code
    de capture que sur la Jetson. Une source qui n'expose pas
    `read_latest_stamped()` (une webcam USB via `cv2.VideoCapture`) est écartée
    explicitement : lire dedans volerait des frames à ffmpeg, et son horodatage
    serait celui du sondage, pas celui de la capture — donc inutilisable pour la
    règle des 60 ms.
    """
    if (backend or CAMERA_BACKEND) in ("replay", "testpattern"):
        from calib.calib_replay import FixtureCalibSource
        logger.info("Source d'étalonnage : paires versionnées (fixture)")
        return FixtureCalibSource("calib_color")
    if hasattr(cap, "read_latest_stamped"):
        return ColorCalibSource(cap)
    logger.info("Assistant d'étalonnage inactif : la source vidéo (%s) n'horodate "
                "pas ses frames", CAMERA_BACKEND)
    return None


def _start_calib_link(cap, backend=None):
    if not CALIB_ENABLED:
        return None
    try:
        source = _open_calib_source(cap, backend)
        if source is None:
            return None
        from links.calib_link import CalibLink
        calib = CalibLink(CALIB_WS_URL, "calib_color", source)
        calib.start()
        return calib
    except Exception:
        # L'étalonnage est un CONFORT ; la diffusion vidéo est la mission.
        logger.exception("Lien d'étalonnage indisponible — vidéo inchangée")
        return None


def _desired(command):
    """Mode VOULU par le serveur, sous la forme `(backend, session)`.

    `direct` ne veut pas dire « caméra » : il veut dire « reviens à ton backend
    de DÉMARRAGE », lequel est lui-même un rejeu dans la pile sans matériel
    (REJEU_WINDOWS.md, `start_replay.ps1`). Comparer des couples plutôt que de
    tester l'action seule est ce qui évite de prendre ce rejeu de démarrage
    pour un rejeu commandé — la confusion démontait puis remontait le pipeline
    en boucle, sans jamais publier une frame.
    """
    if command.get("action") == "replay":
        return "replay", str(command.get("session") or "")
    return CAMERA_BACKEND, None


def _run_pipeline(control, backend, replay_session=None, replay_anchor_ms=0.0):
    replay_dir = (os.path.join(RECORD_DIR, replay_session) if replay_session else None)
    cap = _open_capture(backend, replay_dir, replay_anchor_ms)
    width, height = _actual_dimensions(cap)
    if (width, height) != (WIDTH, HEIGHT):
        logger.info(
            "Résolution effective de la caméra : %dx%d (demandée : %dx%d)",
            width, height, WIDTH, HEIGHT,
        )

    fps = _actual_fps(cap)
    if fps != FPS:
        logger.info("Cadence effective de la source : %.2f fps (demandée : %d)", fps, FPS)

    proc = _start_publisher_ffmpeg(cap, width, height, fps)

    # UN SEUL socket vers /ws/gimbal pour les deux participants (suivi et
    # caméra) : le serveur diffuse de toute façon l'état complet dans le même
    # message périodique, donc une seconde connexion ne ferait que doubler le
    # trafic descendant. Voir server_link.py.
    # `CameraControlLink` n'appelle QUE `apply_params()` et `describe()` (voir
    # camera_link.py:108/126) : l'`isinstance(cap, BaslerCameraCapture)` d'avant
    # était donc plus étroit que le besoin réel, et fermait le panneau à toute
    # autre source qui expose ces deux méthodes — dont le rejeu, qui répond
    # avec les VRAIES bornes GenICam enregistrées.
    camera_capable = hasattr(cap, "apply_params") and hasattr(cap, "describe")
    want_camera = SERVER_CAMERA_CONTROL and camera_capable
    if SERVER_CAMERA_CONTROL and not camera_capable:
        logger.info("Pilotage caméra inactif : la source (%s) n'expose pas de "
                    "réglages GenICam", backend)

    server_link = None
    link = None
    camera_ctl = None
    if SERVER_TRACKING or want_camera:
        from links.server_link import ServerLink
        server_link = ServerLink(TRACK_WS_URL)

    if want_camera:
        # `camera_link` n'importe ni cv2 ni tracker_server : un déploiement
        # « caméra pilotable, sans suivi » ne tire donc pas les moteurs de
        # vision. Import différé par symétrie avec le suivi.
        from links.camera_link import CameraControlLink
        try:
            model = cap.describe()["device"].get("model")
        except Exception:
            model = None
        slot = server_link.register("camera", hello={"model": model})
        camera_ctl = CameraControlLink(slot, cap)
        slot.bind(camera_ctl.on_message)

    if SERVER_TRACKING:
        # Import DIFFÉRÉ : un déploiement qui n'active pas le suivi n'a ainsi
        # besoin de rien de tracker_server.
        from links.tracking_link import TrackingLink
        slot = server_link.register("tracker", hello={"stream": RTSP_URL})
        link = TrackingLink(slot, width, height, proc_w=TRACK_PROC_W, hz=TRACK_HZ)
        slot.bind(link.on_message)

    # Le socket s'ouvre APRÈS l'enregistrement de tous les rôles : les `hello`
    # partent à la connexion, et le serveur arbitre les rôles dessus.
    if server_link is not None:
        server_link.start()
    if camera_ctl is not None:
        camera_ctl.start()
    if link is not None:
        link.start()
    calib = _start_calib_link(cap, backend)

    # « replay » désigne un rejeu COMMANDÉ. Un publisher démarré sur un
    # backend de rejeu est dans son état normal et répond « direct », sinon le
    # serveur attendrait une transition déjà acquise.
    control.ack("replay" if replay_session else "direct",
                mode=backend, session=replay_session)

    last_refresh = time.monotonic()
    pacer = _FramePacer(fps)
    try:
        while True:
            command = control.command()
            if (command.get("action") == "suspend"
                    or _desired(command) != (backend, replay_session)):
                break
            now = time.monotonic()
            if now - last_refresh >= 2.0:
                # Republie l'accusé : répare l'état vu par le serveur après
                # une reconnexion du socket de contrôle.
                last_refresh = now
                control.refresh()
            pacer.wait()
            ok, frame = cap.read()
            if not ok:
                continue
            if link is not None:
                # AVANT draw_timestamp, impérativement : voir TrackingLink.submit
                # (la bande d'horodatage est une usine à faux coins/arêtes ET une
                # écriture concurrente sur ce même tableau). Cadencé à TRACK_HZ
                # et sans copie tant qu'aucune ROI n'est désignée.
                link.submit(frame)
            draw_timestamp(frame)
            try:
                # Vue sur le tableau, pas `tobytes()` : une copie de moins par
                # image (3,9 Mo en 1280×1024 BGR, ~120 Mo/s à 30 fps). Déjà
                # contigu après le `.copy()` de `read()` : ascontiguousarray ne
                # copie alors rien.
                proc.stdin.write(memoryview(np.ascontiguousarray(frame)))
                proc.stdin.flush()
            except (BrokenPipeError, OSError):
                logger.error("ffmpeg s'est arrêté de manière inattendue (code %s) — voir %s.", proc.poll(), FFMPEG_LOG)
                raise
    finally:
        # Le suivi et le pilotage caméra s'arrêtent EN PREMIER :
        # basler_camera.py documente un vrai plantage natif quand une capture
        # continue après la libération — et une écriture de réglage en vol
        # pendant `Close()` est le même genre de piège.
        if calib is not None:
            calib.stop()
        if link is not None:
            link.stop()
        if camera_ctl is not None:
            camera_ctl.stop()
        if server_link is not None:
            server_link.stop()
        cap.release()
        if proc.stdin:
            proc.stdin.close()
        proc.wait(timeout=5)


def main():
    from links.server_link import ServerLink
    from record_replay.publisher_recording_control import PublisherRecordingControl

    # Ce lien ne possède pas la caméra et survit aux changements de pipeline.
    # Il est donc encore capable d'accuser réception une fois la caméra
    # effectivement libérée.
    control_link = ServerLink(TRACK_WS_URL)
    slot = control_link.register("recording_color", hello={
        "bootMode": CAMERA_BACKEND, "state": "direct",
    })
    control = PublisherRecordingControl(slot, "recording_color", CAMERA_BACKEND)
    slot.bind(control.on_message)
    control_link.start()

    backend, replay_session, replay_anchor = CAMERA_BACKEND, None, 0.0
    try:
        while True:
            command = control.command()
            if command.get("action") == "suspend":
                # Le pipeline précédent est déjà entièrement démonté quand on
                # arrive ici : cet accusé garantit l'exclusivité au recorder.
                control.ack("suspended", mode=backend, seq=command.get("seq"))
                while command.get("action") == "suspend":
                    command = control.wait(0.2)
                    control.refresh()

            backend, replay_session = _desired(command)
            replay_anchor = float(command.get("anchorMs") or 0) if replay_session else 0.0

            try:
                _run_pipeline(control, backend, replay_session, replay_anchor)
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                logger.exception("Pipeline vidéo indisponible")
                control.ack("error", mode=backend, session=replay_session, error=exc)
                time.sleep(1.0)
    except KeyboardInterrupt:
        logger.info("Arrêt demandé")
    finally:
        control_link.stop()


if __name__ == "__main__":
    main()

import asyncio
import contextlib
import faulthandler
import hmac
import json
import logging
import math
import os
import re
import sys
import threading
import time
import uuid

import aiohttp
from aiohttp import web

from calib import calib_coverage
from calib import calib_solver
from calib import fusion_calibration
from cameras import camera_network
from motor_drives import pixel_to_turret_angles
from record_replay import recording_format
from record_replay.recording_library import (
    CHUNK as RECORDING_CHUNK, MAX_IMPORT_BYTES, LibraryError, RecordingLibrary,
)
from motor_drives.turret_send import (
    send_turret_angles, azimuth_elevation_to_counts, counts_to_azimuth_elevation, read_current_counts,
    current_hold_target, read_drive_params, read_drive_param, write_drive_param, DRIVE_PARAMS,
    reset_motors, send_turret_path, current_command, path_active, ensure_tilt_reference,
    angle_offsets, set_angle_offsets, freeze_hold,
)
from laser_drive.fake_sf6100 import FakeSf6100Port
from laser_drive.laser_control import LaserController, check_trace_path
from laser_drive.sf6100_driver import Sf6100Driver

ROOT = os.path.dirname(__file__)
FRONTEND_DIST = os.path.join(ROOT, "frontend", "dist")
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("server")
# Gel du serveur (vu 2026-10-05 : boucle bloquée sur un verrou, sourde à
# Ctrl+C/SIGTERM, connexions en attente). Avant de le tuer :
#   kill -USR1 <pid>              -> piles de TOUS les threads dans son stderr
#   py-spy dump --pid <pid>       -> idem, sans rien toucher au process
# faulthandler écrit depuis un gestionnaire C : marche même si la boucle et le
# GIL sont bloqués, là où un handler Python ne s'exécuterait jamais.
if hasattr(faulthandler, "register"):
    import signal
    faulthandler.register(signal.SIGUSR1, all_threads=True)

# "localhost" (défaut) pour le test sur un seul poste. Mettre "0.0.0.0" pour
# rendre le serveur joignable depuis un autre appareil du LAN.
HOST = os.environ.get("WEBRTC_HOST", "localhost")
PORT = int(os.environ.get("WEBRTC_PORT", "8080"))

# Bibliothèque d'enregistrements. Les données lourdes restent sur la machine
# qui possède les capteurs; le navigateur ne reçoit que les ZIP demandés.
RECORD_DIR = os.environ.get("RECORD_DIR", os.path.join(ROOT, "recordings"))
RECORDING_ADMIN_TOKEN = os.environ.get("RECORDING_ADMIN_TOKEN", "")
RECORDING_MAX_SECONDS = 30.0
recording_library = RecordingLibrary(RECORD_DIR)   # montage paresseux, voir sa docstring
recording_viewers = {}                # ws -> est-admin (la charge en depend)
recording_operation_lock = None       # _OperationGuard, posé plus bas
recording_stop_event = threading.Event()
recording_task = None
recording_live_tof_params = {}
recording_state = {
    "operation": "idle", "progress": None, "error": None,
    "activeReplay": None, "source": "direct",
}

# Mode « MediaMTX » (voir docs/MEDIAMTX.md) : un seul encodage
# (publisher ffmpeg externe, hors de ce process) relayé WHEP à N spectateurs
# sans ré-encodage. C'est désormais le SEUL transport vidéo : `/offer`
# (aiortc, un encodage H.264 logiciel par spectateur) et `/ws/video` (JPEG/WS)
# ont été supprimés — tous deux passaient par OpenCV/V4L2, donc étaient
# incapables de voir la caméra GigE Vision du montage réel (pas de
# /dev/videoN). En direct, ce process ne touche aucune caméra : elles sont
# détenues par les publishers. L'unique exception est une capture Record
# explicitement demandée : les publishers libèrent alors leurs capteurs, ce
# serveur les ouvre dans un worker borné à 30 s, puis restaure le direct.
#
# MediaMTX tourne comme process séparé (binaire téléchargé à part, voir
# docs/MEDIAMTX.md) ; localhost par défaut car les deux tournent sur la même
# carte.
MEDIAMTX_HOST = os.environ.get("MEDIAMTX_HOST", "localhost")
MEDIAMTX_WEBRTC_PORT = int(os.environ.get("MEDIAMTX_WEBRTC_PORT", "8889"))
MEDIAMTX_BASE_URL = f"http://{MEDIAMTX_HOST}:{MEDIAMTX_WEBRTC_PORT}"

# Envoi RÉEL des commandes moteur au turret (motor_drives/turret_send.py) —
# DÉSACTIVÉ par défaut (opt-in, pas opt-out) : le mapping matériel (Node IDs,
# comptes/degré) y est encore un placeholder non calibré (voir la docstring
# de turret_send.py), et faire bouger un vrai moteur près de personnes/
# équipement sans calibration confirmée est risqué. Le calcul azimut/élévation et
# son log restent actifs dans tous les cas (voir cmd == "turret_target"
# plus bas) ; seul l'envoi série au driver est conditionné par ce flag.
# Valeur de départ seulement (launch_process.sh --motor) : basculé ensuite à
# chaud par la commande "motors_enable" (interrupteur du panneau DEBUG).
motors_enabled = os.environ.get("TURRET_MOTOR_ENABLE", "") not in ("", "0", "false")

# Driver laser : `mock` (défaut) = vrai driver SF6100 branché sur un émulateur
# du port série (laser_drive/fake_sf6100.py), `sf6100` = port réel LASER_PORT.
# Le contrôleur de tir (laser_drive/laser_control.py) est identique dans les
# deux cas : c'est lui qui applique armement, homme mort et verrous.
LASER_BACKEND = os.environ.get("LASER_BACKEND", "mock")
LASER_PORT = os.environ.get("LASER_PORT", "")

# Échantillons de calibration caméra<->turret (voir cmd == "record_calibration_sample"
# plus bas et motor_drives/calibrate_camera_turret.py, qui consomme ce même fichier).
CALIBRATION_SAMPLES_PATH = os.path.join(ROOT, "motor_drives", "calibration_samples.json")
# Dernière cible tourelle en repère COULEUR (pixel cliqué + profondeur) : la
# référence du bouton « vérifier le centrage » du panneau DEBUG (laser_check).
# Un dict mutable plutôt qu'un global réassigné, pour ne pas avoir à le
# déclarer `global` dans ws_gimbal.
_last_turret_target = {}
# Dernier point VISÉ en 3D (repère caméra couleur, mm) : départ de la ligne
# droite du clic suivant (voir _line_move). Vidé quand on ne le connaît plus
# (pointage direct en angles, Reset).
_last_aim_point_mm = {}
# Chaque clic va en LIGNE DROITE (sur la cible, en 3D) depuis le point visé
# précédent. 0 = saut direct, chaque axe à sa propre allure (trajet courbe).
TURRET_LINE_MOVES = os.environ.get("TURRET_LINE_MOVES", "1") not in ("0", "false", "")
LINE_STEP_MM = 5.0          # pas des points intermédiaires en 3D
LINE_STEP_DEG = 0.25        # pas en angles (repli sans point 3D de départ)
LINE_MAX_POINTS = 400
# Échantillons du chemin COULEUR (pixel couleur + profondeur en repère couleur).
# Fichier distinct, et pas une colonne de plus dans le précédent : un même
# ajustement lancé sur un mélange des deux repères convergerait vers une
# géométrie qui n'existe sur aucun des deux.
CALIBRATION_SAMPLES_COLOR_PATH = os.path.join(ROOT, "motor_drives", "calibration_samples_color.json")


def _append_calibration_sample(sample, path=CALIBRATION_SAMPLES_PATH):
    """Lit-modifie-écrit le fichier JSON de calibration (liste d'objets, voir
    calibrate_camera_turret.py pour le format attendu). Bloquant (I/O disque)
    mais bref et rare (un clic manuel à la fois) -- appelé via run_in_executor
    depuis la coroutine ws_gimbal, jamais directement."""
    samples = []
    if os.path.exists(path):
        try:
            with open(path) as f:
                samples = json.load(f)
        except (json.JSONDecodeError, OSError):
            # Renomme plutôt que d'écraser silencieusement : des points de
            # calibration collectés à la main coûtent cher à refaire, ne pas
            # risquer de les perdre juste parce que le fichier a été touché
            # entre-temps (édition manuelle interrompue, etc.).
            backup_path = path + ".corrompu"
            logger.exception(
                "Fichier de calibration %s illisible/corrompu — renommé en %s, repart avec une liste vide",
                path, backup_path)
            try:
                os.replace(path, backup_path)
            except OSError:
                logger.exception("Échec du renommage de secours de %s", path)
            samples = []
    samples.append(sample)
    with open(path, "w") as f:
        json.dump(samples, f, indent=2)
    return len(samples)


async def mediamtx_whep_proxy(request):
    # Relaie POST (offer SDP) et DELETE (fin de session) vers le WHEP de
    # MediaMTX, pour que le navigateur reste sur une seule origine (pas de
    # CORS, pas de second port à ouvrir sur le LAN) — voir docs/MEDIAMTX.md.
    # `tail` reproduit le chemin MediaMTX tel quel, ex.
    # /mediamtx/cam/whep -> http://<mediamtx>/cam/whep.
    tail = request.match_info["tail"]
    target_url = f"{MEDIAMTX_BASE_URL}/{tail}"
    body = await request.read()

    async with aiohttp.ClientSession() as session:
        async with session.request(
            request.method,
            target_url,
            data=body or None,
            headers={"Content-Type": request.headers.get("Content-Type", "application/sdp")},
        ) as resp:
            resp_body = await resp.read()
            location = resp.headers.get("Location")
            content_type = resp.content_type

    response = web.Response(body=resp_body, status=resp.status)
    if resp_body:
        response.content_type = content_type
    if location:
        # MediaMTX renvoie le chemin de la session WHEP (absolu ou relatif à
        # sa propre racine) — on le fait passer par ce même proxy pour que le
        # DELETE de déconnexion reste sur notre origine.
        path = location
        if path.startswith("http://") or path.startswith("https://"):
            path = "/" + path.split("/", 3)[-1]
        response.headers["Location"] = f"/mediamtx/{path.lstrip('/')}"
    return response


async def index(request):
    return web.FileResponse(os.path.join(FRONTEND_DIST, "index.html"))


async def get_time(request):
    # Sert à mesurer le décalage d'horloge serveur/PC indépendamment du pipeline vidéo
    # (round-trip HTTP simple, sans rapport avec WebRTC/RTP).
    return web.json_response({"epoch_ms": time.time() * 1000})


# --- Gimbal simulé + suivi partagé (boucle serveur, diffusée à tous) -------
# La PERCEPTION (où est la cible : fil, objet…) est faite côté frontend, sur la
# vidéo WebRTC que l'opérateur voit (faible latence, synchro image). Le frontend
# n'envoie ici que la CONSIGNE (le point cible) et le résultat du suivi. Le
# serveur simule le GIMBAL : une position courante (az/élévation) qui glisse
# vers la consigne à vitesse angulaire finie — « comme le vrai ». C'est aussi le
# point d'ancrage pour brancher un vrai driver gimbal (voir ROADMAP Épic 4).
#
# État PARTAGÉ entre tous les onglets connectés (pas par connexion) : il n'y a
# qu'un seul gimbal physique, donc une seule position/consigne, simulée par une
# unique boucle de fond et diffusée à tous — dernier `set` reçu gagne (pas
# d'arbitrage/verrou, cohérent avec un usage mono-opérateur). Le suivi
# (ligne/boîte/statut) est diffusé de la même façon, en coordonnées
# VIDÉO-normalisées (indépendantes du viewport de chaque onglet — voir
# coverTransform.ts côté frontend), pour qu'un second appareil affiche le même
# réticule/la même cible que celui qui a désigné, quel que soit son écran.

# Mapping FOV, identique à l'UI (ModeActionsPanel : ±40° H, ±25° V).
AZ_SPAN = 80.0   # degrés couverts par toute la largeur (0..1)
EL_SPAN = 50.0   # degrés couverts par toute la hauteur (0..1)
GIMBAL_HZ = 50.0
# Borne d'envoi par client de la diffusion gimbal (voir gimbal_broadcast_loop).
# Un client qui la dépasse retarde UNE fois le tic de tous, puis il est fermé :
# elle doit rester nettement sous les 500 ms au-delà desquels un onglet tient la
# liaison pour perdue (useLaser.ts). Un envoi n'attend que si plus de 64 Ko
# sont déjà en souffrance, soit plus d'une seconde de retard : ce client est
# de toute façon hors course.
GIMBAL_SEND_TIMEOUT_S = 0.2
GIMBAL_LOCK_DEG = 0.4   # écart sous lequel on considère la cible atteinte

gimbal_clients = set()
laser = None   # LaserController, créé dans on_startup (boucle asyncio requise)
gimbal = {
    "cur_az": 0.0, "cur_el": 0.0,   # position courante (centre au démarrage)
    "set_az": 0.0, "set_el": 0.0,   # consigne
    "rate": 0.0,                    # deg/s, initialisé après _reactivity_to_rate (def plus bas)
}
# Suivi rediffusé tel quel (coordonnées vidéo-normalisées 0..1) ; `mode` est
# 'line'|'object'|None, `status` 'idle'|'locked'|'lost'.
track_state = {
    "mode": None, "status": "idle",
    "point": None, "line": None, "box": None,
    "angle": 0.0, "score": 0.0,
    # Pourquoi l'amorçage a échoué, quand il a échoué : 'texture' + le nombre de
    # points d'accroche trouvés/requis. Permet au HUD de dire « texture
    # insuffisante — 3/6 » au lieu du « cible perdue » trompeur (la cible n'a
    # jamais été accrochée). None tant que tout va bien.
    "reason": None, "found": 0, "needed": 0,
}
track_owner = None  # WebSocketResponse de l'onglet « contrôleur » courant, ou None

# --- Suivi SERVEUR (voir SUIVI_SERVEUR.md) ---------------------------------
# `track_command` = ce qu'on DEMANDE au moteur de suivi ; `track_state`
# ci-dessus = ce que le moteur RAPPORTE. La commande est rediffusée à
# GIMBAL_HZ dans le même message que track_state : le publisher s'y
# RESYNCHRONISE à chaque tick (au NIVEAU, pas sur front), ce qui règle
# gratuitement la reconnexion, le redémarrage de l'un ou l'autre process, et
# deux onglets qui désignent en même temps. `seq` distingue « même commande
# rediffusée 50×/s » de « nouvelle désignation, ROI identique ».
track_command = {
    "seq": 0,
    "active": False,
    "mode": None,        # 'line' | 'object'
    "box": None,         # {x,y,w,h} VIDÉO-normalisé
    "axes": "both",      # 'x' | 'y' | 'both' — porté de useTargetingMock::stepTrack
    "base": None,        # {x,y} VIDÉO-normalisé : ancre de l'axe NON suivi
}
track_command_owner = None   # onglet ayant émis le start_track courant
track_source = None          # socket qui ALIMENTE track_state (publisher ou onglet)
tracker_sources = set()      # sockets ayant annoncé {"cmd":"hello","role":"tracker"}
# Horloges SERVEUR uniquement (time.monotonic) — ne traversent jamais le fil,
# donc aucune hypothèse d'horloge partagée avec le publisher.
_track_cmd_ts = 0.0          # dernier start_track/stop_track
_track_state_ts = 0.0        # dernier cmd:"track" reçu
_set_ignored_logged = False  # limite le log « set ignoré » à 1 par activation

TRACK_STALE_S = 1.0    # sans cmd:"track" au-delà → on force « perdu »
TRACK_ORPHAN_S = 5.0   # commande active sans aucune source de suivi → relâchée

# --- Pilotage CAMÉRA (voir camera_link.py) ---------------------------------
# La caméra n'est PAS dans ce process : elle est détenue par
# `mediamtx_publisher.py`. Ce serveur ne fait que (a) tenir la commande
# courante, la rediffuser inconditionnellement pour que le publisher s'y
# resynchronise au niveau, (b) la mémoriser sur la carte, et (c) relayer aux
# onglets le rapport de capacités que le publisher remonte.
#
# Clés LOGIQUES sur le fil, jamais de noms GenICam bruts : c'est ce qui rend
# IMPOSSIBLE l'écriture de `Width` par un client bogué, qui cisaillerait le
# flux définitivement (voir `_assert_geometry_unchanged` dans
# basler_camera.py). Un nom absent de cette table n'atteint jamais la caméra.
CAMERA_PARAM_TYPES = {
    "exposure_auto": "enum",     # Off | Once | Continuous
    "exposure_time": "float",    # µs
    "exposure_upper": "float",   # µs — plafond de l'auto-exposition
    "auto_target": "float",      # cible de luminosité de l'auto (unité lue sur la caméra)
    "gain_auto": "enum",
    "gain": "float",             # dB (SFNC 2.x) ou DN (SFNC 1.x) — unité LUE, jamais supposée
    "wb_auto": "enum",
    "wb_red": "float",
    "wb_green": "float",
    "wb_blue": "float",
    # Échappatoire : autorise une exposition PLUS LONGUE que la période
    # d'image. Utile en scène très sombre, au prix d'une division silencieuse
    # de la cadence réelle de la scène — d'où le choix explicite.
    "exposure_extend": "bool",
}
CAMERA_AUTO_MODES = ("Off", "Once", "Continuous")

# Réglages MÉMORISÉS SUR LA CARTE et réappliqués au démarrage : un redémarrage
# du serveur (ou de la carte) ne doit pas ramener l'exposition aux défauts.
CAMERA_SETTINGS_PATH = os.environ.get(
    "CAMERA_SETTINGS_FILE", os.path.join(ROOT, "camera_settings.json"))

camera_command = {"seq": 0, "params": {}, "reset": False}
camera_report = None      # dernier camera_state remonté par le publisher
camera_rev = 0            # incrémenté à chaque nouveau rapport
camera_sources = set()    # sockets ayant annoncé {"cmd":"hello","role":"camera"}

# Contrôle coordonné des deux pipelines pour capture/rejeu. Ces participants
# utilisent /ws/gimbal uniquement pour les petits messages d'état; aucune
# frame n'y transite.
recording_command = {"seq": 0, "action": "direct", "session": None, "anchorMs": None}
recording_publishers = {}  # role -> {ws, state, bootMode, error}

# --- Profondeur ToF (/ws/depth) --------------------------------------------
#
# Route DÉDIÉE, délibérément pas /ws/gimbal. `gimbal_broadcast_loop` fait un
# `await ws.send_json()` SÉQUENTIEL sur tous les clients à 50 Hz, et la boucle
# de suivi passe par ce même message. Y intercaler une frame de profondeur
# (38 ko en densité moyenne, 614 ko en « full ») retarderait le tick gimbal
# suivant derrière elle — le slew stutterait visiblement. Une seconde
# connexion WebSocket = un second tampon d'émission TCP, indépendant. En prime,
# ni le garde « TEXT uniquement » de ws_gimbal ni les `JSON.parse`
# inconditionnels de useGimbalLink/useCameraLink n'ont à bouger.
DEPTH_DENSITIES = ("low", "medium", "full")
# Borne d'envoi par client : sans elle, un `send_bytes` vers un onglet mort
# mais pas encore fermé bloquerait le relais — donc la profondeur — pour TOUT
# le monde, silencieusement.
DEPTH_SEND_TIMEOUT_S = 0.5
# 4 Mio est le défaut aiohttp. Une frame « full » en fait 0,6 : ça passe
# aujourd'hui, mais une compression ou un capteur plus grand transformerait ce
# défaut en fermeture de connexion sans message d'erreur.
DEPTH_MAX_MSG_SIZE = 8 * 1024 * 1024

depth_viewers = set()     # onglets connectés à /ws/depth (abonnés ou non)
depth_clients = set()     # sous-ensemble ABONNÉ : seuls ceux-là reçoivent le binaire
depth_source = None       # LE publisher (depth_publisher.py) ; au plus un
depth_hello = None        # dernier hello du publisher = intrinsèques caméra
depth_tof = None          # dernier rapport de capacités des réglages ToF
# Réglage PARTAGÉ entre tous les onglets, comme gimbal/track/camera — pas par
# connexion. `seq` sert au publisher à n'appliquer un changement qu'une fois.
depth_config = {"density": "medium", "seq": 0}

# --- Étalonnage RGB ↔ profondeur (bloc `fusion` de depth_state) -------------
#
# Transporté sur /ws/depth et PAS sur /ws/gimbal, pour trois raisons :
#
#  1. le consommateur est le même code que les frames (useDepthLink) : mettre
#     l'extrinsèque ailleurs forcerait une jonction entre deux hooks pour rendre
#     une seule image ;
#  2. `depth_state` a déjà la sémantique voulue — instantané à la connexion puis
#     rediffusion sur changement. C'est le raisonnement « intrinsèques dans
#     chaque frame » appliqué à un état qui, lui, ne change presque jamais ;
#  3. la raison décisive : `camera_state` sur /ws/gimbal est répété à chaque tick
#     de rapport (REPORT_S = 0,5 s) et le broadcast gimbal est séquentiel à
#     50 Hz. Un bloc de ~1 ko y serait soit répété pour rien, soit un one-shot —
#     et /ws/gimbal n'a AUCUN patron de one-shot, tout y est un état rediffusé.
#
# Le chargement lui-même vit dans `fusion_calibration.py`, en bibliothèque
# standard : ce process n'importe ni cv2 ni numpy et doit le rester (voir la
# docstring de ce module).
FUSION_CALIB_FILE = os.environ.get("FUSION_CALIB_FILE") or None
FUSION_CALIB_DIR = os.environ.get("FUSION_CALIB_DIR") or None
FUSION_ENABLED = os.environ.get("FUSION_ENABLED", "1") not in ("0", "false", "False")

# --- Mode rejeu (développement sans Jetson) ---------------------------------
#
# DRAPEAU DE DÉVELOPPEMENT, jamais en production. Quand il est actif, le serveur
# sert l'image couleur d'étalonnage sur `/fusion/replay/color.png` et l'annonce
# dans le bloc `fusion`. Le navigateur en fait un vrai `MediaStream` (canvas +
# captureStream) plutôt qu'un `<img>`, pour que `videoWidth`, l'échantillonnage
# de couleur et `coverTransform` empruntent EXACTEMENT le chemin réel — c'est ce
# qui fait du rejeu une vérification et non une maquette.
#
# Aucun décodage ici : `web.FileResponse` envoie les octets tels quels, donc
# toujours pas d'opencv dans ce process.
FUSION_REPLAY = os.environ.get("FUSION_REPLAY", "0") not in ("0", "", "false", "False")
FUSION_REPLAY_DIR = os.environ.get(
    "FUSION_REPLAY_DIR", os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion"))
FUSION_REPLAY_PAIR = int(os.environ.get("FUSION_REPLAY_PAIR", "0") or 0)

fusion_calib = None      # objet FusionCalibration ; jamais None après le chargement
fusion_rev = 0           # incrémenté à chaque rechargement (Phase 2 : après un solve)
# Dernier triplet couleur PUBLIÉ, pour ne rediffuser `depth_state` que quand la
# géométrie couleur a VRAIMENT changé. Sans ce garde, `camera_rev` bougeant à
# ~2 Hz ajouterait un broadcast à 2 Hz sur tous les onglets, pour rien.
_fusion_color_geom = None


def _color_geom_from_report():
    """Géométrie de la caméra couleur, ou `None` si aucun publisher n'est là.

    C'est une CONTRE-VÉRIFICATION, pas une entrée de calcul : l'autorité sur la
    taille réellement affichée est `HTMLVideoElement.videoWidth` côté navigateur,
    parce que c'est ce que le décodeur H.264 rend vraiment. Ici on ne sert qu'à
    lever `size_mismatch` / `color_serial_mismatch` comme diagnostic.
    """
    if not isinstance(camera_report, dict):
        return None
    device = camera_report.get("device")
    if not isinstance(device, dict):
        return None
    return {k: device.get(k) for k in
            ("width", "height", "serial", "offset_x", "offset_y")}


def _depth_state_message():
    return {"cmd": "depth_state", **depth_config,
            "source": depth_source is not None, "camera": depth_hello,
            "tof": depth_tof,
            # Clé TOUJOURS présente : son absence signifie « serveur antérieur à
            # cette version », son `status` signifie « pas d'étalonnage ». Le
            # frontend doit pouvoir distinguer les deux.
            "fusion": _fusion_block()}


def _replay_image_path():
    return os.path.join(FUSION_REPLAY_DIR, "color_%d.png" % FUSION_REPLAY_PAIR)


def _fusion_block():
    if fusion_calib is None:
        return None
    block = fusion_calib.to_json(_color_geom_from_report(), depth_hello)
    if FUSION_REPLAY:
        # L'index voyage avec l'URL pour que l'interface affiche « FIXTURE n » et
        # qu'on ne puisse pas confondre un rejeu avec du direct.
        size = None
        try:
            size = fusion_calibration.png_size(_replay_image_path())
        except Exception:
            logger.warning("Image de rejeu illisible : %s", _replay_image_path())
        block["replay"] = {
            "image_url": "/fusion/replay/color.png",
            "pair": FUSION_REPLAY_PAIR,
            "width": size[0] if size else None,
            "height": size[1] if size else None,
        }
    return block


async def fusion_replay_image(request):
    """Sert l'image couleur d'étalonnage, en mode rejeu uniquement."""
    if not FUSION_REPLAY:
        raise web.HTTPNotFound(text="mode rejeu inactif (FUSION_REPLAY=0)")
    path = _replay_image_path()
    if not os.path.isfile(path):
        raise web.HTTPNotFound(text="image de rejeu absente : " + path)
    # `no-store` : changer FUSION_REPLAY_PAIR et recharger doit montrer la NOUVELLE
    # paire, pas celle que le navigateur a gardée en cache.
    return web.FileResponse(path, headers={"Cache-Control": "no-store"})


async def _depth_broadcast(message):
    """Diffuse un message TEXT aux onglets. Les sockets mortes sont purgées
    ici plutôt que d'attendre leur `finally` : un onglet fermé brutalement peut
    rester dans l'ensemble jusqu'à l'expiration du heartbeat."""
    dead = set()
    for viewer in depth_viewers:
        try:
            await viewer.send_json(message)
        except Exception:
            dead.add(viewer)
    for viewer in dead:
        depth_viewers.discard(viewer)
        depth_clients.discard(viewer)


async def _notify_depth_subscribers():
    """Tient le publisher au courant du nombre d'abonnés : à zéro, il n'émet
    RIEN. Ce n'est pas une optimisation de confort — le toggle « nuage de
    points » du HUD est éteint par défaut, donc « personne ne regarde » est le
    cas COURANT, et en densité « full » ce serait 12,3 Mo/s brûlés en pure
    perte, en continu."""
    if depth_source is None:
        return
    try:
        await depth_source.send_json({"cmd": "depth_subscribers", "n": len(depth_clients)})
    except Exception:
        logger.warning("Échec de la notification d'abonnés au publisher profondeur")


def _sanitize_camera_params(raw):
    """Ne laisse passer que les clés de `CAMERA_PARAM_TYPES`, au bon type. Les
    BORNES ne sont PAS vérifiées ici : elles dépendent du modèle et sont
    connues du seul process qui tient la caméra, qui clampe à l'écriture."""
    if not isinstance(raw, dict):
        return {}
    clean = {}
    for key, value in raw.items():
        kind = CAMERA_PARAM_TYPES.get(key)
        if kind is None:
            logger.warning("Réglage caméra inconnu ignoré : %r", key)
            continue
        if kind == "enum":
            if value in CAMERA_AUTO_MODES:
                clean[key] = value
        elif kind == "bool":
            clean[key] = bool(value)
        else:
            try:
                f = float(value)
            except (TypeError, ValueError):
                continue
            if math.isfinite(f):
                clean[key] = f
    return clean


def _load_camera_settings():
    try:
        with open(CAMERA_SETTINGS_PATH, "r", encoding="utf-8") as fh:
            stored = json.load(fh)
    except FileNotFoundError:
        return
    except Exception:
        logger.exception("Réglages caméra mémorisés illisibles (%s) — ignorés",
                         CAMERA_SETTINGS_PATH)
        return
    params = _sanitize_camera_params(stored.get("params"))
    if params:
        # `seq` repart à 0 et `reset` reste FAUX : le publisher verra une
        # commande porteuse de réglages et les appliquera. C'est exactement
        # pourquoi `reset` doit être un drapeau explicite — sinon « params
        # vide » et « remettre les défauts » seraient indiscernables.
        camera_command["params"] = params
        logger.info("Réglages caméra mémorisés rechargés (%d clés) depuis %s",
                    len(params), CAMERA_SETTINGS_PATH)


# La mémorisation est COALESCÉE : un clic sur un curseur peut produire
# plusieurs commandes en quelques centaines de millisecondes, et écrire la carte
# SD à ce rythme est à la fois inutile et mauvais pour elle. La commande
# elle-même, en revanche, est diffusée immédiatement — la latence perçue ne
# change pas.
CAMERA_SAVE_DELAY_S = 1.0
_camera_save_task = None


def _schedule_camera_save():
    global _camera_save_task
    if _camera_save_task is not None and not _camera_save_task.done():
        return                      # une écriture est déjà programmée
    try:
        loop = asyncio.get_running_loop()
    except RuntimeError:
        _save_camera_settings()     # hors boucle (tests, chargement) : direct
        return
    _camera_save_task = loop.create_task(_delayed_camera_save())


async def _delayed_camera_save():
    await asyncio.sleep(CAMERA_SAVE_DELAY_S)
    _save_camera_settings()


def _save_camera_settings():
    try:
        tmp = CAMERA_SETTINGS_PATH + ".tmp"
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump({"params": camera_command["params"]}, fh, indent=2, sort_keys=True)
        os.replace(tmp, CAMERA_SETTINGS_PATH)   # remplacement atomique
    except Exception:
        logger.exception("Échec de la mémorisation des réglages caméra (%s)",
                         CAMERA_SETTINGS_PATH)


_load_camera_settings()


def _load_fusion_calibration():
    """Charge l'étalonnage RGB ↔ profondeur. Hors boucle asyncio, comme
    `_load_camera_settings` — même idiome, même moment.

    `fusion_calibration.load()` ne lève jamais : une calibration absente ou
    corrompue doit dégrader l'interface, pas empêcher le serveur de démarrer.
    Le récapitulatif journalisé ici est le contrôle le moins coûteux du
    chantier : il dit d'un coup d'œil quel artefact a été retenu, pour quelles
    caméras, avec quelle qualité et quels avertissements.
    """
    global fusion_calib, fusion_rev
    fusion_rev += 1
    fusion_calib = fusion_calibration.load(
        env_file=FUSION_CALIB_FILE, env_dir=FUSION_CALIB_DIR,
        blaze_serial=os.environ.get("WEBRTC_BLAZE_SERIAL") or None,
        enabled=FUSION_ENABLED, rev=fusion_rev)
    if fusion_calib.status in ("ok", "degraded"):
        logger.info("%s", fusion_calib.summary())
    else:
        logger.warning("%s — pas de recalage RGB↔profondeur", fusion_calib.summary())


_load_fusion_calibration()


def _norm01(v):
    try:
        f = float(v)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(f):
        return None
    return max(0.0, min(1.0, f))


def _norm_pt(p):
    if not isinstance(p, dict):
        return None
    x, y = _norm01(p.get("x")), _norm01(p.get("y"))
    return None if x is None or y is None else {"x": x, "y": y}


def _norm_box(b):
    if not isinstance(b, dict):
        return None
    x, y = _norm01(b.get("x")), _norm01(b.get("y"))
    w, h = _norm01(b.get("w")), _norm01(b.get("h"))
    if None in (x, y, w, h) or w <= 0 or h <= 0:
        return None
    return {"x": x, "y": y, "w": w, "h": h}


def target_to_gimbal_setpoint(x, y):
    # Cible normalisée (0..1) → angles az/élévation. SEAM : ici qu'on enverra la
    # consigne au vrai driver gimbal.
    return (x - 0.5) * AZ_SPAN, (0.5 - y) * EL_SPAN


def gimbal_position_to_target(az, el):
    # Inverse : position gimbal (az/él) → point normalisé (pour le réticule).
    return az / AZ_SPAN + 0.5, 0.5 - el / EL_SPAN


def _reactivity_to_rate(value):
    # Réactivité (0..100) → vitesse angulaire du gimbal (deg/s). ~30 (lent) à
    # ~300 (vif) deg/s ; 60 % ≈ 192 deg/s (balayage plein cadre en ~0,4 s).
    v = max(0.0, min(100.0, float(value)))
    return 30.0 + v / 100.0 * 270.0


gimbal["rate"] = _reactivity_to_rate(60)


def _slew(cur, target, max_step):
    d = target - cur
    if abs(d) <= max_step:
        return target
    return cur + math.copysign(max_step, d)


def _reset_track_state():
    track_state.update({
        "mode": None, "status": "idle",
        "point": None, "line": None, "box": None,
        "angle": 0.0, "score": 0.0,
        "reason": None, "found": 0, "needed": 0,
    })


async def gimbal_broadcast_loop():
    # Tâche de fond UNIQUE pour toute la durée de vie du serveur (voir
    # on_startup/on_shutdown) : fait
    # glisser la position partagée vers la consigne partagée, puis diffuse à
    # TOUS les clients connectés — gimbal ET suivi dans le même message
    # périodique (règle gratuitement le cas d'un nouvel onglet qui rejoint en
    # cours de suivi : il reçoit l'état courant dès le prochain tick).
    global track_command_owner
    period = 1.0 / GIMBAL_HZ
    # Révision du rapport caméra DÉJÀ diffusée : le rapport fait ~1 Ko et les
    # onglets ne réconcilient rien dessus — le renvoyer 50×/s à N onglets
    # serait du gaspillage pur. On ne l'émet donc que quand il change (un
    # onglet qui arrive en cours de session reçoit son instantané dans
    # ws_gimbal, juste après gimbal_clients.add).
    sent_camera_rev = -1
    while True:
        if gimbal_clients:
            try:
                now = time.monotonic()

                # Chien de garde 1 — la source de suivi est muette : ne pas
                # piloter le gimbal sur un point figé (cas « process vivant mais
                # thread de suivi affamé/bloqué »).
                if (track_command["active"] and track_state["status"] != "idle"
                        and now - _track_state_ts > TRACK_STALE_S):
                    track_state["status"] = "lost"
                    track_state["point"] = None

                # Chien de garde 2 — commande active mais AUCUNE source de suivi
                # ne s'est jamais annoncée (publisher pas lancé, SERVER_TRACKING=0)
                # : on relâche, sinon un publisher démarré dix minutes plus tard
                # se mettrait à suivre une ROI morte depuis longtemps.
                if (track_command["active"] and not tracker_sources
                        and now - _track_cmd_ts > TRACK_ORPHAN_S):
                    logger.warning("Aucune source de suivi — commande de suivi relâchée")
                    track_command.update({"active": False, "mode": None,
                                          "box": None, "base": None})
                    track_command["seq"] += 1
                    track_command_owner = None
                    _reset_track_state()

                # Fermeture de la boucle gimbal : point suivi → consigne. Miroir
                # exact de useTargetingMock.ts::stepTrack, filtre d'axes compris.
                # Le garde `locked` reproduit le `trackTargetRef = locked ? point
                # : null` puis `if (!tgt) return` du frontend : hors verrouillage,
                # la consigne TIENT sa dernière valeur.
                if (track_command["active"] and track_state["status"] == "locked"
                        and track_state["point"]):
                    p = track_state["point"]
                    base = track_command["base"] or {"x": 0.5, "y": 0.5}
                    axes = track_command["axes"]
                    # Le frontend applique ce filtre en espace STAGE, nous en
                    # espace VIDÉO : sous `object-fit: cover` les deux ne
                    # diffèrent que par une affine par axe, donc « épingler x sur
                    # base.x » est la même opération. Ne pas « corriger ».
                    tx = base["x"] if axes == "y" else p["x"]
                    ty = base["y"] if axes == "x" else p["y"]
                    gimbal["set_az"], gimbal["set_el"] = target_to_gimbal_setpoint(
                        max(0.0, min(1.0, tx)), max(0.0, min(1.0, ty)))

                step = gimbal["rate"] * period
                gimbal["cur_az"] = _slew(gimbal["cur_az"], gimbal["set_az"], step)
                gimbal["cur_el"] = _slew(gimbal["cur_el"], gimbal["set_el"], step)
                x, y = gimbal_position_to_target(gimbal["cur_az"], gimbal["cur_el"])
                locked = (abs(gimbal["cur_az"] - gimbal["set_az"]) < GIMBAL_LOCK_DEG
                          and abs(gimbal["cur_el"] - gimbal["set_el"]) < GIMBAL_LOCK_DEG)
                message = {
                    "x": round(x, 5), "y": round(y, 5),
                    "az": round(gimbal["cur_az"], 2), "el": round(gimbal["cur_el"], 2),
                    "locked": locked,
                    "track": track_state,
                    # Rediffusés INCONDITIONNELLEMENT : c'est ce qui permet au
                    # publisher de se resynchroniser au niveau (et à un onglet
                    # qui arrive en cours de route de savoir où on en est).
                    # Ne pas « optimiser » en n'émettant que sur changement.
                    "track_command": {**track_command,
                                      "age_s": round(now - _track_cmd_ts, 2)},
                    "track_engine": "server" if tracker_sources else "client",
                    # Rediffusée INCONDITIONNELLEMENT, comme track_command :
                    # c'est ce qui permet au publisher de se resynchroniser au
                    # niveau après une reconnexion ou son propre redémarrage.
                    "camera_command": dict(camera_command),
                    "recording_command": dict(recording_command),
                    # Y a-t-il un process qui TIENT la caméra ? Le panneau grise
                    # ses contrôles quand c'est faux, sans effacer la commande.
                    "camera_link": bool(camera_sources),
                    # Battement serveur -> client : l'onglet tient le laser pour
                    # injoignable s'il cesse de le recevoir (voir useLaser.ts).
                    "laser": laser.snapshot(),
                    # Interrupteur moteurs (panneau DEBUG), partagé par tous les onglets.
                    "motors_enabled": motors_enabled,
                }
                if camera_rev != sent_camera_rev:
                    sent_camera_rev = camera_rev
                    message["camera"] = camera_report
                # Sérialisé UNE fois par tic, pas une fois par client (~5 sockets :
                # onglets et publishers), et envoyé à tous EN PARALLÈLE avec une
                # borne : un onglet qui ne lit plus bloquait sinon la diffusion
                # — donc le battement serveur des autres onglets et la resynchro
                # des publishers. Même principe que le relais de profondeur.
                data = json.dumps(message, separators=(",", ":"))
                clients = list(gimbal_clients)
                results = await asyncio.gather(
                    *(asyncio.wait_for(ws.send_str(data), GIMBAL_SEND_TIMEOUT_S) for ws in clients),
                    return_exceptions=True)
                dead = {ws for ws, result in zip(clients, results) if isinstance(result, BaseException)}
                if dead:
                    gimbal_clients.difference_update(dead)
                    for ws in dead:
                        # FERMÉ, pas seulement oublié : un onglet lent resterait
                        # connecté mais muet. Fermé, il se reconnecte seul
                        # (useGimbalLink), et ws_gimbal fait son ménage
                        # habituel — dont `laser.owner_gone`.
                        asyncio.ensure_future(ws.close())
            except Exception:
                logger.exception("Échec dans gimbal_broadcast_loop — nouvelle tentative au prochain tick")
        await asyncio.sleep(period)


async def _laser_reply(ws, reason):
    # Refus renvoyé au SEUL onglet concerné (pas de broadcast) : l'état
    # effectif, lui, repart à tous dans gimbal_broadcast_loop.
    if reason is None:
        return
    logger.info("Commande laser refusée : %s", reason)
    with contextlib.suppress(Exception):
        await ws.send_json({"laser_refused": reason})


TURRET_TRAVEL = pixel_to_turret_angles.PROFILE["turret"]["provisionalTravelDegrees"]


def _color_camera_point_mm(u, v, depth_mm, distortion):
    # Pixel COULEUR brut + profondeur axiale dans ce repère -> point 3D de la
    # caméra couleur, en mm. Par la fonction de visée normale (celle du clic,
    # voir `turret_target`) : même dé-distorsion, même profil. `None` si la
    # profondeur sort de la plage valide du profil.
    camera_point = pixel_to_turret_angles.color_pixel_and_depth_to_turret_angles(
        u, v, depth_mm, distortion=distortion)[4]
    return None if camera_point is None else tuple(c * 1000.0 for c in camera_point)


def _solve_turret_point(x_mm, y_mm, z_mm):
    # Calcul PUR (aucun envoi moteur) d'un point 3D de la caméra couleur, en mm :
    # même fin de chaîne que color_pixel_and_depth_to_turret_angles. Renvoie
    # (azimut, élévation, atteignable, raison) avec une raison CHIFFRÉE —
    # « tilt-travel » seul ne dit pas de combien il dépasse ni dans quel sens.
    turret_point = pixel_to_turret_angles.camera_point_to_turret_point(
        (x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0), pixel_to_turret_angles.PROFILE)
    azimuth_deg, elevation_deg, reachable, reason = pixel_to_turret_angles._turret_angles_with_reachability(
        turret_point, pixel_to_turret_angles.PROFILE)
    if reason == "pan-travel":
        lo, hi = TURRET_TRAVEL["pan"]
        reason = f"azimut {azimuth_deg:+.1f}° hors {lo:g}..{hi:g}°"
    elif reason == "tilt-travel":
        lo, hi = TURRET_TRAVEL["tiltOffset"]
        reason = f"élévation {elevation_deg:+.1f}° hors {lo:g}..{hi:g}°"
    elif reason == "not-solvable":
        reason = "point hors de portée géométrique de la tourelle"
    return azimuth_deg, elevation_deg, reachable, reason


def _aim_trace_point(x_mm, y_mm, z_mm):
    # Un point du tracé exécuté par le contrôleur laser. Bloquant (série
    # moteur) -- appelé dans un exécuteur.
    azimuth_deg, elevation_deg, reachable, reason = _solve_turret_point(x_mm, y_mm, z_mm)
    if reachable and motors_enabled:
        send_turret_angles(azimuth_deg, elevation_deg)
        _last_aim_point_mm.update(p=(x_mm, y_mm, z_mm))
    return reachable, reason


def _angle_line(azimuth_deg, elevation_deg):
    # Ligne droite EN ANGLES depuis la consigne actuelle (cible maintenue, ou
    # point courant d'un trajet en cours) -- repli sans point 3D de départ --
    # ou None si rien n'est commandé (premier mouvement).
    hold = current_command()
    if hold is None:
        return None
    az0, el0 = counts_to_azimuth_elevation(*hold)
    n = min(LINE_MAX_POINTS, max(1, math.ceil(
        max(abs(azimuth_deg - az0), abs(elevation_deg - el0)) / LINE_STEP_DEG)))
    return [(az0 + (azimuth_deg - az0) * i / n, el0 + (elevation_deg - el0) * i / n) for i in range(n + 1)]


def _line_move(end_mm, azimuth_deg, elevation_deg):
    # Va à (azimut, élévation) en LIGNE DROITE sur la cible : points pris sur
    # le segment 3D [dernier point visé, end_mm] (repère caméra couleur, mm),
    # chacun résolu par la même chaîne que le clic. Sans point 3D de départ, ou
    # si un point du segment sort du débattement : ligne droite en angles.
    # Bloquant -- appelé dans un exécuteur. Rend la durée prévue (s).
    # Trajet précédent pas fini : on ne connaît pas le point 3D où il en est
    # -> ligne en angles depuis sa consigne actuelle, pas depuis son arrivée.
    start = None if path_active() else _last_aim_point_mm.get("p")
    angles = None
    if not motors_enabled:              # coupés pendant que ce clic attendait l'exécuteur
        return 0.0
    if start is not None and end_mm is not None:
        n = min(LINE_MAX_POINTS, max(1, math.ceil(math.dist(start, end_mm) / LINE_STEP_MM)))
        angles = []
        for i in range(n + 1):
            p = [a + (b - a) * i / n for a, b in zip(start, end_mm)]
            az, el, reachable, reason = _solve_turret_point(*p)
            if not reachable:
                logger.info("Ligne 3D : point %d/%d hors débattement (%s) -- ligne en angles", i, n, reason)
                angles = None
                break
            angles.append((az, el))
    if angles is None:
        angles = _angle_line(azimuth_deg, elevation_deg)
    if end_mm is not None:
        _last_aim_point_mm.update(p=tuple(end_mm))
    else:
        _last_aim_point_mm.clear()
    if angles is None:
        send_turret_angles(azimuth_deg, elevation_deg)
        return 0.0
    angles[-1] = (azimuth_deg, elevation_deg)      # arrivée exacte, celle du clic
    return send_turret_path(angles)


def _trace_endpoint(p, depth_mm, distortion):
    # Extrémité d'un tracé : pixel couleur {u, v} + profondeur réglée -> point
    # 3D (mm), ou `None` hors plage. Le tracé est interpolé EN 3D entre les deux
    # (voir laser_control.lerp_trace) : une arête droite réelle est suivie
    # exactement, là où interpoler les pixels la courberait (distorsion de
    # l'objectif) et ferait bomber la profondeur (perspective). Profil en
    # AXIAL_Z : le Z du point EST la profondeur réglée, et c'est lui que le
    # contrôleur suit comme profondeur de tir.
    return _color_camera_point_mm(float(p["u"]), float(p["v"]), float(depth_mm), distortion)


def _trace_check(data):
    # Verdict de débattement pour l'édition d'un tracé (voir TraceDepthWheel.tsx) :
    # chaque extrémité posée, puis tout le chemin si A et B existent.
    distortion = bool(data.get("distortion", True))

    def point(p, depth):
        end = _trace_endpoint(p, depth, distortion)
        if end is None:
            return end, {"azimuthDeg": None, "elevationDeg": None, "reachable": False,
                         "reason": "profondeur hors de la plage valide"}
        az, el, ok, why = _solve_turret_point(*end)
        return end, {"azimuthDeg": az, "elevationDeg": el, "reachable": ok, "reason": why}

    a, b = data["a"], data.get("b")
    end_a, check_a = point(a, data["depthA"])
    end_b, check_b = point(b, data["depthB"]) if b else (None, None)
    result = {
        "a": check_a,
        "b": check_b,
        "path": None,
        "limits": {"pan": list(TURRET_TRAVEL["pan"]), "tilt": list(TURRET_TRAVEL["tiltOffset"])},
    }
    if end_a is not None and end_b is not None:
        ok, t, why = check_trace_path(_solve_turret_point, end_a[:2], end_b[:2], end_a[2], end_b[2])
        result["path"] = {"reachable": ok, "t": t, "reason": why}
    return result


def _make_laser_driver():
    if LASER_BACKEND == "sf6100":
        import serial
        return Sf6100Driver(serial.Serial(LASER_PORT, 115200, timeout=0.5))
    return Sf6100Driver(FakeSf6100Port(), settle_s=0)


# --- Contrôle d'étalonnage tourelle (panneau DEBUG) ----------------------------
#
# Bouton « contrôler l'étalonnage » : lance motor_drives/auto_calibration.py
# --progress-json en SOUS-PROCESSUS (il pilote la tourelle par ce même
# serveur, commande `turret_angles`, comme en ligne de commande), relaie ses
# événements à TOUS les onglets (`turret_autocal`, état partagé : un seul
# contrôle à la fois), puis propose des décalages d'angle pan/tilt que
# l'opérateur applique d'un clic (turret_send.set_angle_offsets, à chaud).
# Les échantillons vont dans logs/autocal/, PAS dans
# calibration_samples_auto.json : un contrôle ne pollue pas le jeu de référence.

AUTOCAL_DIR = os.path.join(ROOT, "logs", "autocal")
AUTOCAL_GRIDS = {(3, 3), (4, 4), (5, 5), (7, 7)}
AUTOCAL_SEARCH_WINDOW_PX = 80   # voir auto_calibration.SEARCH_HALF_WINDOW (tache rouge parasite)
_autocal = {"status": "idle"}
_autocal_proc = None
# Graphes du dernier contrôle (bouton « générer les graphes ») : état À PART
# de `_autocal`, qu'un nouveau contrôle remet à zéro -- les graphes d'un
# contrôle précédent restent consultables pendant le suivant.
_autocal_plots = {"status": "idle"}
_AUTOCAL_RUN_RE = re.compile(r"^\d{8}_\d{6}_\d+x\d+$")


def _autocal_running():
    return _autocal.get("status") == "running"


def _autocal_last_run():
    # Le contrôle de cette session, sinon le plus récent sur disque (après un
    # redémarrage du serveur).
    if _autocal.get("run"):
        return _autocal["run"]
    try:
        runs = sorted(f[:-5] for f in os.listdir(AUTOCAL_DIR)
                      if f.endswith(".json") and _AUTOCAL_RUN_RE.match(f[:-5]))
    except OSError:
        return None
    return runs[-1] if runs else None


def _autocal_snapshot():
    return dict(_autocal, offsets=angle_offsets(), motorsEnabled=motors_enabled,
                lastRun=_autocal_last_run(), plots=_autocal_plots)


def _autocal_plot_dir(run):
    # À côté des archives faites à la main (logs/calibration_apres_poly4/) :
    # même contenu, même nommage.
    return os.path.join(ROOT, "logs", f"calibration_{run}")


async def _autocal_make_plots(run):
    # Mêmes graphes que `auto_calibration.py --plot`, avec le modèle ACTUEL
    # (décalages compris) : après « appliquer », ils montrent l'écart corrigé.
    from motor_drives.auto_calibration import PROGRESS_PREFIX
    _autocal_plots.clear()
    _autocal_plots.update(status="running", run=run)
    await _autocal_broadcast()
    try:
        proc = await asyncio.create_subprocess_exec(
            sys.executable, os.path.join(ROOT, "motor_drives", "auto_calibration.py"),
            "--out", os.path.join(AUTOCAL_DIR, run + ".json"),
            "--plot-dir", _autocal_plot_dir(run),
            cwd=ROOT, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        out, _ = await asyncio.wait_for(proc.communicate(), timeout=120)
        events = [json.loads(line[len(PROGRESS_PREFIX):]) for line in out.decode(errors="replace").splitlines()
                  if line.startswith(PROGRESS_PREFIX)]
        done = next((e for e in events if e.get("event") == "plots"), None)
        if done:
            done.pop("event")
            _autocal_plots.update(status="done", generatedAt=time.time(), **done)
        else:
            error = next((e["error"] for e in events if e.get("event") == "error"), f"code {proc.returncode}")
            _autocal_plots.update(status="error", error=error)
    except Exception as e:
        logger.warning("Graphes d'étalonnage : échec — %s", e)
        _autocal_plots.update(status="error", error=str(e) or type(e).__name__)
    await _autocal_broadcast()


async def api_autocal_plot(request):
    # Image d'un graphe : noms vérifiés, jamais un chemin libre.
    from motor_drives.auto_calibration import PLOT_FILES
    run, name = request.match_info["run"], request.match_info["name"]
    if not _AUTOCAL_RUN_RE.match(run) or name not in PLOT_FILES.values():
        raise web.HTTPNotFound()
    path = os.path.join(_autocal_plot_dir(run), name)
    if not os.path.isfile(path):
        raise web.HTTPNotFound()
    return web.FileResponse(path, headers={"Cache-Control": "no-store"})


async def _motors_enable(ws, on):
    # Interrupteur moteurs du panneau DEBUG. ON : référence du tilt vérifiée
    # d'abord (comme au démarrage avec --motor), refusé si elle est invalide.
    # OFF : la tourelle se FIGE (trajet arrêté, position maintenue, moteurs
    # alimentés -- le tilt porte la gravité) ; tracé laser et contrôle
    # d'étalonnage en cours sont arrêtés, plus aucun clic ne la fait bouger.
    global motors_enabled
    error = None
    if on and not motors_enabled:
        try:
            await asyncio.get_event_loop().run_in_executor(None, ensure_tilt_reference)
        except Exception as e:
            error = f"référence tilt invalide : {e}"
            logger.error("Moteurs : activation refusée -- %s", error)
        else:
            motors_enabled = True
            logger.info("Moteurs : ACTIVÉS depuis l'interface -- la tourelle bouge")
    elif not on and motors_enabled:
        motors_enabled = False
        await laser.abort_trace()
        if _autocal_running() and _autocal_proc is not None:
            _autocal["status"] = "cancelled"
            _autocal_proc.terminate()
        _last_aim_point_mm.clear()
        target = await asyncio.get_event_loop().run_in_executor(None, freeze_hold)
        logger.info("Moteurs : coupés depuis l'interface -- tourelle figée sur %s", target)
    with contextlib.suppress(Exception):
        await ws.send_json({"motors": {"ok": error is None, "enabled": motors_enabled, "error": error}})
    await _autocal_broadcast()


async def _autocal_broadcast():
    payload = {"turret_autocal": _autocal_snapshot()}
    for client in list(gimbal_clients):
        try:
            await client.send_json(payload)
        except Exception:
            pass


async def _autocal_run(cols, rows):
    global _autocal_proc
    os.makedirs(AUTOCAL_DIR, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(AUTOCAL_DIR, f"{stamp}_{cols}x{rows}.json")
    _autocal["run"] = os.path.basename(out_path)[:-5]
    env = dict(os.environ, RAYOPS_SERVER=f"ws://localhost:{PORT}", PYTHONUNBUFFERED="1")
    try:
        _autocal_proc = await asyncio.create_subprocess_exec(
            sys.executable, os.path.join(ROOT, "motor_drives", "auto_calibration.py"),
            "--cols", str(cols), "--rows", str(rows), "--out", out_path, "--progress-json",
            "--search-window", str(AUTOCAL_SEARCH_WINDOW_PX),
            cwd=ROOT, env=env, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        from motor_drives.auto_calibration import PROGRESS_PREFIX
        with open(out_path[:-5] + ".log", "w") as log:
            async for raw in _autocal_proc.stdout:
                line = raw.decode(errors="replace").rstrip()
                log.write(line + "\n")
                if not line.startswith(PROGRESS_PREFIX):
                    continue
                try:
                    event = json.loads(line[len(PROGRESS_PREFIX):])
                except ValueError:
                    continue
                kind = event.pop("event", None)
                if kind == "start":
                    _autocal["total"] = event["total"]
                elif kind == "point":
                    _autocal["done"] = event["n"]
                    _autocal["points"].append(event)
                elif kind == "result":
                    _autocal["result"] = event
                elif kind == "error":
                    _autocal["error"] = event["error"]
                await _autocal_broadcast()
        code = await _autocal_proc.wait()
        if _autocal["status"] == "running":
            _autocal["status"] = "done" if code == 0 and "result" in _autocal else "error"
            if _autocal["status"] == "error" and not _autocal.get("error"):
                _autocal["error"] = f"code {code}"
        logger.info("Contrôle d'étalonnage : %s (%s)", _autocal["status"], out_path)
    except Exception as e:
        logger.warning("Contrôle d'étalonnage : échec — %s", e)
        _autocal.update(status="error", error=str(e))
    finally:
        _autocal_proc = None
        await _autocal_broadcast()


async def _autocal_command(ws, cmd, data):
    if cmd == "turret_autocal_start":
        grid = (data.get("cols"), data.get("rows"))
        if _autocal_running():
            error = "busy"
        elif not motors_enabled:
            error = "motors_disabled"
        elif grid not in AUTOCAL_GRIDS:
            error = "invalid_grid"
        else:
            error = None
            _autocal.clear()
            _autocal.update(status="running", grid=list(grid), startedAt=time.time(), done=0, total=None,
                            points=[], result=None, error=None, applied=False)
            _last_aim_point_mm.clear()
            asyncio.ensure_future(_autocal_run(*grid))
            logger.info("Contrôle d'étalonnage : grille %dx%d lancée", *grid)
        if error:
            await ws.send_json({"turret_autocal": dict(_autocal_snapshot(), refused=error)})
            return
    elif cmd == "turret_autocal_cancel":
        if _autocal_running() and _autocal_proc is not None:
            _autocal["status"] = "cancelled"
            _autocal_proc.terminate()
            logger.info("Contrôle d'étalonnage : annulé")
    elif cmd == "turret_autocal_apply":
        # Les valeurs viennent du RÉSULTAT gardé ici, jamais du client.
        result = _autocal.get("result") or {}
        if _autocal.get("status") == "done" and result.get("ok") and not _autocal.get("applied"):
            proposed = result["proposed"]
            await asyncio.get_event_loop().run_in_executor(
                None, lambda: set_angle_offsets(proposed["pan_deg"], proposed["tilt_deg"],
                                                note=f"contrôle {_autocal['grid'][0]}x{_autocal['grid'][1]}, "
                                                     f"{result['n']} points"))
            _autocal["applied"] = True
            _last_aim_point_mm.clear()
    elif cmd == "turret_autocal_plots":
        run = _autocal_last_run()
        if run and _autocal_plots.get("status") != "running":
            asyncio.ensure_future(_autocal_make_plots(run))
        return
    elif cmd == "turret_autocal_status":
        await ws.send_json({"turret_autocal": _autocal_snapshot()})
        return
    await _autocal_broadcast()


async def ws_gimbal(request):
    # Canal bidirectionnel partagé par tous les onglets : un client envoie la
    # consigne {cmd:"set",x,y}, la vitesse {cmd:"rate",value} et le résultat de
    # son suivi local {cmd:"track",...} ; le serveur met à jour l'état PARTAGÉ
    # (pas par connexion) et gimbal_broadcast_loop le repousse à tous à
    # GIMBAL_HZ. `status:"idle"` (champs nuls) sert de "stop" — pas de commande
    # séparée.
    global track_owner, track_command_owner, track_source
    global _track_cmd_ts, _track_state_ts, _set_ignored_logged
    global camera_report, camera_rev, _fusion_color_geom
    ws = web.WebSocketResponse()
    await ws.prepare(request)
    gimbal_clients.add(ws)
    logger.info("Client gimbal connecté (%d actif(s))", len(gimbal_clients))
    if camera_report is not None:
        # Instantané : la diffusion périodique n'émet le rapport que sur
        # changement de révision, donc un onglet ouvert en cours de session
        # attendrait sinon le prochain rapport (jusqu'à ~0,5 s) — ou, caméra
        # débranchée, indéfiniment.
        try:
            await ws.send_json({"camera": camera_report, "camera_link": bool(camera_sources)})
        except Exception:
            logger.warning("Échec de l'envoi de l'instantané caméra au nouveau client")

    try:
        async for msg in ws:
            if msg.type != web.WSMsgType.TEXT:
                continue
            try:
                data = msg.json()
            except ValueError:
                continue
            cmd = data.get("cmd")
            if cmd == "set":
                # Pendant un suivi, c'est LE SUIVI qui possède la consigne (voir
                # la fermeture de boucle dans gimbal_broadcast_loop). Sans ce
                # garde, le suivi serveur et un onglet qui continue d'émettre se
                # battraient à 50 Hz — et la valeur de l'onglet n'est qu'un écho
                # de ~40 ms de retard du suivi lui-même : boucle de réaction
                # fermée à travers le réseau. Reprendre la main = stop_track.
                if track_command["active"]:
                    if not _set_ignored_logged:
                        _set_ignored_logged = True
                        logger.info("Consigne manuelle ignorée pendant le suivi serveur")
                    continue
                gimbal["set_az"], gimbal["set_el"] = target_to_gimbal_setpoint(
                    float(data.get("x", 0.5)), float(data.get("y", 0.5)))
            elif cmd == "rate":
                # JAMAIS bloqué pendant le suivi : le curseur de réactivité doit
                # continuer de fonctionner.
                gimbal["rate"] = _reactivity_to_rate(data.get("value", 60))
            elif cmd == "turret_target":
                # Redésigner pendant un tir changerait la profondeur de tir
                # (parallaxe, future focale) en pleine émission : refusé.
                if laser.busy:
                    await _laser_reply(ws, "désignation verrouillée pendant le tir")
                    continue
                # « Un clic = un angle ». DEUX chemins, choisis sur la forme du
                # message (aucun calcul géométrique côté navigateur dans les
                # deux cas -- il n'envoie que des pixels et une profondeur) :
                #
                #   colorU/colorV présents -> chemin NORMAL. Le pixel COULEUR
                #     cliqué + la profondeur de la cellule fusionnée exprimée
                #     dans le repère couleur. Direction échantillonnée à
                #     0,069°/px au lieu de 0,112°/px, et distorsion corrigée.
                #   sinon -> chemin ToF, conservé pour le DEBUG (fusion non
                #     résolue). Intrinsèques LIVE de depth_hello plutôt que
                #     celles, possiblement différentes, de PROFILE.
                color_u, color_v = data.get("colorU"), data.get("colorV")
                color_depth_mm = data.get("colorDepthMm")
                frame = "color" if all(
                    isinstance(n, (int, float)) for n in (color_u, color_v, color_depth_mm)) else "tof"
                if frame == "color":
                    # `depthMm` reste la profondeur ToF dans tous les cas ; la
                    # profondeur du repère COULEUR voyage sous son propre nom,
                    # pour qu'aucun des deux chemins ne puisse lire l'autre.
                    u, v, depth_mm = color_u, color_v, color_depth_mm
                    # PROFILE porte les intrinsèques couleur, lues du MÊME
                    # artefact d'étalonnage que le frontend (voir
                    # pixel_to_turret_angles._load_fusion_calibration).
                    intrinsics = {
                        "fx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["fx"],
                        "cx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cx"],
                        "cy": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cy"],
                    }
                    azimuth_deg, elevation_deg, reachable, reason, camera_point, turret_point = (
                        pixel_to_turret_angles.color_pixel_and_depth_to_turret_angles(
                            u, v, depth_mm, distortion=bool(data.get("distortion", True))))
                else:
                    u, v, depth_mm = data.get("u"), data.get("v"), data.get("depthMm")
                    if not all(isinstance(n, (int, float)) for n in (u, v, depth_mm)):
                        logger.warning("turret_target ignoré : champs invalides (%r)", data)
                        continue
                    if depth_hello is None:
                        logger.warning("turret_target ignoré : aucune source profondeur (intrinsèques inconnues)")
                        continue
                    fx, cx, cy = depth_hello.get("fx"), depth_hello.get("cx"), depth_hello.get("cy")
                    if not all(isinstance(n, (int, float)) for n in (fx, cx, cy)):
                        logger.warning("turret_target ignoré : intrinsèques profondeur incomplètes (%r)", depth_hello)
                        continue
                    intrinsics = {"fx": fx, "cx": cx, "cy": cy}
                    azimuth_deg, elevation_deg, reachable, reason, camera_point, turret_point = (
                        pixel_to_turret_angles.blaze_pixel_and_depth_to_turret_angles(
                            u, v, depth_mm, fx, cx, cy))
                # Angles INDÉTERMINÉS (`not-solvable`, `depth-out-of-range`) :
                # azimuth/elevation valent None, et les convertir en counts
                # lèverait un TypeError qui tuerait la connexion websocket.
                # L'écho part quand même -- l'opérateur doit voir POURQUOI son
                # clic n'a rien donné.
                if azimuth_deg is None or elevation_deg is None:
                    logger.info("Cible turret : indéterminée (%s) repère=%s u=%s v=%s profondeur=%smm",
                                reason, frame, u, v, depth_mm)
                    pan_count = tilt_count = None
                else:
                    # Conversion pure degrés -> Work Zone Count (aucune E/S série,
                    # aucun matériel requis — voir azimuth_elevation_to_counts) :
                    # utile pour la calibration de l'offset zéro (voir
                    # motor_drives/read_encoders.py) même sans turret branché.
                    pan_count, tilt_count = azimuth_elevation_to_counts(azimuth_deg, elevation_deg)
                    if frame == "color":
                        _last_turret_target.clear()
                        _last_turret_target.update(
                            u=u, v=v, depthMm=depth_mm,
                            # Champs ToF de la même cible, pour qu'un échantillon
                            # enregistré depuis le point laser (laser_record) ait
                            # le même format qu'un clic.
                            tofU=data.get("u"), tofV=data.get("v"), tofDepthMm=data.get("depthMm"),
                            tofFx=(depth_hello or {}).get("fx"), tofCx=(depth_hello or {}).get("cx"),
                            tofCy=(depth_hello or {}).get("cy"),
                            distortion=bool(data.get("distortion", True)))
                    logger.info(
                        "Cible turret [%s] : azimuth=%s elevation=%s (u=%s v=%s profondeur=%smm "
                        "camera_point=%s turret_point=%s atteignable=%s raison=%s) "
                        "counts pan=%d tilt=%d",
                        frame, azimuth_deg, elevation_deg, u, v, depth_mm, camera_point, turret_point,
                        reachable, reason, pan_count, tilt_count)
                # Renvoyé au SEUL onglet qui a cliqué (pas de broadcast — voir
                # gimbal_clients/gimbal_broadcast_loop pour l'état partagé) :
                # simple écho debug avec toutes les étapes intermédiaires,
                # affiché en console navigateur (voir useGimbalLink.ts) et dans
                # la barre d'état (TopBar) pour AZIMUT/ÉLÉVATION/DISTANCE.
                try:
                    await ws.send_json({
                        "turret_target": {
                            "frame": frame,
                            "input": dict({"u": u, "v": v, "depthMm": depth_mm}, **intrinsics),
                            "cameraPointM": camera_point,
                            "turretPointM": turret_point,
                            "azimuthDeg": azimuth_deg, "elevationDeg": elevation_deg,
                            "panCount": pan_count, "tiltCount": tilt_count,
                            "reachable": reachable, "reason": reason,
                        },
                    })
                except Exception:
                    logger.warning("Échec de l'envoi du résultat turret_target au client")
                # L'envoi série est bloquant (pyserial) : jamais directement
                # dans cette coroutine, d'où l'exécuteur. Voir motors_enabled
                # plus haut : désactivé par défaut, calcul/log toujours actifs.
                if reachable and motors_enabled and _autocal_running():
                    # Un clic pendant le contrôle tirerait la tourelle hors de la
                    # position que la grille est en train de mesurer.
                    logger.info("Turret: clic ignoré -- contrôle d'étalonnage en cours")
                elif reachable and motors_enabled:
                    if TURRET_LINE_MOVES:
                        end_mm = None if camera_point is None else tuple(c * 1000.0 for c in camera_point)
                        asyncio.get_event_loop().run_in_executor(
                            None, _line_move, end_mm, azimuth_deg, elevation_deg)
                    else:
                        _last_aim_point_mm.clear()
                        asyncio.get_event_loop().run_in_executor(
                            None, send_turret_angles, azimuth_deg, elevation_deg)
                elif reachable:
                    logger.info("Turret: envoi moteur désactivé (moteurs coupés) — calcul seulement")
                # La profondeur désignée devient la profondeur de tir.
                await _laser_reply(ws, laser.set_fire_depth(depth_mm))
            elif cmd == "laser_arm":
                await _laser_reply(ws, await laser.arm(bool(data.get("on"))))
            elif cmd == "laser_fire":
                await _laser_reply(ws, await laser.fire(bool(data.get("on")), ws))
            elif cmd == "laser_keepalive":
                laser.keepalive(ws)
            elif cmd == "laser_params":
                try:
                    args = (float(data["currentA"]), float(data["freqHz"]), float(data["durationMs"]))
                except (KeyError, TypeError, ValueError):
                    await _laser_reply(ws, "réglages laser invalides")
                    continue
                await _laser_reply(ws, await laser.set_params(*args))
            elif cmd == "trace_run":
                # Extrémités en pixels COULEUR (même visée que le clic, voir
                # `turret_target`), converties en points 3D de la caméra couleur :
                # le contrôleur interpole entre les deux, profondeur comprise.
                try:
                    distortion = bool(data.get("distortion", True))
                    end_a = _trace_endpoint(data["a"], data["depthA"], distortion)
                    end_b = _trace_endpoint(data["b"], data["depthB"], distortion)
                    duration_s = float(data["durationS"])
                except (KeyError, TypeError, ValueError):
                    await _laser_reply(ws, "tracé invalide")
                    continue
                if end_a is None or end_b is None:
                    await _laser_reply(ws, "tracé : profondeur hors de la plage valide")
                    continue
                await _laser_reply(ws, await laser.run_trace(
                    ws, end_a[:2], end_b[:2], end_a[2], end_b[2], duration_s))
            elif cmd == "trace_check":
                # Calcul pur, AUTORISÉ pendant un tir : il ne vise rien.
                try:
                    result = _trace_check(data)
                except (KeyError, TypeError, ValueError):
                    logger.warning("trace_check ignoré : champs invalides (%r)", data)
                    continue
                with contextlib.suppress(Exception):
                    await ws.send_json({"trace_check": result})
            elif cmd == "trace_abort":
                await laser.abort_trace()
            elif cmd == "laser_clear_fault":
                await _laser_reply(ws, await laser.clear_fault())
            elif cmd == "record_calibration_sample":
                # Capture un point pour motor_drives/calibrate_camera_turret.py :
                # (pixel + profondeur, DÉJÀ mesurés côté frontend au clic) +
                # (position RÉELLE du turret, lue ICI sur le matériel au même
                # instant) — voir TargetingHud.tsx pour le bouton "Enregistrer".
                # Volontairement séparé de "turret_target" ci-dessus : celui-ci
                # calcule un angle PRÉDIT à partir du pixel (le but qu'on
                # cherche à valider/calibrer) ; celui-là enregistre l'angle
                # RÉEL du turret pour comparaison ultérieure — les mélanger
                # rendrait le fichier de calibration inutilisable.
                u, v, depth_mm = data.get("u"), data.get("v"), data.get("depthMm")
                if not all(isinstance(n, (int, float)) for n in (u, v, depth_mm)):
                    logger.warning("record_calibration_sample ignoré : champs invalides (%r)", data)
                    continue
                if depth_hello is None:
                    logger.warning(
                        "record_calibration_sample ignoré : aucune source profondeur (intrinsèques inconnues)")
                    continue
                fx, cx, cy = depth_hello.get("fx"), depth_hello.get("cx"), depth_hello.get("cy")
                if not all(isinstance(n, (int, float)) for n in (fx, cx, cy)):
                    logger.warning(
                        "record_calibration_sample ignoré : intrinsèques profondeur incomplètes (%r)", depth_hello)
                    continue
                # Le pixel COULEUR, quand la fusion l'a fourni. Il part dans un
                # AUTRE fichier que les échantillons ToF : les deux repères ne
                # se mélangent pas, et un ajustement lancé sur un mélange
                # convergerait vers une géométrie qui n'existe pas.
                color_u, color_v = data.get("colorU"), data.get("colorV")
                color_depth_mm = data.get("colorDepthMm")
                is_color = all(isinstance(n, (int, float)) for n in (color_u, color_v, color_depth_mm))
                try:
                    pan_count, tilt_count = await asyncio.get_event_loop().run_in_executor(
                        None, read_current_counts)
                except Exception as e:
                    logger.exception("record_calibration_sample : échec de lecture des encodeurs")
                    try:
                        await ws.send_json({"calibration_record": {"ok": False, "error": str(e)}})
                    except Exception:
                        pass
                    continue
                sample = {
                    "u": u, "v": v, "depth_mm": depth_mm, "fx": fx, "cx": cx, "cy": cy,
                    "pan_count": pan_count, "tilt_count": tilt_count,
                }
                if is_color:
                    sample.update({
                        "frame": "color",
                        "color_u": color_u, "color_v": color_v,
                        "color_depth_mm": color_depth_mm,
                        "color_fx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["fx"],
                        "color_fy": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["fy"],
                        "color_cx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cx"],
                        "color_cy": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cy"],
                        "distortion": bool(data.get("distortion", True)),
                        "calibration_source": pixel_to_turret_angles.CALIBRATION_SOURCE,
                    })
                path = CALIBRATION_SAMPLES_COLOR_PATH if is_color else CALIBRATION_SAMPLES_PATH
                total = await asyncio.get_event_loop().run_in_executor(
                    None, _append_calibration_sample, sample, path)
                logger.info("Échantillon de calibration enregistré (#%d) : %s", total, sample)
                try:
                    await ws.send_json({"calibration_record": {"ok": True, "sample": sample, "count": total}})
                except Exception:
                    logger.warning("Échec de l'envoi de la confirmation calibration_record")
            elif cmd == "drive_param_read":
                # LECTURE SEULE de paramètres bruts d'un variateur (sauvegarde
                # complète, motor_drives/drive_backup.py). Par lot de
                # sous-index pour limiter les allers-retours ; aucune écriture
                # possible par cette commande.
                try:
                    node = int(data["node"])
                    index = int(data["index"])
                    subs = [int(x) for x in data["subs"]]
                    values = await asyncio.get_event_loop().run_in_executor(
                        None, read_drive_params, node, index, subs)
                    reply = {"ok": True, "node": node, "index": index,
                             "values": {str(k): v for k, v in values.items()}}
                except Exception as e:
                    reply = {"ok": False, "error": str(e)}
                try:
                    await ws.send_json({"drive_param": reply})
                except Exception:
                    logger.warning("Échec de l'envoi de drive_param")
            elif cmd in ("drive_tuning_read", "drive_tuning_write"):
                # Paramètres de RÉGLAGE nommés (liste blanche + bornes,
                # turret_send.DRIVE_PARAMS) -- motor_drives/motion_test.py.
                try:
                    axis, name = data["axis"], data["name"]
                    if axis not in ("pan", "tilt") or name not in DRIVE_PARAMS:
                        raise ValueError("axe ou paramètre non autorisé")
                    loop_ = asyncio.get_event_loop()
                    if cmd == "drive_tuning_write":
                        logger.warning("Réglage variateur demandé : %s %s = %s", axis, name, data.get("value"))
                        value = await loop_.run_in_executor(None, write_drive_param, axis, name, data["value"])
                    else:
                        value = await loop_.run_in_executor(None, read_drive_param, axis, name)
                    reply = {"ok": True, "axis": axis, "name": name, "value": value}
                except Exception as e:
                    reply = {"ok": False, "error": str(e)}
                try:
                    await ws.send_json({"drive_tuning": reply})
                except Exception:
                    logger.warning("Échec de l'envoi de drive_tuning")
            elif cmd == "turret_angles":
                # Pointage DIRECT en angles tourelle (azimut/élévation, degrés)
                # -- sans clic ni pixel. Sert à l'étalonnage automatique
                # (motor_drives/auto_calibration.py), qui balaie une grille de
                # positions. Mêmes limites logicielles que turret_target.
                az, el = data.get("azimuthDeg"), data.get("elevationDeg")
                yaw_min, yaw_max = pixel_to_turret_angles.PROFILE["turret"]["provisionalTravelDegrees"]["pan"]
                pitch_min, pitch_max = pixel_to_turret_angles.PROFILE["turret"]["provisionalTravelDegrees"]["tiltOffset"]
                if not all(isinstance(n, (int, float)) for n in (az, el)):
                    reply = {"ok": False, "error": "invalid"}
                elif not (yaw_min <= az <= yaw_max and pitch_min <= el <= pitch_max):
                    reply = {"ok": False, "error": "out_of_travel"}
                elif not motors_enabled:
                    reply = {"ok": False, "error": "motors_disabled"}
                else:
                    # "line": True -> ligne droite EN ANGLES depuis la cible
                    # maintenue (motion_test.py --line-test --mode line) ;
                    # sinon saut direct, comme l'étalonnage l'attend.
                    _last_aim_point_mm.clear()
                    line = _angle_line(az, el) if data.get("line") else None
                    if line is not None:
                        await asyncio.get_event_loop().run_in_executor(None, send_turret_path, line)
                    else:
                        await asyncio.get_event_loop().run_in_executor(
                            None, send_turret_angles, az, el, data.get("landing", True) is not False)
                    pan_count, tilt_count = azimuth_elevation_to_counts(az, el)
                    logger.info("Pointage direct : azimuth=%.3f elevation=%.3f counts pan=%d tilt=%d",
                                az, el, pan_count, tilt_count)
                    reply = {"ok": True, "azimuthDeg": az, "elevationDeg": el,
                             "panCount": pan_count, "tiltCount": tilt_count}
                try:
                    await ws.send_json({"turret_angles": reply})
                except Exception:
                    logger.warning("Échec de l'envoi de turret_angles")
            elif cmd in ("turret_autocal_start", "turret_autocal_cancel", "turret_autocal_apply",
                         "turret_autocal_status", "turret_autocal_plots"):
                try:
                    await _autocal_command(ws, cmd, data)
                except Exception as e:
                    logger.warning("%s : échec — %s", cmd, e)
            elif cmd == "laser_check":
                # Bouton « vérifier le centrage » (panneau DEBUG) : le point laser
                # est-il sur la dernière cible cliquée ? Mesuré sur une image
                # BRUTE du flux (motor_drives/find_laser_dot.py), pas sur ce que
                # le navigateur affiche. Réponse au seul onglet demandeur.
                target = dict(_last_turret_target)
                if not target:
                    reply = {"ok": False, "error": "no_target"}
                else:
                    try:
                        from motor_drives.find_laser_dot import LOG_DIR, check_alignment
                        result = await asyncio.get_event_loop().run_in_executor(
                            None, lambda: check_alignment(
                                target["u"], target["v"], target["depthMm"],
                                out_image=os.path.join(LOG_DIR, "laser_dot.png")))
                        reply = {"ok": True, **result}
                        logger.info("Contrôle laser : %s, écart %.1f mm (az %+.2f° el %+.2f°, contraste %.1f)",
                                    "centré" if result["centered"] else ("décalé" if result["found"] else "introuvable"),
                                    result["mmTotal"], result["azDeg"], result["elDeg"], result["contrast"])
                    except Exception as e:
                        logger.warning("laser_check : échec — %s", e)
                        reply = {"ok": False, "error": str(e)}
                try:
                    await ws.send_json({"laser_check": reply})
                except Exception:
                    logger.warning("Échec de l'envoi de laser_check")
            elif cmd == "laser_record":
                # « Enregistrer ce point » (panneau DEBUG) : un échantillon de
                # calibration dont le pixel couleur est le CENTRE DÉTECTÉ du
                # point laser (sous-pixel) au lieu d'un clic -- même format que
                # record_calibration_sample, marqué source=laser_auto. Image et
                # encodeurs relus ICI, ensemble : la tourelle ne doit pas avoir
                # bougé entre les deux. Les champs ToF (u, v, depth_mm) sont ceux
                # de la cible cliquée, à quelques pixels du point : seul le
                # chemin couleur (color_*) sert à l'ajustement.
                target = dict(_last_turret_target)
                if not target:
                    reply = {"ok": False, "error": "no_target"}
                else:
                    try:
                        from motor_drives.find_laser_dot import LOG_DIR, check_alignment

                        def _measure():
                            r = check_alignment(target["u"], target["v"], target["depthMm"],
                                                out_image=os.path.join(LOG_DIR, "laser_dot.png"))
                            return r, read_current_counts()
                        result, (pan_count, tilt_count) = await asyncio.get_event_loop().run_in_executor(
                            None, _measure)
                        if not result["found"]:
                            reply = {"ok": False, "error": "not_found", **result}
                        else:
                            sample = {
                                "u": target["tofU"], "v": target["tofV"], "depth_mm": target["tofDepthMm"],
                                "fx": target["tofFx"], "cx": target["tofCx"], "cy": target["tofCy"],
                                "pan_count": pan_count, "tilt_count": tilt_count,
                                "frame": "color",
                                "color_u": result["dotU"], "color_v": result["dotV"],
                                "color_depth_mm": target["depthMm"],
                                "color_fx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["fx"],
                                "color_fy": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["fy"],
                                "color_cx": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cx"],
                                "color_cy": pixel_to_turret_angles.COLOR_CAMERA_MATRIX["cy"],
                                "distortion": target["distortion"],
                                "calibration_source": pixel_to_turret_angles.CALIBRATION_SOURCE,
                                "source": "laser_auto", "laser_contrast": result["contrast"],
                                "target_color_u": target["u"], "target_color_v": target["v"],
                            }
                            total = await asyncio.get_event_loop().run_in_executor(
                                None, _append_calibration_sample, sample, CALIBRATION_SAMPLES_COLOR_PATH)
                            logger.info("Échantillon laser enregistré (#%d) : point (%.1f, %.1f), écart %.1f mm",
                                        total, result["dotU"], result["dotV"], result["mmTotal"])
                            reply = {"ok": True, "count": total, **result}
                            try:
                                await ws.send_json({"calibration_record": {"ok": True, "sample": sample, "count": total}})
                            except Exception:
                                pass
                    except Exception as e:
                        logger.warning("laser_record : échec — %s", e)
                        reply = {"ok": False, "error": str(e)}
                try:
                    await ws.send_json({"laser_record": reply})
                except Exception:
                    logger.warning("Échec de l'envoi de laser_record")
            elif cmd == "read_encoders":
                # Lecture à la demande (bouton dédié côté frontend, voir
                # TargetingHud.tsx) de la position RÉELLE des encodeurs —
                # PAS liée à un clic sur la vidéo, contrairement à
                # "turret_target"/"record_calibration_sample" ci-dessus.
                try:
                    pan_count, tilt_count = await asyncio.get_event_loop().run_in_executor(
                        None, read_current_counts)
                except Exception as e:
                    (logger.debug if data.get("quiet") else logger.warning)("read_encoders : échec de lecture — %s", e)
                    try:
                        await ws.send_json({"encoder_reading": {"ok": False, "error": str(e)}})
                    except Exception:
                        pass
                    continue
                azimuth_deg, elevation_deg = counts_to_azimuth_elevation(pan_count, tilt_count)
                # Consigne en cours (dernier clic, maintenue à 5 Hz) : le panneau
                # DEBUG affiche l'écart consigne/position RÉELLE -- un moteur ne
                # s'arrête pas toujours exactement sur sa consigne.
                hold = current_hold_target() if motors_enabled else None
                target = {}
                if hold is not None:
                    t_az, t_el = counts_to_azimuth_elevation(*hold)
                    target = {"targetPanCount": hold[0], "targetTiltCount": hold[1],
                              "targetAzimuthDeg": t_az, "targetElevationDeg": t_el}
                # Le panneau interroge chaque seconde (`quiet`) : pas de ligne de
                # log à chaque fois, seulement pour le bouton.
                (logger.debug if data.get("quiet") else logger.info)(
                    "Encodeurs (lecture à la demande) : pan=%d tilt=%d (azimuth=%.2f elevation=%.2f) consigne=%s",
                    pan_count, tilt_count, azimuth_deg, elevation_deg, hold)
                try:
                    await ws.send_json({
                        "encoder_reading": {
                            "ok": True, "panCount": pan_count, "tiltCount": tilt_count,
                            "azimuthDeg": azimuth_deg, "elevationDeg": elevation_deg, **target,
                        },
                    })
                except Exception:
                    logger.warning("Échec de l'envoi de encoder_reading")
            elif cmd == "motors_enable":
                await _motors_enable(ws, bool(data.get("on")))
            elif cmd == "reset_motors":
                # Reset des deux axes (bouton du panneau DEBUG, voir
                # DebugPanel.tsx) : efface les verrous de Fault Bits et COUPE
                # l'alimentation des moteurs. Non conditionné par
                # motors_enabled, contrairement à "turret_target" : ce
                # drapeau protège des MOUVEMENTS non voulus, or un Reset met
                # justement les axes au repos.
                #
                # ATTENTION : redéfinit aussi le zéro Work Zone de chaque
                # drive — donc la référence de PAN/TILT_CENTER_COUNT et de tous
                # les échantillons déjà enregistrés (voir
                # motor_drives/calibrate_camera_turret.py). L'avertissement est
                # aussi porté par l'interface, qui demande confirmation.
                _last_aim_point_mm.clear()
                try:
                    await asyncio.get_event_loop().run_in_executor(None, reset_motors)
                except Exception as e:
                    logger.warning("reset_motors : échec — %s", e)
                    try:
                        await ws.send_json({"motor_reset": {"ok": False, "error": str(e)}})
                    except Exception:
                        pass
                    continue
                logger.info("Reset moteurs envoyé (zéro Work Zone redéfini)")
                try:
                    await ws.send_json({"motor_reset": {"ok": True}})
                except Exception:
                    logger.warning("Échec de l'envoi de motor_reset")
            elif cmd == "hello":
                # Marqueur de RÔLE, pas une authentification (hors périmètre).
                # Sert à (a) arbitrer la source de suivi, (b) annoncer aux
                # onglets qu'un moteur serveur est vivant (track_engine).
                if data.get("role") == "tracker":
                    if tracker_sources and ws not in tracker_sources:
                        logger.warning(
                            "Seconde source de suivi annoncée — n'activer SERVER_TRACKING "
                            "que sur UN seul publisher")
                    tracker_sources.add(ws)
                    logger.info("Source de suivi serveur annoncée (flux: %s)",
                                data.get("stream", "?"))
                elif data.get("role") == "camera":
                    # Rôle STRICTEMENT distinct de "tracker" : un publisher
                    # caméra-sans-suivi ne doit PAS entrer dans
                    # tracker_sources, sinon `track_engine` basculerait à
                    # "server" sans aucun moteur derrière. Réservé au
                    # publisher : le panneau, lui, n'envoie pas de hello (il
                    # prétendrait qu'une caméra est présente).
                    camera_sources.add(ws)
                    logger.info("Source caméra annoncée (%s)", data.get("model", "?"))
                elif data.get("role") in ("recording_color", "recording_depth"):
                    role = data["role"]
                    recording_publishers[role] = {
                        "ws": ws, "state": data.get("state", "direct"),
                        "bootMode": data.get("bootMode", "unknown"), "error": None,
                    }
                    logger.info("Contrôle enregistrement annoncé : %s (%s)",
                                role, data.get("bootMode", "?"))
            elif cmd == "camera_set":
                params = _sanitize_camera_params(data.get("params"))
                if not params:
                    logger.warning("camera_set ignoré : aucun réglage valide (%r)",
                                   data.get("params"))
                    continue
                # FUSION, pas remplacement : le panneau n'envoie que ce que
                # l'opérateur vient de toucher, et deux onglets qui règlent
                # deux choses différentes ne doivent pas s'annuler.
                camera_command["params"].update(params)
                camera_command["reset"] = False
                camera_command["seq"] += 1
                _schedule_camera_save()
                logger.info("Réglages caméra demandés (seq=%d) : %s",
                            camera_command["seq"], params)
            elif cmd == "camera_reset":
                camera_command["params"] = {}
                camera_command["reset"] = True
                camera_command["seq"] += 1
                _schedule_camera_save()
                logger.info("Retour aux réglages caméra par défaut (seq=%d)",
                            camera_command["seq"])
            elif cmd == "camera_state":
                # Rapport de capacités remonté par le publisher : stocké tel
                # quel, relayé aux onglets par la diffusion périodique.
                if ws in camera_sources:
                    camera_report = data
                    camera_rev += 1
                    # Le bloc `fusion` de /ws/depth porte la géométrie couleur en
                    # contre-vérification. On ne rediffuse QUE si le triplet a
                    # vraiment changé : `camera_rev` bouge à ~2 Hz (REPORT_S = 0,5 s),
                    # et rediffuser dessus ajouterait un broadcast à 2 Hz sur tous
                    # les onglets pour une valeur identique. C'est le SEUL couplage
                    # entre les deux sockets, et il est borné à ce triplet.
                    geom = _color_geom_from_report()
                    key = None if geom is None else (
                        geom.get("width"), geom.get("height"), geom.get("serial"),
                        geom.get("offset_x"), geom.get("offset_y"))
                    if key != _fusion_color_geom:
                        _fusion_color_geom = key
                        await _depth_broadcast(_depth_state_message())
            elif cmd == "recording_publisher_state":
                role = data.get("role")
                current = recording_publishers.get(role)
                if current is not None and current.get("ws") is ws:
                    current.update({
                        "state": data.get("state", current.get("state")),
                        "mode": data.get("mode"),
                        "session": data.get("session"),
                        "seq": data.get("seq"),
                        "error": data.get("error"),
                    })
                    await _recording_broadcast()
            elif cmd == "start_track":
                box = _norm_box(data.get("box"))
                if box is None:
                    logger.warning("start_track ignoré : ROI invalide (%r)", data.get("box"))
                    continue
                mode = data.get("mode")
                axes = data.get("axes")
                track_command.update({
                    "seq": track_command["seq"] + 1,
                    "active": True,
                    "mode": mode if mode in ("line", "object") else "line",
                    "box": box,
                    "axes": axes if axes in ("x", "y", "both") else "both",
                    # Ancre de l'axe non suivi. À défaut, la consigne courante.
                    "base": _norm_pt(data.get("base")) or dict(zip(
                        ("x", "y"),
                        gimbal_position_to_target(gimbal["set_az"], gimbal["set_el"]))),
                })
                _track_cmd_ts = time.monotonic()
                track_command_owner = ws
                _set_ignored_logged = False
                logger.info("Suivi serveur demandé : mode=%s seq=%d",
                            track_command["mode"], track_command["seq"])
            elif cmd == "stop_track":
                track_command.update({
                    "seq": track_command["seq"] + 1,
                    "active": False, "mode": None, "box": None, "base": None,
                })
                _track_cmd_ts = time.monotonic()
                track_command_owner = None
                _set_ignored_logged = False
                # set_az/set_el sont LAISSÉS où ils sont : le gimbal tient la
                # dernière position suivie, comme `set` côté frontend.
                _reset_track_state()
                logger.info("Suivi serveur arrêté (seq=%d)", track_command["seq"])
            elif cmd == "track":
                # Un onglet « legacy » (moteur local) ne doit pas écraser le
                # suivi serveur. Sans source de suivi enregistrée — le monde
                # d'aujourd'hui, SERVER_TRACKING=0 — la condition est fausse et
                # le comportement est strictement inchangé.
                if tracker_sources and ws not in tracker_sources and track_command["active"]:
                    continue
                # Résultat EN VOL arrivant après un stop_track : le moteur avait
                # déjà calculé cette frame avant de voir le nouveau seq. Sans ce
                # garde il ressusciterait un suivi qu'on vient d'arrêter (le
                # serveur est l'autorité sur « suit-on, oui ou non »).
                if ws in tracker_sources and not track_command["active"]:
                    continue
                status = data.get("status", "idle")
                track_state.update({
                    "mode": data.get("mode"),
                    "status": status,
                    "point": data.get("point"),
                    "line": data.get("line"),
                    "box": data.get("box"),
                    "angle": data.get("angle", 0.0),
                    "score": data.get("score", 0.0),
                    "reason": data.get("reason"),
                    "found": data.get("found", 0),
                    "needed": data.get("needed", 0),
                })
                _track_state_ts = time.monotonic()
                track_owner = ws if status != "idle" else None
                track_source = ws if status != "idle" else None
    finally:
        gimbal_clients.discard(ws)
        # AVANT tout le reste : l'onglet qui tenait le tir est parti, on coupe.
        await laser.owner_gone(ws)
        was_tracker = ws in tracker_sources
        tracker_sources.discard(ws)
        for role, current in list(recording_publishers.items()):
            if current.get("ws") is ws:
                recording_publishers.pop(role, None)
        if ws in camera_sources:
            camera_sources.discard(ws)
            # La COMMANDE est conservée (elle sera réappliquée quand le
            # publisher reviendra), mais le rapport ne vaut plus rien : la
            # caméra n'est plus tenue par personne.
            camera_report = None
            camera_rev += 1
            logger.warning("Source caméra déconnectée — contrôles caméra indisponibles")
        if track_command_owner is ws:
            # On NE touche PAS au suivi : c'est précisément l'indépendance au
            # navigateur recherchée. N'importe quel autre onglet peut arrêter.
            track_command_owner = None
            logger.info("L'onglet ayant désigné la ROI s'est déconnecté — suivi CONSERVÉ")
        if track_owner is ws:
            track_owner = None
            track_source = None
            if was_tracker:
                # Publisher parti : on garde track_command pour qu'il reprenne
                # au même seq en se reconnectant, mais on cesse d'affirmer un
                # verrouillage périmé (le chien de garde 2 nettoiera si absent).
                track_state["status"] = "lost"
                track_state["point"] = None
                logger.warning("Source de suivi serveur déconnectée — suivi marqué « perdu »")
            else:
                _reset_track_state()
        logger.info("Client gimbal déconnecté (%d actif(s))", len(gimbal_clients))
    return ws


async def ws_depth(request):
    """Canal profondeur : le publisher pousse du BINAIRE, les onglets le
    reçoivent, et les commandes de densité remontent en TEXT sur ce même
    socket. Voir le bloc « Profondeur ToF » en tête de fichier pour le format
    de frame (miroir : `frontend/src/lib/depthFrame.ts`)."""
    global depth_source, depth_hello, depth_tof

    ws = web.WebSocketResponse(max_msg_size=DEPTH_MAX_MSG_SIZE, heartbeat=20)
    await ws.prepare(request)

    # Le rôle d'un socket n'est connaissable qu'à son PREMIER message, et un
    # onglet n'envoie rien tant que l'opérateur ne touche à rien. Tout le monde
    # entre donc par « onglet », et le hello du publisher l'en fera sortir.
    depth_viewers.add(ws)
    try:
        # Instantané à la connexion, même motif que le rapport caméra de
        # ws_gimbal : sans lui, un onglet ouvert en cours de session ignorerait
        # la densité courante et l'existence même d'une source.
        await ws.send_json(_depth_state_message())
    except Exception:
        logger.warning("Échec de l'envoi de l'instantané profondeur au nouveau client")

    try:
        async for msg in ws:
            if msg.type == web.WSMsgType.BINARY:
                # Seul le publisher émet du binaire. Sans ce garde, un onglet
                # (ou un client mal écrit) pourrait injecter de fausses frames
                # à tous les autres.
                if ws is not depth_source:
                    continue
                # Relais EN LIGNE dans la boucle de lecture du publisher —
                # délibérément PAS une tâche de diffusion de fond comme
                # gimbal_broadcast_loop. Aucun tampon, aucune copie, et la
                # contre-pression remonte jusqu'au `send_bytes` du publisher,
                # qui perd alors des frames au lieu de les empiler.
                # `BlazeCameraCapture` ne garde que la dernière frame : un
                # ralentissement coûte de la fraîcheur, jamais de la mémoire.
                dead = set()
                for client in depth_clients:
                    try:
                        await asyncio.wait_for(client.send_bytes(msg.data),
                                               DEPTH_SEND_TIMEOUT_S)
                    except Exception:
                        dead.add(client)
                if dead:
                    for client in dead:
                        depth_clients.discard(client)
                        depth_viewers.discard(client)
                    logger.info("Onglet(s) profondeur injoignable(s) retiré(s) : %d", len(dead))
                    await _notify_depth_subscribers()
                continue

            if msg.type != web.WSMsgType.TEXT:
                continue
            try:
                data = msg.json()
            except ValueError:
                continue
            cmd = data.get("cmd")

            if cmd == "hello" and data.get("role") == "depth":
                if depth_source is not None and depth_source is not ws:
                    logger.warning("Second publisher profondeur annoncé — la blaze "
                                   "ne peut être détenue que par UN process")
                # ORDRE IMPORTANT : sortir des ensembles d'onglets AVANT de
                # devenir la source. L'inverse ferait recevoir au publisher ses
                # propres frames relayées.
                depth_viewers.discard(ws)
                depth_clients.discard(ws)
                depth_source = ws
                depth_tof = data.get("tof")
                depth_hello = {k: v for k, v in data.items()
                               if k not in ("cmd", "role", "tof")}
                logger.info("Source profondeur annoncée (%s %s, %sx%s)",
                            depth_hello.get("model", "?"), depth_hello.get("serial", "?"),
                            depth_hello.get("width", "?"), depth_hello.get("height", "?"))
                # Le publisher vient de repartir de zéro (voir DepthLink._run) :
                # lui redonner le décompte et la densité en vigueur.
                await _notify_depth_subscribers()
                await depth_source.send_json({"cmd": "depth_config", **depth_config})
                await _depth_broadcast(_depth_state_message())

            elif cmd == "depth_config":
                density = data.get("density")
                if density not in DEPTH_DENSITIES:
                    logger.warning("Densité profondeur invalide ignorée : %r", density)
                    continue
                if density == depth_config["density"]:
                    continue
                depth_config["density"] = density
                depth_config["seq"] += 1
                logger.info("Densité profondeur : %s (seq %d)", density, depth_config["seq"])
                if depth_source is not None:
                    try:
                        await depth_source.send_json({"cmd": "depth_config", **depth_config})
                    except Exception:
                        logger.warning("Échec de la transmission de la densité au publisher")
                await _depth_broadcast(_depth_state_message())

            elif cmd == "depth_camera_report":
                # Vient du publisher : les capacités ont changé (un réglage a
                # été appliqué, et les bornes qui en dépendent avec).
                if ws is not depth_source:
                    continue
                depth_tof = data.get("tof")
                await _depth_broadcast(_depth_state_message())

            elif cmd == "depth_camera_set":
                # Vient d'un onglet : relayé tel quel au publisher, qui est le
                # seul à toucher la caméra. `server.py` ne valide pas les
                # valeurs — c'est la caméra qui fait autorité sur ses bornes,
                # et elle les rapporte en retour (voir depth_camera_report).
                if depth_source is None:
                    logger.warning("depth_camera_set ignoré : aucune source profondeur")
                    continue
                params = data.get("params")
                if not isinstance(params, dict) or not params:
                    logger.warning("depth_camera_set ignoré : paramètres invalides (%r)", params)
                    continue
                try:
                    await depth_source.send_json({"cmd": "depth_camera_set", "params": params})
                except Exception:
                    logger.warning("Échec de la transmission des réglages ToF au publisher")

            elif cmd == "depth_subscribe":
                if ws is depth_source:
                    continue
                before = len(depth_clients)
                if data.get("on"):
                    depth_clients.add(ws)
                else:
                    depth_clients.discard(ws)
                if len(depth_clients) != before:
                    await _notify_depth_subscribers()
    finally:
        depth_viewers.discard(ws)
        was_subscribed = ws in depth_clients
        depth_clients.discard(ws)
        if ws is depth_source:
            depth_source = None
            depth_hello = None
            depth_tof = None
            logger.warning("Source profondeur déconnectée — les onglets basculent "
                           "sur le nuage simulé")
            await _depth_broadcast(_depth_state_message())
        elif was_subscribed:
            await _notify_depth_subscribers()
    return ws


# --- Assistant d'étalonnage : /ws/calib --------------------------------------
#
# Pourquoi une TROISIÈME socket plutôt qu'un ajout à /ws/gimbal ou /ws/depth :
# une vignette d'aperçu fait ~50 ko et il en part deux par tick. Le broadcast
# gimbal est séquentiel à 50 Hz, c'est exactement la faute que `depth_link.py`
# interdit explicitement. Et /ws/depth transporte déjà du binaire, mais d'UN
# SEUL format — y mêler un second type de message binaire obligerait les deux
# décodeurs à se renifler mutuellement.
#
# Répartition des rôles, et elle est la raison d'être de tout le dessin :
#
#   * les deux PUBLISHERS détiennent les caméras (les GigE s'ouvrent en accès
#     exclusif, CALIBRATION.md §1.3) et sont les seuls à avoir cv2. Ils
#     détectent la mire, écrivent les PNG, et n'envoient ici que des listes de
#     points 2D et des vignettes déjà encodées ;
#   * dans ce protocole d'étalonnage, `server.py` n'ouvre jamais une image. Il apparie, compte la couverture
#     (via le jumeau stdlib `calib_coverage`), lance le solveur EN SOUS-PROCESS
#     et recharge à chaud. La contrainte « ni cv2 ni numpy dans ce process »
#     tient donc telle quelle.
#
# Conséquence à assumer et à afficher : pendant une session, la blaze diffuse
# son composant Intensity à la place de Range, donc LE FLUX DE PROFONDEUR EST
# SUSPENDU. Le flux vidéo couleur, lui, ne s'arrête jamais — c'est l'argument
# qui a fait mettre le mode étalonnage DANS les publishers plutôt que dans un
# troisième process qui aurait dû leur arracher les caméras.
CALIB_MAX_MSG_SIZE = 2 * 1024 * 1024
CALIB_SEND_TIMEOUT_S = 0.5

# Écart d'horodatage au-delà duquel une paire est refusée (CALIBRATION.md §6.2).
# Les deux caméras tournent librement dans deux process sans trigger commun ;
# `capture_images.py`, lui, les déclenche par trigger logiciel. À dire
# franchement : ces 60 ms bornent l'arrivée côté hôte, pas l'instant
# d'exposition — sans trigger commun il n'existe pas de meilleur observable.
CALIB_MAX_SKEW_MS = float(os.environ.get("CALIB_MAX_SKEW_MS", "60") or 60)

# Délai de garde d'une capture : au-delà, la pose est perdue plutôt que de
# laisser la session bloquée sur un publisher muet.
CALIB_CAPTURE_TIMEOUT_S = 6.0

CALIB_ROLES = ("calib_color", "calib_depth")
CALIB_SESSION_DIR = os.environ.get("FUSION_CALIB_DIR") or os.path.join(ROOT, "calibration")

calib_viewers = set()      # onglets connectés à /ws/calib
calib_watchers = set()     # sous-ensemble ABONNÉ aux aperçus
calib_sources = {}         # rôle -> socket du publisher
calib_devices = {}         # rôle -> dernier `device` annoncé
calib_boards = {}          # rôle -> géométrie de mire annoncée
calib_status = {}          # rôle -> idle | entering | ready | leaving
calib_session = None       # dict de session, ou None
calib_error = None         # dernière erreur de session, {code, detail}
calib_result = None        # dernier résultat de résolution
calib_solving = False
calib_loading = False      # relecture d'une ancienne session en cours
_calib_pending = None      # capture en cours : {pose_id, replies, event}

# Nom d'un répertoire de session rouvrable. Le nom vient d'un message
# navigateur : il ne doit désigner qu'un enfant DIRECT de CALIB_SESSION_DIR.
CALIB_SESSION_NAME = re.compile(r"^[A-Za-z0-9_-]{1,64}$")
CALIB_RELOAD_TIMEOUT_S = 120.0


def _calib_state_message():
    """Instantané complet, envoyé à la connexion ET à chaque changement.

    Même sémantique que `depth_state`, pour la même raison : un onglet ouvert en
    cours de session doit pouvoir rendre son écran sans état de handshake.
    """
    poses = [] if calib_session is None else calib_session["poses"]
    # Le plancher de paires se juge sur les poses ACCEPTÉES. Compter les
    # rejetées annoncerait « 8 paires » à un opérateur qui en a zéro
    # d'exploitable, et le verdict cesserait de dire quoi que ce soit.
    accepted = sum(1 for p in poses if p["ok"])
    cov = _calib_coverage()
    return {
        "cmd": "calib_state",
        "publishers": {role: {"connected": role in calib_sources,
                              "device": calib_devices.get(role),
                              "status": calib_status.get(role, "idle")}
                       for role in CALIB_ROLES},
        "board": calib_boards.get("calib_color") or calib_boards.get("calib_depth"),
        "session": None if calib_session is None else {
            "id": calib_session["id"],
            "dir": calib_session["dir"],
            "started_at": calib_session["started_at"],
            "next_pose_id": calib_session["next_pose_id"],
            "capturing": _calib_pending is not None,
            "loaded": calib_session.get("loaded", False),
        },
        "sessions": _calib_sessions(),
        "loading": calib_loading,
        "poses": poses,
        "accepted": accepted,
        "coverage": cov,
        "targets": calib_coverage.targets(),
        # Les défauts viennent du JUMEAU stdlib, donc du même calcul que le
        # solveur hors ligne — verrouillé par test_calib.py sur les dix paires.
        "failures": calib_coverage.verdict(cov, accepted),
        "solving": calib_solving,
        "result": calib_result,
        "error": calib_error,
        "max_skew_ms": CALIB_MAX_SKEW_MS,
    }


def _calib_coverage():
    """Couverture des poses ACCEPTÉES, dans le repère de l'image couleur.

    Le point principal n'est pas encore résolu pendant une session : on retombe
    sur le centre de l'image, exactement comme `calibration.py --check`. Sur
    l'échantillon l'écart est de 54,2 % contre 55,9 %, soit le même verdict.
    """
    if calib_session is None:
        return None
    # SEULES les poses acceptées comptent. Les rejetées restent dans la liste
    # pour que l'opérateur voie pourquoi son geste n'a pas compté, mais elles
    # n'ont pas de coins — les inclure ferait à la fois planter le calcul et,
    # pire si ça passait, créditer l'opérateur d'une couverture qu'il n'a pas.
    accepted = [p["corners"] for p in calib_session["poses"]
                if p["ok"] and p["corners"]]
    if not accepted:
        return None
    # Une session rouverte porte la géométrie de SES images : la caméra en
    # service peut avoir changé de résolution depuis.
    geom = calib_session.get("geometry") or calib_devices.get("calib_color") or {}
    width = geom.get("width") or 0
    height = geom.get("height") or 0
    board = calib_session.get("board") or calib_boards.get("calib_color") or {}
    if not (width and height and board):
        return None
    return calib_coverage.coverage(
        accepted, width, height,
        int(board.get("rows", 8)), int(board.get("cols", 5)))


async def _calib_broadcast(message=None):
    dead = set()
    payload = _calib_state_message() if message is None else message
    for viewer in calib_viewers:
        try:
            await viewer.send_json(payload)
        except Exception:
            dead.add(viewer)
    for viewer in dead:
        calib_viewers.discard(viewer)
        calib_watchers.discard(viewer)


async def _calib_to_sources(message):
    """Envoie aux DEUX publishers. Rend la liste des rôles absents."""
    missing = []
    for role in CALIB_ROLES:
        ws = calib_sources.get(role)
        if ws is None:
            missing.append(role)
            continue
        try:
            await ws.send_json(message)
        except Exception:
            logger.warning("Échec de l'envoi à %s", role)
            missing.append(role)
    return missing


async def _calib_notify_watchers():
    """Tient les publishers au courant du nombre d'abonnés aux aperçus.

    À zéro, ils n'encodent RIEN : hors session, ou wizard fermé, la détection
    plein cadre à 3 Hz sur deux publishers serait du CPU brûlé en pure perte —
    et sur une Orin ce CPU est celui du pipeline vidéo.
    """
    await _calib_to_sources({"cmd": "calib_preview_subscribers",
                             "n": len(calib_watchers)})


def _calib_set_error(code, detail=None):
    global calib_error
    calib_error = None if code is None else {"code": code, "detail": detail}


async def _calib_start():
    """Ouvre une session : répertoire neuf, puis les deux publishers en mode
    étalonnage."""
    global calib_session, calib_result
    if calib_session is not None:
        return "already_running"
    missing = [r for r in CALIB_ROLES if r not in calib_sources]
    if missing:
        _calib_set_error("no_publisher", ", ".join(missing))
        return "no_publisher"
    # Un `FUSION_CALIB_FILE` explicite gagne TOUJOURS sur le répertoire
    # d'exécution (fusion_calibration.discover_path) : déployer sans le retirer
    # serait un no-op silencieux, c'est-à-dire le pire résultat possible — un
    # opérateur convaincu d'avoir ré-étalonné, et rien qui ait changé.
    if FUSION_CALIB_FILE:
        _calib_set_error("calib_file_pinned", FUSION_CALIB_FILE)
        return "calib_file_pinned"
    # Les deux publishers doivent parler de la MÊME mire : des géométries
    # différentes donneraient deux jeux de coins incomparables, et un solveur
    # qui échoue sans dire pourquoi.
    boards = [calib_boards.get(r) for r in CALIB_ROLES]
    if boards[0] != boards[1]:
        _calib_set_error("board_mismatch", "%r vs %r" % tuple(boards))
        return "board_mismatch"

    session_id = time.strftime("%Y%m%d_%H%M%S", time.localtime())
    directory = os.path.join(CALIB_SESSION_DIR, session_id)
    try:
        os.makedirs(directory, exist_ok=True)
    except OSError as exc:
        _calib_set_error("session_dir_failed", str(exc))
        return "session_dir_failed"

    calib_result = None
    _calib_set_error(None)
    calib_session = {"id": session_id, "dir": directory,
                     "started_at": time.time(), "poses": [], "next_pose_id": 0}
    await _calib_to_sources({"cmd": "calib_mode", "on": True,
                             "session_id": session_id})
    logger.info("Session d'étalonnage %s ouverte (%s) — le flux de profondeur "
                "est SUSPENDU jusqu'à sa fermeture", session_id, directory)
    return None


def _calib_active_xml():
    """Contenu de l'étalonnage EN SERVICE, ou None."""
    path = getattr(fusion_calib, "path", None)
    try:
        with open(path, "rb") as fh:
            return fh.read()
    except (OSError, TypeError):
        return None


def _calib_sessions():
    """Les sessions sur disque qu'on peut rouvrir, plus récentes d'abord.

    `active` marque la session d'où vient l'étalonnage en service : le
    déploiement COPIE son XML, donc les octets sont identiques.
    """
    try:
        names = os.listdir(CALIB_SESSION_DIR)
    except OSError:
        return []
    active_xml = _calib_active_xml()
    sessions = []
    for name in names:
        directory = os.path.join(CALIB_SESSION_DIR, name)
        if not CALIB_SESSION_NAME.match(name) or not os.path.isdir(directory):
            continue
        try:
            files = set(os.listdir(directory))
        except OSError:
            continue
        pairs = sum(1 for f in files if f.startswith("color_") and f.endswith(".png")
                    and "blaze_" + f[len("color_"):] in files)
        if pairs:
            xmls = [f for f in files if f.endswith(".xml")]
            active = False
            if active_xml is not None:
                for f in xmls:
                    xml_path = os.path.join(directory, f)
                    try:
                        if os.path.getsize(xml_path) == len(active_xml):
                            with open(xml_path, "rb") as fh:
                                active = fh.read() == active_xml
                    except OSError:
                        pass
                    if active:
                        break
            sessions.append({"id": name, "pairs": pairs, "solved": bool(xmls),
                             "active": active})
    sessions.sort(key=lambda s: s["id"], reverse=True)
    return sessions


def _calib_saved_result(directory):
    """Le résultat d'une session DÉJÀ résolue, relu depuis son XML.

    Même forme que le dict de `calib_solver.solve`, pour que l'assistant
    affiche le bloc de résultat comme après une résolution. Le XML retenu est
    celui en service s'il est là, sinon le plus récent. Rend None si la
    session n'a jamais été résolue.
    """
    active_xml = _calib_active_xml()
    candidates = []
    try:
        for name in os.listdir(directory):
            if name.endswith(".xml"):
                path = os.path.join(directory, name)
                with open(path, "rb") as fh:
                    payload = fh.read()
                candidates.append((payload == active_xml, os.path.getmtime(path),
                                   path, payload.decode("utf-8", "replace")))
    except OSError:
        return None
    if not candidates:
        return None
    active, _mtime, path, text = max(candidates)

    def node(tag):
        match = re.search(r"<%s>\s*([^<\s]+)\s*</%s>" % (tag, tag), text)
        if not match:
            return None
        try:
            return float(match.group(1))
        except ValueError:
            return None

    pair_count = node("pairCount")
    return {"ok": True, "solved": True, "forced": False, "image_dir": directory,
            "xml": path, "pair_count": int(pair_count or 0),
            "rms_color": node("rmsColor"), "rms_stereo": node("rmsStereo"),
            "coverage": None, "failures": [], "error": None, "log": "",
            "deployed": {"xml": path} if active else None}


async def _calib_load(session_id):
    """Rouvre une session déjà capturée : ses poses, re-détectées depuis les
    PNG, et sa couverture. On peut ensuite y ajouter des poses ou la résoudre."""
    global calib_session, calib_result, calib_loading
    if calib_session is not None:
        return "already_running"
    if calib_loading:
        return "load_busy"
    if not isinstance(session_id, str) or not CALIB_SESSION_NAME.match(session_id):
        _calib_set_error("load_failed", str(session_id))
        return "load_failed"
    directory = os.path.join(CALIB_SESSION_DIR, session_id)
    if not os.path.isdir(directory):
        _calib_set_error("load_failed", session_id)
        return "load_failed"

    calib_loading = True
    await _calib_broadcast()
    try:
        proc = await asyncio.create_subprocess_exec(
            sys.executable, "-m", "calib.calib_reload", directory, cwd=os.path.abspath(ROOT),
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
        try:
            stdout, stderr = await asyncio.wait_for(proc.communicate(),
                                                    CALIB_RELOAD_TIMEOUT_S)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()
            _calib_set_error("load_failed", "délai dépassé")
            return "load_failed"
        try:
            data = json.loads(stdout.decode("utf-8", "replace"))
        except ValueError:
            data = None
        if not isinstance(data, dict) or not data.get("ok"):
            detail = (data or {}).get("error") if isinstance(data, dict) else None
            _calib_set_error("load_failed", detail or stderr.decode("utf-8", "replace")[-400:])
            return "load_failed"
    except OSError as exc:
        _calib_set_error("load_failed", str(exc))
        return "load_failed"
    finally:
        calib_loading = False

    poses = data.get("poses") or []
    calib_result = _calib_saved_result(directory)
    _calib_set_error(None)
    calib_session = {
        "id": session_id, "dir": directory,
        "started_at": os.path.getmtime(directory),
        "poses": poses,
        "next_pose_id": max((p["pose_id"] for p in poses), default=-1) + 1,
        "loaded": True,
        "geometry": {"width": data.get("width"), "height": data.get("height")},
        "board": data.get("board"),
    }
    # Les publishers présents passent en mode étalonnage, comme pour une
    # session neuve : la session rouverte peut être complétée.
    await _calib_to_sources({"cmd": "calib_mode", "on": True,
                             "session_id": session_id})
    logger.info("Session d'étalonnage %s rouverte : %d paires, %d exploitables",
                session_id, len(poses), sum(1 for p in poses if p["ok"]))
    return None


async def _calib_stop(keep=True):
    global calib_session
    if calib_session is None:
        return
    directory = calib_session["dir"]
    session_id = calib_session["id"]
    # Abandonner une session ROUVERTE ne doit jamais effacer ses images : elles
    # existaient avant qu'on l'ouvre, et elles ont souvent servi à l'étalonnage
    # en service.
    if calib_session.get("loaded"):
        keep = True
    calib_session = None
    await _calib_to_sources({"cmd": "calib_mode", "on": False})
    if not keep:
        _calib_discard_dir(directory)
    logger.info("Session d'étalonnage %s fermée (%s)", session_id,
                "conservée" if keep else "effacée")


def _calib_discard_dir(directory):
    """Efface une session abandonnée, fichier par fichier.

    Pas de `shutil.rmtree` : ce chemin vient d'un message navigateur, et un
    effacement récursif piloté depuis le réseau est exactement ce qu'on ne veut
    pas écrire. On ne supprime que les noms qu'on a nous-mêmes créés.
    """
    try:
        for name in os.listdir(directory):
            if name.startswith(("color_", "blaze_")) or name == "capture_metadata.json":
                os.remove(os.path.join(directory, name))
        os.rmdir(directory)
    except OSError as exc:
        logger.warning("Session %s non effacée : %s", directory, exc)


def _calib_remove_pose_files(pose_id, directory):
    for prefix in ("color", "blaze"):
        try:
            os.remove(os.path.join(directory, "%s_%d.png" % (prefix, pose_id)))
        except OSError:
            pass


async def _calib_capture():
    """Attribue un `pose_id` et le diffuse AUX DEUX publishers.

    L'appariement se fait par cet identifiant, jamais par horodatage ni par
    ordre d'arrivée : deux compteurs indépendants se désynchroniseraient au
    premier rejet, et le solveur apparierait alors `color_N` à `blaze_N±1` — une
    extrinsèque plausible et fausse, ce qui est pire que pas d'extrinsèque.
    """
    global _calib_pending
    if calib_session is None:
        return "no_session"
    if _calib_pending is not None:
        return "capture_busy"
    pose_id = calib_session["next_pose_id"]
    _calib_pending = {"pose_id": pose_id, "replies": {},
                      "event": asyncio.Event()}
    missing = await _calib_to_sources({"cmd": "calib_capture", "pose_id": pose_id,
                                       "dir": calib_session["dir"]})
    if missing:
        _calib_pending = None
        _calib_set_error("publisher_lost", ", ".join(missing))
        return "publisher_lost"
    asyncio.ensure_future(_calib_capture_watchdog(pose_id))
    return None


async def _calib_capture_watchdog(pose_id):
    """Conclut la capture, que les deux réponses arrivent ou non."""
    global _calib_pending
    pending = _calib_pending
    if pending is None or pending["pose_id"] != pose_id:
        return
    try:
        await asyncio.wait_for(pending["event"].wait(), CALIB_CAPTURE_TIMEOUT_S)
    except asyncio.TimeoutError:
        pass
    if _calib_pending is not pending:
        return
    _calib_pending = None
    # Ce chien de garde tourne dans une tâche détachée : sans ce garde, une
    # exception y partirait dans un « Task exception was never retrieved » que
    # personne ne lit, et la session resterait silencieusement bloquée — le
    # genre de panne qu'on ne diagnostique qu'en relisant le code.
    try:
        await _calib_settle_pose(pending)
    except Exception:
        logger.exception("Échec du dépouillement de la pose %d", pose_id)
        _calib_set_error("capture_failed", "pose %d" % pose_id)
    await _calib_broadcast()


async def _calib_settle_pose(pending):
    """Accepte ou rejette la paire, et n'accepte QUE si les deux vont bien."""
    pose_id = pending["pose_id"]
    replies = pending["replies"]
    if calib_session is None:
        return
    calib_session["next_pose_id"] = pose_id + 1

    missing = [r for r in CALIB_ROLES if r not in replies]
    if missing:
        _calib_reject(pose_id, "no_reply", missing)
        return
    bad = [r for r in CALIB_ROLES if not replies[r].get("ok")]
    if bad:
        _calib_reject(pose_id, replies[bad[0]].get("reject") or "not_found", bad)
        return

    skew = abs(float(replies["calib_color"].get("ts_ms") or 0.0)
               - float(replies["calib_depth"].get("ts_ms") or 0.0))
    if skew > CALIB_MAX_SKEW_MS:
        _calib_reject(pose_id, "skew", [], skew_ms=skew)
        return

    # Les coins COULEUR seuls alimentent le guidage : la couverture est une
    # statistique de l'image couleur, c'est elle dont la distorsion est
    # étalonnée. Les coins blaze n'existent que pour le solveur, qui les
    # re-détectera lui-même depuis le PNG.
    calib_session["poses"].append({
        "pose_id": pose_id, "ok": True, "reject": None, "skew_ms": skew,
        "drift_px": max(float(replies[r].get("drift_px") or 0.0)
                        for r in CALIB_ROLES),
        "corners": replies["calib_color"].get("corners") or [],
    })
    logger.info("Pose %d acceptée (écart %.1f ms)", pose_id, skew)


def _calib_reject(pose_id, reject, roles, skew_ms=None):
    detail = ", ".join(roles) if roles else None
    logger.info("Pose %d rejetée : %s%s", pose_id, reject,
                " (" + detail + ")" if detail else "")
    _calib_remove_pose_files(pose_id, calib_session["dir"])
    # La pose rejetée reste DANS la liste, marquée : l'opérateur doit voir
    # pourquoi sa dernière tentative n'a pas compté, sinon il refait le même
    # geste. Elle n'entre pas dans la couverture, qui ne lit que `corners`.
    calib_session["poses"].append({
        "pose_id": pose_id, "ok": False, "reject": reject, "detail": detail,
        "skew_ms": skew_ms, "drift_px": None, "corners": None,
    })


def _calib_drop(pose_id):
    if calib_session is None:
        return "no_session"
    before = len(calib_session["poses"])
    calib_session["poses"] = [p for p in calib_session["poses"]
                              if p["pose_id"] != pose_id]
    if len(calib_session["poses"]) == before:
        return "unknown_pose"
    _calib_remove_pose_files(pose_id, calib_session["dir"])
    return None


def _calib_write_metadata():
    """Écrit `capture_metadata.json`, l'entrée obligatoire du solveur.

    Tout vient de ce que le serveur sait DÉJÀ : le `hello` de profondeur porte
    les intrinsèques blaze, les deux `hello` d'étalonnage portent les numéros de
    série, et la géométrie de mire est annoncée par les publishers. Rien n'est
    deviné — si l'une de ces sources manque, on refuse plutôt que d'inventer une
    focale, qui produirait une extrinsèque fausse sans le moindre symptôme.
    """
    if calib_session is None:
        return "no_session"
    board = calib_boards.get("calib_color") or {}
    depth = calib_devices.get("calib_depth") or {}
    color = calib_devices.get("calib_color") or {}
    intrinsics = depth_hello if isinstance(depth_hello, dict) else None
    if not intrinsics or not intrinsics.get("fx"):
        return "blaze_intrinsics_unknown"
    meta = {
        "chessboard_rows": int(board.get("rows", 8)),
        "chessboard_cols": int(board.get("cols", 5)),
        #"field_size": float(board.get("field_size_mm", 40)), # Standard calibration target
        "field_size": float(board.get("field_size_mm", 26)),
        "num_images": sum(1 for p in calib_session["poses"] if p["ok"]),
        "blaze_serial_number": str(depth.get("serial") or intrinsics.get("serial") or ""),
        "color_device_id": str(color.get("serial") or ""),
        "blaze_focal_length": float(intrinsics["fx"]),
        "blaze_principal_point_u": float(intrinsics.get("cx", 0.0)),
        "blaze_principal_point_v": float(intrinsics.get("cy", 0.0)),
        "blaze_coordinate_scale": float(intrinsics.get("scale_mm", 0.0)),
        "blaze_invalid_data_value": int(intrinsics.get("invalid_raw", 0)),
        "blaze_width": int(intrinsics.get("width", 0)),
        "blaze_height": int(intrinsics.get("height", 0)),
        "capture_source": "wizard",
    }
    if not meta["blaze_serial_number"] or not meta["color_device_id"]:
        return "serial_unknown"
    path = os.path.join(calib_session["dir"], "capture_metadata.json")
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as fh:
        json.dump(meta, fh, indent=2, sort_keys=True)
    os.replace(tmp, path)
    return None


async def _calib_solve(force=False):
    """Lance le solveur hors process, puis rediffuse l'état.

    `calib_solving` est posé AVANT le premier `await` : deux onglets qui
    cliquent ensemble lanceraient sinon deux `stereoCalibrate` sur le même
    répertoire, dont le second écraserait l'artefact du premier en cours
    d'écriture.
    """
    global calib_solving, calib_result
    if calib_session is None:
        return "no_session"
    if calib_solving:
        return "solve_busy"
    failure = _calib_write_metadata()
    if failure:
        # DIFFUSER le refus, pas seulement l'enregistrer : sans ça, un opérateur
        # qui clique « RÉSOUDRE » sans publisher de profondeur (donc sans
        # intrinsèques blaze) verrait une interface parfaitement immobile, ce
        # qui se lit comme un bouton cassé plutôt que comme un prérequis
        # manquant.
        _calib_set_error(failure)
        await _calib_broadcast()
        return failure
    calib_solving = True
    await _calib_broadcast()
    try:
        calib_result = await calib_solver.solve(calib_session["dir"], force=force)
    finally:
        calib_solving = False
    if calib_result.get("error"):
        _calib_set_error("solve_failed", calib_result["error"])
    await _calib_broadcast()
    return None


async def _calib_adopt():
    """Met l'artefact résolu en service et recharge À CHAUD.

    C'est ici que se paie le choix d'avoir mis `fusion` dans `depth_state` :
    tous les onglets voient `fusion.source` passer de `sample` à `runtime` et
    `fusion.rev` avancer, sans rechargement de page.
    """
    if not calib_result or not calib_result.get("xml"):
        return "nothing_to_adopt"
    try:
        deployed = await asyncio.to_thread(
            calib_solver.deploy, calib_result["xml"], CALIB_SESSION_DIR)
    except OSError as exc:
        logger.exception("Échec du déploiement de l'étalonnage")
        _calib_set_error("deploy_failed", str(exc))
        return "deploy_failed"
    calib_result["deployed"] = deployed
    _load_fusion_calibration()          # incrémente déjà fusion_rev
    await _depth_broadcast(_depth_state_message())
    await _calib_broadcast()
    return None


async def ws_calib(request):
    """Socket de l'assistant d'étalonnage.

    Comme `/ws/depth` : tout le monde entre comme onglet, et le `hello` d'un
    publisher l'en fait sortir. Le binaire ne va QUE des publishers vers les
    onglets abonnés — un onglet qui en enverrait est ignoré, sans quoi il
    pourrait injecter de fausses vignettes à tous les autres.
    """
    global calib_result

    ws = web.WebSocketResponse(max_msg_size=CALIB_MAX_MSG_SIZE, heartbeat=20)
    await ws.prepare(request)
    calib_viewers.add(ws)
    try:
        await ws.send_json(_calib_state_message())
    except Exception:
        logger.warning("Échec de l'envoi de l'instantané d'étalonnage")

    try:
        async for msg in ws:
            if msg.type == web.WSMsgType.BINARY:
                if ws not in calib_sources.values():
                    continue
                dead = set()
                for client in calib_watchers:
                    try:
                        await asyncio.wait_for(client.send_bytes(msg.data),
                                               CALIB_SEND_TIMEOUT_S)
                    except Exception:
                        dead.add(client)
                for client in dead:
                    calib_watchers.discard(client)
                    calib_viewers.discard(client)
                if dead:
                    await _calib_notify_watchers()
                continue

            if msg.type != web.WSMsgType.TEXT:
                continue
            try:
                data = msg.json()
            except ValueError:
                continue
            cmd = data.get("cmd")

            if cmd == "hello" and data.get("role") in CALIB_ROLES:
                role = data["role"]
                # ORDRE IMPORTANT, comme dans ws_depth : sortir des ensembles
                # d'onglets AVANT de devenir source, sinon le publisher
                # recevrait ses propres aperçus relayés.
                calib_viewers.discard(ws)
                calib_watchers.discard(ws)
                if calib_sources.get(role) not in (None, ws):
                    logger.warning("Second publisher %s annoncé — la caméra ne "
                                   "peut être détenue que par UN process", role)
                calib_sources[role] = ws
                calib_devices[role] = data.get("device")
                calib_boards[role] = data.get("board")
                calib_status[role] = "idle"
                logger.info("Publisher d'étalonnage %s annoncé (%s)", role,
                            (data.get("device") or {}).get("source", "?"))
                # Le publisher repart de zéro à chaque reconnexion : lui rendre
                # le décompte d'abonnés et, si une session court, le mode.
                await _calib_notify_watchers()
                if calib_session is not None:
                    await ws.send_json({"cmd": "calib_mode", "on": True,
                                        "session_id": calib_session["id"]})
                await _calib_broadcast()

            elif cmd == "calib_status" and ws in calib_sources.values():
                calib_status[data.get("role")] = data.get("status", "idle")
                if data.get("error"):
                    _calib_set_error(data["error"], data.get("detail"))
                await _calib_broadcast()

            elif cmd == "calib_pose" and ws in calib_sources.values():
                pending = _calib_pending
                if pending is None or pending["pose_id"] != data.get("pose_id"):
                    continue                    # pose périmée (délai dépassé)
                pending["replies"][data.get("role")] = data
                if len(pending["replies"]) >= len(CALIB_ROLES):
                    pending["event"].set()

            elif cmd == "calib_preview":
                before = len(calib_watchers)
                if data.get("on"):
                    calib_watchers.add(ws)
                else:
                    calib_watchers.discard(ws)
                if len(calib_watchers) != before:
                    await _calib_notify_watchers()

            elif cmd == "calib_start":
                failure = await _calib_start()
                if failure:
                    logger.warning("Session d'étalonnage refusée : %s", failure)
                await _calib_broadcast()

            elif cmd == "calib_load":
                failure = await _calib_load(data.get("session_id"))
                if failure:
                    logger.warning("Session d'étalonnage non rouverte : %s", failure)
                await _calib_broadcast()

            elif cmd == "calib_stop":
                await _calib_stop(keep=bool(data.get("keep", True)))
                await _calib_broadcast()

            elif cmd == "calib_capture":
                failure = await _calib_capture()
                if failure:
                    logger.info("Capture refusée : %s", failure)
                await _calib_broadcast()

            elif cmd == "calib_drop":
                _calib_drop(data.get("pose_id"))
                await _calib_broadcast()

            elif cmd == "calib_solve":
                await _calib_solve(force=bool(data.get("force")))

            elif cmd == "calib_adopt":
                await _calib_adopt()
    finally:
        calib_viewers.discard(ws)
        was_watching = ws in calib_watchers
        calib_watchers.discard(ws)
        lost = [role for role, sock in calib_sources.items() if sock is ws]
        for role in lost:
            calib_sources.pop(role, None)
            calib_status[role] = "idle"
            logger.warning("Publisher d'étalonnage %s déconnecté", role)
        if lost and calib_session is not None:
            # La session est GELÉE, pas effacée : les poses déjà capturées sont
            # sur le disque et valent leur pesant de gestes d'opérateur. On dit
            # ce qui manque, et la reconnexion du publisher permet de reprendre.
            _calib_set_error("publisher_lost", ", ".join(lost))
        if lost or was_watching:
            await _calib_broadcast()
    return ws


# --- Enregistrements ---------------------------------------------------------
#
# Tout le travail LOURD (capture, vérification) part en sous-process
# (`record_worker.py`) : ce process n'importe ni cv2 ni numpy et ne touche
# aucune caméra, y compris pendant un enregistrement. Voir la docstring du
# worker pour les trois raisons qui ont fait préférer un process à un thread.

# Lancé comme MODULE depuis ROOT : par son chemin, le dossier du worker
# deviendrait sys.path[0] et les paquets du dépôt seraient introuvables.
RECORDING_WORKER = "record_replay.record_worker"
RECORDING_DURATIONS = (15, 20, 30)
# Les tickets d'export sont à usage unique et de courte durée : ils existent
# pour qu'un navigateur puisse télécharger par simple navigation (donc en flux,
# sans charger des gigaoctets en mémoire) alors que l'en-tête `Authorization`
# n'y est pas transmissible.
RECORDING_TICKET_TTL_S = 300.0
recording_export_tickets = {}   # ticket -> (session_id, expiration monotone)

# Verdict de l'auto-test de débit, mémorisé par racine de stockage : sur un
# partage réseau il coûte ~2 s, et le débit d'un montage ne change pas entre
# deux captures.
_recording_selftest_done = set()


def _recording_estimates():
    return {
        str(seconds): recording_format.estimate_bytes(
            seconds, rgb=recording_format.NOMINAL_RGB,
            depth=recording_format.NOMINAL_DEPTH)
        for seconds in RECORDING_DURATIONS
    }


def _recording_status(admin=False):
    """Partie LÉGÈRE de l'état : aucun accès disque hors `disk_usage`.

    C'est elle, et elle seule, qui part à chaque tick de progression. La liste
    des sessions coûte un parcours complet de l'arborescence — sur un partage
    réseau, la diffuser des milliers de fois pendant un export figerait la
    boucle d'événements (et donc le broadcast gimbal et la signalisation WHEP).
    """
    publishers = {
        role: {k: v for k, v in state.items() if k != "ws"}
        for role, state in recording_publishers.items()
    }
    real_modes = {
        "recording_color": {"basler", "usb", "blaze"},
        "recording_depth": {"blaze"},
    }
    storage = recording_library.storage()
    reasons = []
    if recording_state.get("source") != "direct":
        reasons.append("replay_active")
    if calib_session is not None:
        reasons.append("calibration_in_progress")
    if storage.get("kind") == "unavailable":
        reasons.append("storage_unavailable")
    if not all(role in publishers and publishers[role].get("bootMode") in modes
               for role, modes in real_modes.items()):
        reasons.append("real_publishers_unavailable")
    if not admin:
        # Le chemin disque du serveur n'apprend rien d'utile à un spectateur.
        storage = {k: v for k, v in storage.items() if k != "path"}
    return {
        **recording_state,
        "adminConfigured": bool(RECORDING_ADMIN_TOKEN),
        "captureAvailable": not reasons,
        "captureUnavailableReason": reasons[0] if reasons else None,
        "maxSeconds": RECORDING_MAX_SECONDS,
        "durations": list(RECORDING_DURATIONS),
        "storage": storage,
        "publishers": publishers,
        "estimatedBytes": _recording_estimates(),
    }


async def _recording_full_state(admin=False):
    # `list()` fait un `stat` par fichier de chaque session : hors boucle.
    sessions = await asyncio.to_thread(recording_library.list)
    return {**_recording_status(admin), "sessions": sessions}


async def _recording_broadcast(sessions=False):
    """Diffuse l'état aux panneaux ouverts.

    `sessions=True` seulement quand la bibliothèque a CHANGÉ (capture terminée,
    import, renommage, suppression). Les ticks de progression passent par la
    charge légère.
    """
    if not recording_viewers:
        return
    admin_payload = None
    plain_payload = None
    dead = set()
    for ws, is_admin in list(recording_viewers.items()):
        if is_admin:
            if admin_payload is None:
                admin_payload = {"cmd": "recordings_state",
                                 **(await _recording_full_state(True) if sessions
                                    else _recording_status(True))}
            message = admin_payload
        else:
            if plain_payload is None:
                plain_payload = {"cmd": "recordings_state",
                                 **(await _recording_full_state(False) if sessions
                                    else _recording_status(False))}
            message = plain_payload
        try:
            await ws.send_json(message)
        except Exception:
            dead.add(ws)
    for ws in dead:
        recording_viewers.pop(ws, None)


def _recording_admin_ok(request):
    if not RECORDING_ADMIN_TOKEN:
        return False
    supplied = request.headers.get("Authorization", "")
    supplied = supplied[7:] if supplied.startswith("Bearer ") else ""
    return hmac.compare_digest(supplied.encode("utf-8"),
                               RECORDING_ADMIN_TOKEN.encode("utf-8"))


def _require_recording_admin(request):
    if not RECORDING_ADMIN_TOKEN:
        raise web.HTTPServiceUnavailable(
            text=json.dumps({"error": "recording_admin_not_configured"}),
            content_type="application/json")
    if not _recording_admin_ok(request):
        raise web.HTTPUnauthorized(
            text=json.dumps({"error": "invalid_recording_admin_token"}),
            content_type="application/json")


def _library_error(exc, status=400):
    return web.json_response({"error": str(exc)}, status=status)


class _Busy(Exception):
    """Une opération d'enregistrement est déjà en cours."""


class _OperationGuard:
    """Exclusion mutuelle des opérations d'enregistrement.

    Un drapeau, pas un `asyncio.Lock`. Tout tourne sur la même boucle : tester
    puis poser le drapeau SANS `await` intercalé est donc atomique, et c'est
    exactement la propriété recherchée. Un `Lock` inviterait à écrire
    `await acquire()`, ce qui ferait PATIENTER la deuxième requête pendant
    toute la capture au lieu de lui répondre 409 — et lancerait ensuite une
    seconde capture dont personne n'a voulu.
    """

    def __init__(self):
        self._busy = False

    def acquire(self):
        if self._busy:
            raise _Busy()
        self._busy = True

    def release(self):
        self._busy = False

    def locked(self):
        return self._busy


def _acquire_recording_lock():
    recording_operation_lock.acquire()


# Pas d'attente de `on_startup` : le garde ne dépend d'aucune boucle, et un
# `None` jusqu'au démarrage n'était qu'un piège de plus.
recording_operation_lock = _OperationGuard()


@contextlib.asynccontextmanager
async def _recording_operation(kind):
    """Verrou + état `operation` + diffusion, pour toute opération exclusive."""
    _acquire_recording_lock()
    recording_state.update({"operation": kind, "error": None, "progress": None})
    await _recording_broadcast()
    try:
        yield
    finally:
        recording_state.update({"operation": "idle", "progress": None})
        recording_operation_lock.release()
        await _recording_broadcast(sessions=True)


async def api_recordings(request):
    return web.json_response(await _recording_full_state(_recording_admin_ok(request)))


async def api_recording_detail(request):
    try:
        return web.json_response(
            await asyncio.to_thread(recording_library.get,
                                    request.match_info["session_id"]))
    except LibraryError as exc:
        return _library_error(exc)


async def api_recording_preview(request):
    try:
        return web.FileResponse(recording_library.preview(request.match_info["session_id"]))
    except LibraryError as exc:
        raise web.HTTPNotFound(text=str(exc))


async def _command_recording_publishers(action, session=None, timeout=12.0):
    global recording_command
    required = ("recording_color", "recording_depth")
    if any(role not in recording_publishers for role in required):
        raise RuntimeError("publishers RGB/ToF compatibles absents")
    seq = recording_command["seq"] + 1
    recording_command = {
        "seq": seq, "action": action, "session": session,
        "anchorMs": time.time() * 1000.0 if action == "replay" else None,
    }
    # Une erreur rapportée pour une commande ANTÉRIEURE ne doit pas condamner
    # celle-ci : sans cet effacement, le retour au direct après une capture en
    # échec échouait toujours, alors que le publisher se rétablit seul.
    for role in required:
        recording_publishers[role]["error"] = None
    target = {"suspend": "suspended", "replay": "replay", "direct": "direct"}[action]
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        states = [recording_publishers.get(role, {}) for role in required]
        # L'erreur n'est retenue que si elle concerne CETTE commande.
        error = next((state.get("error") for state in states
                      if state.get("error") and state.get("seq") == seq), None)
        if error:
            raise RuntimeError(error)
        if all(state.get("state") == target and state.get("seq") == seq for state in states):
            return
        await asyncio.sleep(0.05)
    raise RuntimeError("délai dépassé pendant la transition vers %s" % target)


async def _force_direct():
    """Ramène les deux pipelines au direct, en avalant l'échec.

    Utilisé sur les chemins de rattrapage : si une transition a laissé un
    publisher suspendu et l'autre en direct, il faut au moins ESSAYER de les
    réunir, et ne jamais masquer l'erreur d'origine par celle du rattrapage.
    """
    try:
        await _command_recording_publishers("direct")
        return True
    except Exception:
        logger.exception("Retour au direct impossible")
        return False


def _current_tof_params():
    nodes = (depth_tof or {}).get("nodes") or {}
    return {name: node.get("value") for name, node in nodes.items()
            if isinstance(node, dict) and "value" in node and node.get("writable", True)}


async def _restore_live_tof_params(params):
    if not params:
        return
    deadline = time.monotonic() + 5.0
    while depth_source is None and time.monotonic() < deadline:
        await asyncio.sleep(0.1)
    if depth_source is not None:
        await depth_source.send_json({"cmd": "depth_camera_set", "params": params})


async def _run_capture_worker(seconds, note, rgb_params, tof_params):
    """Pilote `record_worker.py capture` et rend l'identifiant de session.

    Le worker parle en lignes JSON sur stdout ; `stop` sur son stdin demande
    une fin propre. C'est aussi la fin du process qui GARANTIT que les caméras
    GigE Vision sont rendues, quoi qu'il arrive au worker.
    """
    root = str(recording_library._ensure())
    command = [sys.executable, "-m", RECORDING_WORKER, "capture",
               "--dir", root, "--seconds", str(seconds), "--note", note,
               "--rgb-params", json.dumps(rgb_params or {}),
               "--tof-params", json.dumps(tof_params or {})]
    if recording_library.storage().get("kind") == "network" and root not in _recording_selftest_done:
        command.append("--selftest")

    process = await asyncio.create_subprocess_exec(
        *command, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
        stderr=None, cwd=ROOT or None)
    session_id = None
    failure = None
    try:
        async def pump_stop():
            # `recording_stop_event` est posé par le handler HTTP ; le worker,
            # lui, n'écoute que son stdin.
            while not recording_stop_event.is_set():
                if process.returncode is not None:
                    return
                await asyncio.sleep(0.1)
            with contextlib.suppress(Exception):
                process.stdin.write(b"stop\n")
                await process.stdin.drain()

        stopper = asyncio.ensure_future(pump_stop())
        try:
            async for raw in process.stdout:
                try:
                    message = json.loads(raw.decode("utf-8", "replace"))
                except ValueError:
                    continue
                event = message.pop("event", None)
                if event == "progress":
                    recording_state["progress"] = message
                    await _recording_broadcast()
                elif event == "done":
                    session_id = message.get("sessionId")
                elif event == "error":
                    failure = message.get("message") or "échec de la capture"
        finally:
            stopper.cancel()
            with contextlib.suppress(Exception, asyncio.CancelledError):
                await stopper
    finally:
        if process.returncode is None:
            with contextlib.suppress(Exception):
                process.kill()
        await process.wait()
    if failure:
        raise RuntimeError(failure)
    if process.returncode != 0 or not session_id:
        raise RuntimeError("le worker de capture a échoué (code %s)" % process.returncode)
    _recording_selftest_done.add(root)
    return session_id


async def _capture_job(seconds, note):
    """Capture complète. Le verrou est déjà tenu par `api_recording_start`.

    Le `finally` rend la main au direct AVANT de relâcher le verrou : tant que
    les caméras ne sont pas revenues aux publishers, aucune autre opération ne
    doit pouvoir démarrer.
    """
    global recording_task
    tof_params = {}
    suspended = False
    recording_state.update({"operation": "preparing", "progress": None, "error": None})
    await _recording_broadcast()
    try:
        # Instantané AVANT la suspension : la déconnexion du DepthLink efface
        # volontairement `depth_tof` du serveur.
        rgb_params = dict(camera_command.get("params") or {})
        tof_params = _current_tof_params()
        await _command_recording_publishers("suspend")
        suspended = True
        recording_state["operation"] = "recording"
        await _recording_broadcast()
        session_id = await _run_capture_worker(seconds, note, rgb_params, tof_params)
        recording_state["operation"] = "verifying"
        await _recording_broadcast()
        await asyncio.to_thread(recording_library.verify, session_id)
    except Exception as exc:
        logger.exception("Échec de l'enregistrement")
        recording_state["error"] = str(exc)
    finally:
        if suspended and not await _force_direct():
            recording_state["error"] = (recording_state.get("error")
                                        or "retour au direct impossible")
        if tof_params:
            with contextlib.suppress(Exception):
                await _restore_live_tof_params(tof_params)
        recording_state.update({"operation": "idle", "progress": None})
        recording_stop_event.clear()
        recording_task = None
        recording_operation_lock.release()
        await _recording_broadcast(sessions=True)


async def api_recording_start(request):
    global recording_task
    _require_recording_admin(request)
    # Le corps est lu AVANT de toucher au verrou : un `await` entre le test et
    # la prise laisserait passer deux démarrages concurrents.
    try:
        body = await request.json()
    except ValueError:
        return web.json_response({"error": "invalid_json_body"}, status=400)
    try:
        seconds = float(body.get("durationSeconds", 20))
    except (TypeError, ValueError):
        return web.json_response({"error": "duration_must_be_a_number"}, status=400)
    if not (0 < seconds <= RECORDING_MAX_SECONDS):
        return web.json_response({"error": "duration_out_of_range"}, status=400)
    status = _recording_status(True)
    if not status["captureAvailable"]:
        return web.json_response({"error": status["captureUnavailableReason"]}, status=409)
    try:
        _acquire_recording_lock()
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    recording_stop_event.clear()
    recording_task = asyncio.ensure_future(_capture_job(seconds, str(body.get("note") or "")))
    return web.json_response({"ok": True}, status=202)


# Relance d'un publisher caméra depuis l'interface (panneau Image, avis
# profondeur) : exactement le geste de l'opérateur dans sa fenêtre tmux
# (launch_process.sh) -- Ctrl+C, que le process LIBÈRE la caméra proprement
# (une GigE coupée net reste réservée jusqu'à l'expiration de son heartbeat),
# puis Entrée au « [RGB stopped] Enter = relaunch ». Repli : respawn-window,
# qui tue la fenêtre et relance sa commande d'origine (la boucle complète).
PUBLISHER_WINDOWS = {"rgb": "RGB", "depth": "Depth"}
TMUX_SESSION = os.environ.get("RAYOPS_TMUX_SESSION", "rayops")
PUBLISHER_STOP_TIMEOUT_S = 8.0
PUBLISHER_START_TIMEOUT_S = 3.0
_publisher_restarting = set()


async def _tmux(*args):
    proc = await asyncio.create_subprocess_exec(
        "tmux", *args, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
    out, err = await proc.communicate()
    if proc.returncode != 0:
        raise RuntimeError(err.decode(errors="replace").strip() or f"tmux {args[0]} : code {proc.returncode}")
    return out.decode(errors="replace").strip()


async def _pane_running(target):
    # La boucle de launch_process.sh tourne dans un bash NON interactif : tmux
    # (#{pane_current_command}) n'y voit que « bash », même pendant que le
    # publisher tourne. Le bon signal : la boucle a-t-elle un process enfant ?
    # Oui pendant que le publisher tourne, non à l'invite « stopped ».
    pane_pid = await _tmux("display-message", "-p", "-t", target, "#{pane_pid}")
    proc = await asyncio.create_subprocess_exec(
        "pgrep", "-P", pane_pid, stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.DEVNULL)
    return await proc.wait() == 0


async def _wait_pane(target, running, timeout_s):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if await _pane_running(target) == running:
            return True
        await asyncio.sleep(0.2)
    return False


async def _restart_publisher(name):
    target = f"{TMUX_SESSION}:{PUBLISHER_WINDOWS[name]}"
    if await _pane_running(target):
        await _tmux("send-keys", "-t", target, "C-c")
        if not await _wait_pane(target, False, PUBLISHER_STOP_TIMEOUT_S):
            logger.warning("Publisher %s : pas arrêté par Ctrl+C en %.0f s -- fenêtre relancée", name,
                           PUBLISHER_STOP_TIMEOUT_S)
            await _tmux("respawn-window", "-k", "-t", target)
            return
    await _tmux("send-keys", "-t", target, "Enter")
    if not await _wait_pane(target, True, PUBLISHER_START_TIMEOUT_S):
        # Pas à l'invite de la boucle (Ctrl+D -> shell, fenêtre fermée...).
        logger.warning("Publisher %s : Entrée sans effet -- fenêtre relancée", name)
        await _tmux("respawn-window", "-k", "-t", target)


async def api_publisher_restart(request):
    name = request.match_info["name"]
    if name not in PUBLISHER_WINDOWS:
        return web.json_response({"error": "unknown_publisher"}, status=404)
    # Une capture Record a pris la main sur les caméras : la relance la casserait.
    if recording_task is not None and not recording_task.done():
        return web.json_response({"error": "recording_busy"}, status=409)
    if name in _publisher_restarting:
        return web.json_response({"error": "already_restarting"}, status=409)
    _publisher_restarting.add(name)
    try:
        logger.info("Publisher %s : relance demandée depuis l'interface", name)
        await _restart_publisher(name)
    except (OSError, RuntimeError) as e:
        # tmux absent, ou pile lancée hors launch_process.sh (pas de session).
        logger.warning("Publisher %s : relance impossible -- %s", name, e)
        return web.json_response({"error": "no_tmux_window", "detail": str(e)}, status=503)
    finally:
        _publisher_restarting.discard(name)
    return web.json_response({"ok": True})


# --- Réseau des caméras : quel adaptateur Ethernet porte quelle caméra ------
# L'IP de chaque caméra est fixe (camera_utils/camera_network.conf) ; seule
# l'interface se choisit ici. Voir cameras/camera_network.py.
_network_applying = False


async def api_network(request):
    try:
        return web.json_response(await camera_network.status())
    except (OSError, camera_network.NetworkError) as e:
        logger.warning("Réseau caméras : lecture impossible -- %s", e)
        return web.json_response({"error": getattr(e, "code", "network_unavailable"),
                                  "detail": str(e)}, status=503)


async def api_network_apply(request):
    global _network_applying
    try:
        body = await request.json()
    except ValueError:
        return web.json_response({"error": "invalid_json_body"}, status=400)
    role, iface = body.get("camera"), body.get("iface")
    if role not in camera_network.CAMERAS or not isinstance(iface, str):
        return web.json_response({"error": "invalid_request"}, status=400)
    # Changer de lien sous une capture Record la casserait, comme une relance.
    if recording_task is not None and not recording_task.done():
        return web.json_response({"error": "recording_busy"}, status=409)
    if _network_applying:
        return web.json_response({"error": "already_applying"}, status=409)
    _network_applying = True
    try:
        logger.info("Réseau caméras : %s -> %s demandé depuis l'interface", role, iface)
        changed, applied = await camera_network.apply(role, iface)
        # Le publisher d'une caméra qui change de lien a perdu sa caméra : il
        # ne la retrouve qu'en la rouvrant.
        for r in changed if applied else ():
            try:
                await _restart_publisher(camera_network.PUBLISHERS[r])
            except (OSError, RuntimeError) as e:
                logger.warning("Réseau caméras : relance de %s impossible -- %s", r, e)
    except camera_network.NetworkError as e:
        logger.warning("Réseau caméras : %s -> %s refusé -- %s", role, iface, e)
        status = 403 if e.code == "nm_permission" else 409 if e.code == "interface_in_use" else 500
        return web.json_response({"error": e.code, "detail": e.detail}, status=status)
    finally:
        _network_applying = False
    return web.json_response({"ok": True, "changed": changed, "applied": applied,
                              **await camera_network.status()})


async def api_recording_stop(request):
    _require_recording_admin(request)
    if recording_state["operation"] != "recording":
        return web.json_response({"error": "no_active_recording"}, status=409)
    recording_stop_event.set()
    return web.json_response({"ok": True}, status=202)


async def api_recording_rename(request):
    _require_recording_admin(request)
    try:
        body = await request.json()
    except ValueError:
        return web.json_response({"error": "invalid_json_body"}, status=400)
    try:
        result = await asyncio.to_thread(recording_library.rename,
                                         request.match_info["session_id"],
                                         body.get("note", ""))
    except LibraryError as exc:
        return _library_error(exc)
    await _recording_broadcast(sessions=True)
    return web.json_response(result)


async def api_recording_verify(request):
    _require_recording_admin(request)
    try:
        async with _recording_operation("verifying"):
            result = await asyncio.to_thread(recording_library.verify,
                                             request.match_info["session_id"])
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    except LibraryError as exc:
        return _library_error(exc)
    return web.json_response(result)


async def api_recording_delete(request):
    _require_recording_admin(request)
    session_id = request.match_info["session_id"]
    if recording_state.get("activeReplay") == session_id:
        return web.json_response({"error": "session_is_active"}, status=409)
    try:
        body = await request.json()
    except ValueError:
        return web.json_response({"error": "invalid_json_body"}, status=400)
    if body.get("confirm") != session_id:
        return web.json_response({"error": "confirmation_mismatch"}, status=400)
    try:
        async with _recording_operation("deleting"):
            await asyncio.to_thread(recording_library.delete, session_id)
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    except LibraryError as exc:
        return _library_error(exc)
    return web.json_response({"ok": True})


async def api_recording_replay(request):
    global recording_live_tof_params
    _require_recording_admin(request)
    session_id = request.match_info["session_id"]
    try:
        _acquire_recording_lock()
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    try:
        session = await asyncio.to_thread(recording_library.get, session_id)
        if not session["replayable"]:
            return web.json_response({"error": "session_not_replayable"}, status=409)
        recording_live_tof_params = _current_tof_params()
        try:
            await _command_recording_publishers("replay", session_id)
        except RuntimeError:
            # Un publisher a pu rester suspendu : ne jamais laisser le montage
            # à moitié basculé.
            await _force_direct()
            raise
        recording_state.update({"activeReplay": session_id, "source": "replay", "error": None})
        await _recording_broadcast()
        return web.json_response({"ok": True})
    except (LibraryError, RuntimeError) as exc:
        return _library_error(exc)
    finally:
        recording_operation_lock.release()


async def api_recording_direct(request):
    _require_recording_admin(request)
    try:
        _acquire_recording_lock()
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    try:
        await _command_recording_publishers("direct")
        await _restore_live_tof_params(recording_live_tof_params)
        recording_state.update({"activeReplay": None, "source": "direct", "error": None})
        await _recording_broadcast()
        return web.json_response({"ok": True})
    except RuntimeError as exc:
        return _library_error(exc)
    finally:
        recording_operation_lock.release()


def _broadcast_from_thread(loop):
    """Planifie une diffusion depuis un thread, SANS future orpheline.

    Sans la reprise de l'exception, un échec de diffusion finissait en
    « exception was never retrieved » au ramasse-miettes — un bruit qui masque
    les vraies pannes dans le journal.
    """
    future = asyncio.run_coroutine_threadsafe(_recording_broadcast(), loop)
    future.add_done_callback(lambda done: done.cancelled() or done.exception())


def _purge_export_tickets():
    now = time.monotonic()
    for ticket, (_, expires) in list(recording_export_tickets.items()):
        if expires <= now:
            recording_export_tickets.pop(ticket, None)


async def api_recording_export(request):
    """Prépare l'archive et rend un ticket de téléchargement à usage unique.

    Deux étapes plutôt qu'une : le navigateur télécharge ensuite par simple
    navigation, donc en FLUX vers le disque. Un `fetch` autorisé par en-tête
    obligerait à matérialiser un Blob de plusieurs gigaoctets dans l'onglet.
    """
    _require_recording_admin(request)
    session_id = request.match_info["session_id"]
    loop = asyncio.get_running_loop()
    last = 0.0

    def progress(done, total):
        # Borné à 4 Hz : sans cela, un export de 10 Go diffusait ~10 000 fois.
        nonlocal last
        now = time.monotonic()
        if now - last < 0.25 and done < total:
            return
        last = now
        loop.call_soon_threadsafe(recording_state.__setitem__, "progress",
                                  {"bytes": done, "totalBytes": total})
        _broadcast_from_thread(loop)

    try:
        async with _recording_operation("exporting"):
            await asyncio.to_thread(recording_library.export, session_id, progress)
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    except LibraryError as exc:
        return _library_error(exc)
    _purge_export_tickets()
    ticket = uuid.uuid4().hex
    recording_export_tickets[ticket] = (session_id,
                                        time.monotonic() + RECORDING_TICKET_TTL_S)
    return web.json_response({"url": "/api/recordings/download/" + ticket,
                              "expiresInSeconds": RECORDING_TICKET_TTL_S})


async def api_recording_download(request):
    _purge_export_tickets()
    entry = recording_export_tickets.pop(request.match_info["ticket"], None)
    if entry is None:
        raise web.HTTPNotFound(text=json.dumps({"error": "unknown_or_expired_ticket"}),
                               content_type="application/json")
    session_id = entry[0]
    try:
        # L'archive est déjà là : `export` rend le chemin sans rien recalculer.
        path = await asyncio.to_thread(recording_library.export, session_id)
    except LibraryError as exc:
        raise web.HTTPNotFound(text=str(exc))
    return web.FileResponse(path, headers={
        "Content-Disposition": 'attachment; filename="%s.zip"' % session_id,
        "Cache-Control": "private, no-store",
    })


async def api_recording_import(request):
    _require_recording_admin(request)
    declared = request.content_length
    if declared is not None and declared > MAX_IMPORT_BYTES:
        return web.json_response({"error": "archive_too_large"}, status=413)
    try:
        _acquire_recording_lock()
    except _Busy:
        return web.json_response({"error": "recording_operation_busy"}, status=409)
    upload = None
    try:
        upload = recording_library._ensure() / ".imports" / (uuid.uuid4().hex + ".zip.partial")
        recording_state.update({"operation": "importing", "error": None, "progress": None})
        await _recording_broadcast()
        received = 0
        last = 0.0
        with upload.open("wb") as handle:
            async for chunk in request.content.iter_chunked(RECORDING_CHUNK):
                received += len(chunk)
                if received > MAX_IMPORT_BYTES:
                    raise LibraryError("archive trop volumineuse")
                handle.write(chunk)
                # Même borne que l'export : la charge légère seulement, 4 Hz.
                now = time.monotonic()
                if now - last >= 0.25:
                    last = now
                    recording_state["progress"] = {"bytes": received, "totalBytes": declared}
                    await _recording_broadcast()
        result = await asyncio.to_thread(recording_library.import_zip, upload)
        return web.json_response(result, status=201)
    except LibraryError as exc:
        recording_state["error"] = str(exc)
        return _library_error(exc)
    finally:
        if upload is not None:
            upload.unlink(missing_ok=True)
        recording_state.update({"operation": "idle", "progress": None})
        recording_operation_lock.release()
        await _recording_broadcast(sessions=True)


async def ws_recordings(request):
    ws = web.WebSocketResponse(heartbeat=20)
    await ws.prepare(request)
    admin = _recording_admin_ok(request)
    recording_viewers[ws] = admin
    await ws.send_json({"cmd": "recordings_state", **await _recording_full_state(admin)})
    try:
        async for _ in ws:
            pass
    finally:
        recording_viewers.pop(ws, None)
    return ws


async def on_startup(app):
    global laser
    laser = LaserController(_make_laser_driver, LASER_BACKEND, aim=_aim_trace_point,
                            solve=_solve_turret_point)
    laser.start()
    app["gimbal_broadcast_task"] = asyncio.ensure_future(gimbal_broadcast_loop())
    if motors_enabled:
        # Référence du tilt (tour entier perdu au cycle d'alimentation) rétablie
        # dès le démarrage -- sinon au premier mouvement. Voir turret_send.TILT_ZERO_OFFSET.
        async def _check_tilt():
            try:
                await asyncio.get_event_loop().run_in_executor(None, ensure_tilt_reference)
            except Exception as e:
                logger.error("Référence tilt invalide au démarrage -- moteurs refusés : %s", e)
        asyncio.ensure_future(_check_tilt())


SHUTDOWN_TIMEOUT_S = float(os.environ.get("SERVER_SHUTDOWN_TIMEOUT_S", "3"))
# Filet de sécurité : délai au-delà duquel un arrêt est déclaré BLOQUÉ.
SHUTDOWN_FORCE_EXIT_S = SHUTDOWN_TIMEOUT_S + 5


def _force_exit_if_stuck(loop):
    """Arrêt bloqué (constaté 2026-10-05 : encore vivant des minutes après
    Ctrl+C, boucle asyncio en attente d'une coroutine inconnue). Écrit de quoi
    trouver le coupable -- piles des threads ET des tâches asyncio encore en
    vie -- puis sort de force : un serveur qui ne s'arrête pas garde le port et
    les caméras, et empêche tout redémarrage."""
    logger.error("Arrêt bloqué depuis %.0f s — piles puis sortie forcée", SHUTDOWN_FORCE_EXIT_S)
    faulthandler.dump_traceback(all_threads=True)
    try:
        # Lecture depuis un autre thread : pas sûre en général, acceptable ici
        # (la boucle est bloquée, et le process sort juste après).
        for task in asyncio.all_tasks(loop):
            if task.done():
                continue
            print(f"--- tâche asyncio en attente : {task.get_name()} {task.get_coro()!r}", file=sys.stderr)
            task.print_stack(file=sys.stderr)
    except Exception:
        logger.exception("Inventaire des tâches asyncio impossible")
    sys.stderr.flush()
    os._exit(1)


async def on_shutdown(app):
    watchdog = threading.Timer(SHUTDOWN_FORCE_EXIT_S, _force_exit_if_stuck, args=(asyncio.get_running_loop(),))
    watchdog.daemon = True
    watchdog.start()
    app["gimbal_broadcast_task"].cancel()
    if _autocal_proc is not None:
        _autocal_proc.terminate()   # sinon il tourne sans serveur jusqu'à son délai
    # Émission coupée et port fermé avant de rendre la main.
    await laser.shutdown()
    # Une capture en cours tient DEUX caméras GigE Vision via son worker :
    # la laisser derrière soi les rendrait inaccessibles au prochain démarrage.
    if recording_task is not None and not recording_task.done():
        recording_stop_event.set()
        recording_task.cancel()
        with contextlib.suppress(asyncio.CancelledError, Exception):
            await recording_task
    # Une mémorisation coalescée encore en attente serait perdue : l'écrire
    # tout de suite plutôt que de rendre la persistance dépendante du moment
    # où l'opérateur arrête le serveur.
    if _camera_save_task is not None and not _camera_save_task.done():
        _camera_save_task.cancel()
        _save_camera_settings()


def main():
    # Les imports sont écrits en flux; cette borne n'entraîne aucune mise en
    # mémoire mais évite le défaut aiohttp de 1 Mio.
    app = web.Application(client_max_size=MAX_IMPORT_BYTES)
    app.router.add_get("/", index)
    app.router.add_get("/time", get_time)
    app.router.add_get("/autocal/plots/{run}/{name}", api_autocal_plot)
    app.router.add_get("/ws/gimbal", ws_gimbal)
    app.router.add_get("/ws/depth", ws_depth)
    app.router.add_get("/ws/calib", ws_calib)
    app.router.add_get("/ws/recordings", ws_recordings)
    app.router.add_get("/api/recordings", api_recordings)
    app.router.add_post("/api/publishers/{name}/restart", api_publisher_restart)
    app.router.add_get("/api/network", api_network)
    app.router.add_post("/api/network", api_network_apply)
    app.router.add_post("/api/recordings/start", api_recording_start)
    app.router.add_post("/api/recordings/stop", api_recording_stop)
    app.router.add_post("/api/recordings/direct", api_recording_direct)
    app.router.add_post("/api/recordings/import", api_recording_import)
    app.router.add_get("/api/recordings/{session_id}", api_recording_detail)
    app.router.add_get("/api/recordings/{session_id}/preview", api_recording_preview)
    app.router.add_patch("/api/recordings/{session_id}", api_recording_rename)
    app.router.add_post("/api/recordings/{session_id}/verify", api_recording_verify)
    app.router.add_post("/api/recordings/{session_id}/replay", api_recording_replay)
    # `{session_id}` ne traverse pas les `/`, donc la route à deux segments
    # ci-dessous n'est pas capturée par `GET /api/recordings/{session_id}`.
    app.router.add_get("/api/recordings/download/{ticket}", api_recording_download)
    app.router.add_post("/api/recordings/{session_id}/export", api_recording_export)
    app.router.add_delete("/api/recordings/{session_id}", api_recording_delete)
    # Déclarée AVANT le montage statique : `add_static("/")` attraperait sinon
    # tout ce qui ressemble à un fichier.
    app.router.add_get("/fusion/replay/color.png", fusion_replay_image)
    app.router.add_route("*", "/mediamtx/{tail:.*}", mediamtx_whep_proxy)
    app.router.add_static("/", path=FRONTEND_DIST)
    app.on_startup.append(on_startup)
    app.on_shutdown.append(on_shutdown)
    logger.info("Écoute sur %s:%s (vidéo : relais WHEP MediaMTX)", HOST, PORT)
    # shutdown_timeout : aiohttp attend par défaut 60 s que TOUTES les
    # connexions se ferment avant de quitter -- or les websockets (publishers,
    # onglets) ne se ferment jamais d'elles-mêmes. Ctrl+C laissait donc le
    # serveur une minute sourd, port ouvert mais n'acceptant plus rien
    # (constaté 2026-10-05, pris pour un gel). Passé ce délai, aiohttp annule
    # les handlers encore ouverts : leurs `finally` s'exécutent normalement.
    web.run_app(app, host=HOST, port=PORT, shutdown_timeout=SHUTDOWN_TIMEOUT_S)

if __name__ == "__main__":
    main()

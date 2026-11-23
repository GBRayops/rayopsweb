"""Fabrique une session d'enregistrement FACTICE, sans aucune caméra.

`record_session.py` a besoin des deux caméras, et `replay_capture.py` a besoin
d'un `REPLAY_DIR`. Entre les deux il manquait une pièce : de quoi **remplir**
`REPLAY_DIR` sur un poste où le matériel n'est pas branché. Les sources
synthétiques existantes ne comblaient pas ce trou — celles de
`test_sensor_recording.py` vivent dans les tests et écrivent dans un répertoire
temporaire, et `sensor_recording.selftest()` **supprime** ses fichiers
(`_cleanup()`), puisqu'il mesure un débit et ne produit pas un enregistrement.

## Pourquoi le plan de la mire et pas du bruit

La session produite ici est **géométriquement vraie**, et c'est tout l'intérêt :
la profondeur vient de `depth_replay.FixtureRangeCapture` (le plan de la mire,
dont `solvePnP` donne la pose exacte dans le repère blaze), et la piste couleur
est le `color_<paire>.png` de **la même paire**. Conséquence : au rejeu, le
nuage projeté dans l'image couleur **doit** retomber sur la mire photographiée.
La maquette n'est donc pas seulement « quelque chose bouge à l'écran » — elle
reste un critère de recalage vérifiable à l'œil, comme
`DEPTH_BACKEND=fixture`, mais à travers le pipeline d'enregistrement complet
(manifeste, index, FFV1, CRC, phase inter-capteurs, panneaux caméra).

Ce qu'elle ne prouve pas, et qu'aucun synthétique ne prouvera : le vrai bruit
ToF, la vraie structure des pixels invalides, les modes d'échec du suivi. Voir
le tableau de `CALIBRATION.md` §5.1.

## La scène est IMMOBILE, délibérément

Faire bouger la couleur sans bouger la profondeur détruirait la seule propriété
qui rend cette session utile ; bouger les deux demanderait de re-résoudre la
pose à chaque frame. Le seul contenu variable est un bandeau d'horodatage brûlé
dans la bande basse de l'image (`FAKE_BANNER=0` pour l'enlever) : il suffit à
voir que le flux est vivant et à donner du grain à la gigue mesurée, sans
toucher un pixel de la mire.

## Cadence à l'horloge MURALE, pas par appel

`FixtureRangeCapture.read_range()` incrémente son `seq` à **chaque appel** —
correct pour son usage (sa scène est fixe, et `DepthLink` ne réémet pas une
frame déjà vue), faux ici : la boucle de `record_session` sonde à 60 Hz et
écrirait donc 60 frames/s sur un capteur à 20 Hz, avec un `fps_measured`
mensonger. Les deux sources de ce module dérivent leur `seq` de
`(now - t0) × fps`, ce qui reproduit le comportement du matériel — y compris
« la même frame rendue deux fois quand l'appelant va plus vite que le capteur ».

Dépend de cv2 et numpy, comme les autres outils hors ligne. N'importe **pas**
`basler_camera` / `blaze_camera` : ces deux modules font
`from pypylon import pylon` au niveau module, et le poste que ce script doit
servir est justement celui sans SDK Basler.

Usage :

    python fake_session.py                       # ~6 s dans recordings/fake_…
    FAKE_SECONDS=20 FAKE_PAIR=3 python fake_session.py

puis, dans deux terminaux (les commandes exactes sont imprimées à la fin) :

    DEPTH_BACKEND=recording REPLAY_DIR=<session> python depth_publisher.py
    WEBRTC_CAMERA_BACKEND=replay REPLAY_DIR=<session> python mediamtx_publisher.py
"""
import copy
import logging
import os
import shutil
import sys
import time

import numpy as np
import cv2

from record_replay import depth_replay
from calib import fusion_calibration
import record_session
from record_replay import sensor_recording as sr
import verify_recording

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("fake_session")

ROOT = os.path.dirname(os.path.abspath(__file__))

FAKE_DIR = os.environ.get("FAKE_DIR", record_session.RECORD_DIR)
# 6 s : de quoi voir la boucle se refermer sans attendre, là où les 20 s de
# `record_session` visent du mouvement réel qu'il n'y a pas ici.
FAKE_SECONDS = float(os.environ.get("FAKE_SECONDS", "6"))
# Même variable que le rejeu fixture quand elle est posée : demander la paire 3
# à l'un et la paire 0 à l'autre n'aurait aucun sens.
FAKE_PAIR = int(os.environ.get("FAKE_PAIR",
                               os.environ.get("FUSION_REPLAY_PAIR", "0")))
FAKE_RGB_FPS = float(os.environ.get("FAKE_RGB_FPS", record_session.NOMINAL_RGB[2]))
FAKE_DEPTH_FPS = float(os.environ.get("FAKE_DEPTH_FPS", record_session.NOMINAL_DEPTH[2]))
FAKE_RGB_CODEC = os.environ.get("FAKE_RGB_CODEC", "auto")
FAKE_BANNER = os.environ.get("FAKE_BANNER", "1") not in ("0", "false", "")
FAKE_NOTE = os.environ.get(
    "FAKE_NOTE", "SESSION FACTICE — plan de la mire reconstruit par solvePnP, "
                 "aucune caméra")
FIXTURE_DIR = depth_replay.FIXTURE_DIR

BANNER_H = 30

# --- Rapports de capacités ---------------------------------------------------
#
# Miroir des tables de nœuds des vraies classes, RECOPIÉ et non importé (voir la
# docstring : `basler_camera` et `blaze_camera` tirent pypylon à l'import). Sans
# ces rapports, `_dump_state` n'écrit pas de `state_<capteur>.json` et le rejeu
# affiche des panneaux muets — or « comme si on avait le matériel » inclut les
# panneaux. `test_sensor_recording.TestFakeSession` compare ces jeux de clés aux
# vrais dès que pypylon est importable, pour que la copie ne dérive pas en
# silence.

_TOF_NODES = {
    "operating_mode": {"name": "OperatingMode", "type": "enum", "value": "ShortRange",
                       "options": ["ShortRange", "LongRange"]},
    "exposure_time": {"name": "ExposureTime", "type": "float", "value": 1000.0,
                      "min": 250.0, "max": 1000.0, "unit": "us"},
    "confidence_threshold": {"name": "ConfidenceThreshold", "type": "int",
                             "value": 2048, "min": 0, "max": 65535},
    "depth_min": {"name": "DepthMin", "type": "int", "value": 0,
                  "min": 0, "max": 10000, "unit": "mm"},
    "depth_max": {"name": "DepthMax", "type": "int", "value": 10000,
                  "min": 0, "max": 10000, "unit": "mm"},
    "outlier_removal": {"name": "OutlierRemoval", "type": "bool", "value": True},
    "spatial_filter": {"name": "SpatialFilter", "type": "bool", "value": True},
    "temporal_filter": {"name": "TemporalFilter", "type": "bool", "value": True},
    "ambiguity_filter": {"name": "AmbiguityFilter", "type": "bool", "value": False},
}

_AUTO_OPTIONS = ["Off", "Once", "Continuous"]

# `max` d'exposition = le plafond imposé par la cadence (1/fps), avec la borne
# matérielle conservée dans `hw_max` et `clamped: true` — exactement ce que fait
# `BaslerCameraCapture._describe_node`, sans quoi le panneau n'aurait pas son
# bouton « étendre » à exercer.
_RGB_NODES = {
    "exposure_auto": {"name": "ExposureAuto", "type": "enum", "value": "Off",
                      "options": list(_AUTO_OPTIONS)},
    "exposure_time": {"name": "ExposureTime", "type": "float", "value": 8000.0,
                      "min": 20.0, "max": None, "hw_max": 1000000.0,
                      "clamped": True, "unit": "us"},
    "exposure_upper": {"name": "AutoExposureTimeUpperLimit", "type": "float",
                       "value": 20000.0, "min": 20.0, "max": None,
                       "hw_max": 1000000.0, "clamped": True, "unit": "us"},
    "auto_target": {"name": "AutoTargetBrightness", "type": "float", "value": 0.3,
                    "min": 0.0, "max": 1.0},
    "gain_auto": {"name": "GainAuto", "type": "enum", "value": "Off",
                  "options": list(_AUTO_OPTIONS)},
    "gain": {"name": "Gain", "type": "float", "value": 2.0, "min": 0.0,
             "max": 24.0, "unit": "dB"},
    "wb_auto": {"name": "BalanceWhiteAuto", "type": "enum", "value": "Off",
                "options": list(_AUTO_OPTIONS)},
    "wb_red": {"name": "BalanceRatio[Red]", "type": "float", "value": 1.42,
               "min": 0.0, "max": 15.9},
    "wb_green": {"name": "BalanceRatio[Green]", "type": "float", "value": 1.0,
                 "min": 0.0, "max": 15.9},
    "wb_blue": {"name": "BalanceRatio[Blue]", "type": "float", "value": 1.98,
                "min": 0.0, "max": 15.9},
    # Pas de `name` : le vrai nœud n'existe pas côté GenICam, c'est un réglage
    # de `basler_camera.py` lui-même.
    "exposure_extend": {"type": "bool", "value": False},
}


def _nodes(table, exposure_cap_us=None):
    """Table de nœuds → rapport, `available`/`writable` posés à vrai."""
    out = {}
    for key, spec in table.items():
        info = {"available": True, "writable": True}
        info.update(copy.deepcopy(spec))
        if info.get("max") is None and exposure_cap_us is not None:
            info["max"] = float(exposure_cap_us)
        out[key] = info
    return out


class _Paced:
    """Numéro de séquence dérivé de l'horloge murale (voir la docstring)."""

    def __init__(self, fps, clock=time.time):
        self._fps = float(fps)
        self._clock = clock
        # Posé à la PREMIÈRE lecture, pas à la construction : entre les deux il
        # y a le `solvePnP` de la fixture et le démarrage d'ffmpeg, soit
        # quelques centaines de millisecondes qui feraient commencer
        # l'enregistrement à `seq` déjà avancé — un enregistrement qui
        # annoncerait des frames « vues par le capteur » que personne n'a
        # jamais demandées.
        self._t0 = None

    def _tick(self):
        if self._t0 is None:
            self._t0 = self._clock()
        return int((self._clock() - self._t0) * self._fps) + 1


class FakePlaneRangeSource(_Paced):
    """Contrat de `BlazeCameraCapture` que `record_session.record` consomme :
    `read_range()` + `.intrinsics`, plus `describe()`/`apply()` pour le panneau."""

    def __init__(self, fixture_dir=FIXTURE_DIR, pair=FAKE_PAIR, backdrop_mm=None,
                 fps=FAKE_DEPTH_FPS, clock=time.time):
        _Paced.__init__(self, fps, clock)
        self._fixture = depth_replay.FixtureRangeCapture(fixture_dir, pair, backdrop_mm)
        self.intrinsics = dict(self._fixture.intrinsics)
        # `FixtureRangeCapture` annonce « (rejeu) » et la cadence de SON
        # publisher. Ici c'est un enregistrement : le suffixe est ajouté par
        # `replay_capture` au moment du rejeu, et la cadence est la nôtre.
        self.intrinsics["model"] = "blaze-101"
        self.intrinsics["fps"] = float(fps)
        self._nodes = _nodes(_TOF_NODES)
        self.param_rev = 0

    def read_range(self):
        # La carte est le MÊME tableau à chaque appel, sans copie : personne ne
        # la mute (contrairement à la piste couleur, qui se redessine), et le
        # thread d'écriture de `_Track` ne fait que la lire.
        _, raw, _ = self._fixture.read_range()
        return self._tick(), raw, self._clock() * 1000.0

    def describe(self):
        return {"nodes": copy.deepcopy(self._nodes), "errors": {}, "rev": self.param_rev}

    def apply(self, params):
        """Liste blanche identique à la vraie : les clés inconnues sont ignorées.
        Aucun effet sur les pixels — la valeur rapportée change, c'est tout."""
        changed = {k: v for k, v in (params or {}).items() if k in self._nodes}
        if not changed:
            return
        for key, value in changed.items():
            self._nodes[key]["value"] = value
        self.param_rev += 1

    def release(self):
        self._fixture.release()


class FakeColorSource(_Paced):
    """Contrat de `BaslerCameraCapture` : `read()` / `read_latest()` /
    `width` / `height`, plus `describe()` / `apply_params()`.

    La géométrie est celle **native** du PNG et n'est jamais redimensionnée :
    les intrinsèques couleur de l'étalonnage sont exprimées pour cette
    résolution, et un `cv2.resize` ferait un flux joli et faux.
    """

    def __init__(self, fixture_dir=FIXTURE_DIR, pair=FAKE_PAIR, fps=FAKE_RGB_FPS,
                 banner=FAKE_BANNER, clock=time.time):
        _Paced.__init__(self, fps, clock)
        path = os.path.join(fixture_dir, "color_%d.png" % pair)
        # IMREAD_COLOR : les `color_N.png` versionnées sont en niveaux de gris,
        # or tout l'aval (FFV1 en bgr24, ffmpeg, le HUD) attend trois canaux.
        image = cv2.imread(path, cv2.IMREAD_COLOR)
        if image is None:
            raise SystemExit(
                "Image couleur absente ou illisible : %s — choisir une autre "
                "paire via FAKE_PAIR." % path)
        self._base = np.ascontiguousarray(image)
        self.height, self.width = self._base.shape[:2]
        self.fps = float(fps)
        self._banner = bool(banner)
        self._cached = None
        self._cached_seq = -1

        serial, expected = _color_identity()
        if expected and (self.width, self.height) != expected:
            # Avertissement et non refus : l'étalonnage reste utilisable pour
            # tout le reste, mais le recalage annoncera `size_mismatch` et il
            # vaut mieux le savoir maintenant qu'au HUD.
            logger.warning(
                "%s fait %dx%d alors que l'étalonnage annonce %dx%d — le rejeu "
                "signalera `size_mismatch`.", os.path.basename(path),
                self.width, self.height, expected[0], expected[1])
        self._serial = serial
        self._nodes = _nodes(_RGB_NODES, exposure_cap_us=1e6 / max(self.fps, 1.0))
        self.param_rev = 0

    # --- lecture ------------------------------------------------------------

    def _render(self, seq):
        if seq != self._cached_seq:
            frame = self._base.copy()          # une frame neuve par `seq` : le
            if self._banner:                   # thread d'écriture garde la
                self._draw_banner(frame, seq)  # précédente sous la main
            self._cached = frame
            self._cached_seq = seq
        return self._cached

    def _draw_banner(self, frame, seq):
        y0 = self.height - BANNER_H
        frame[y0:, :] = 0
        text = "FACTICE  seq=%d  t=%.2fs" % (seq, (seq - 1) / self.fps)
        cv2.putText(frame, text, (8, self.height - 9), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (255, 255, 255), 1, cv2.LINE_AA)
        # Curseur qui balaie la largeur : visible même sur une capture d'écran
        # figée, là où un texte demande de lire.
        x = int((seq % max(int(self.fps), 1)) / max(self.fps, 1.0) * (self.width - 40))
        cv2.rectangle(frame, (x, y0 + 2), (x + 40, y0 + 6), (255, 255, 255), -1)

    def read_latest(self):
        """`(compteur, frame)` — c'est ce que `record_session.rgb_poller`
        préfère, et ce qui lui permet de ne pas écrire de doublon."""
        seq = self._tick()
        return seq, self._render(seq)

    def read(self):
        return True, self._render(self._tick())

    # --- panneau ------------------------------------------------------------

    def describe(self):
        return {"device": self._device(), "nodes": copy.deepcopy(self._nodes)}

    def _device(self):
        return {
            "model": "acA1300-75gc",
            "serial": self._serial,
            "vendor": "Basler",
            "firmware": "(factice)",
            "width": self.width,
            "height": self.height,
            # Pleine trame, décalage nul : sans ces quatre champs le recalage
            # ne peut pas distinguer un flux pleine trame d'une ROI recadrée et
            # doit refuser de projeter (CALIBRATION.md). Une maquette qui les
            # omettrait n'afficherait aucun nuage.
            "offset_x": 0,
            "offset_y": 0,
            "sensor_width": self.width,
            "sensor_height": self.height,
            "pixel_format": "BGR8",
            "fps_requested": self.fps,
            "fps_resulting": self.fps,
            "fps_measured": self.fps,
            "packet_size": record_session.BASLER_PACKET_SIZE,
            "temperature_c": 42.0,
            "exposure_cap_us": 1e6 / max(self.fps, 1.0),
        }

    def apply_params(self, params, reset=False):
        changed = {k: v for k, v in (params or {}).items() if k in self._nodes}
        if not changed:
            return
        for key, value in changed.items():
            self._nodes[key]["value"] = value
        self.param_rev += 1

    def release(self):
        pass


def _color_identity():
    """`(serial couleur, (largeur, hauteur) attendues)` d'après l'étalonnage EN
    VIGUEUR — le même que `record_session._copy_calibration` copiera.

    Lu là plutôt qu'écrit en dur : le numéro de série est ce que `server.py`
    recoupe pour décider `color_serial_mismatch`, et le figer dans ce script en
    ferait un mensonge au premier ré-étalonnage.
    """
    path, source, _ = fusion_calibration.discover_path(
        os.environ.get("FUSION_CALIB_FILE"), os.environ.get("FUSION_CALIB_DIR"),
        record_session.BLAZE_SERIAL)
    if not path:
        logger.warning("Aucun étalonnage trouvé (source=%s) — identité couleur "
                       "inconnue, la fusion sera indisponible au rejeu", source)
        return None, None
    try:
        nodes = fusion_calibration.parse_filestorage(path)
    except Exception:
        logger.exception("Étalonnage illisible : %s", path)
        return None, None
    width, height = nodes.get("colorImageWidth"), nodes.get("colorImageHeight")
    expected = (int(width), int(height)) if width and height else None
    serial = nodes.get("colorDeviceId")
    return (str(serial) if serial else None), expected


def _pick_codec(fps, width, height, seconds):
    """`ffv1` si un ffmpeg existe, `raw` sinon — que le rejeu sait relire par
    memmap (`RecordedVideoCapture._random_access`), donc sans ffmpeg de bout en
    bout. Le repli coûte cher en octets : on le dit avec le chiffre."""
    if FAKE_RGB_CODEC != "auto":
        return FAKE_RGB_CODEC
    binary = sr.resolve_ffmpeg()
    # `shutil.which` et non `os.path.exists` : sur un nom nu, `Popen` cherche
    # dans le PATH et **pas** dans le répertoire courant. Un `./ffmpeg` traîné à
    # la racine du dépôt passait donc ce test avant de faire échouer l'écriture
    # — d'où la seconde branche, réservée aux chemins explicites.
    if shutil.which(binary) or (os.sep in binary and os.path.exists(binary)):
        return "ffv1"
    raw_bytes = width * height * 3 * fps * seconds
    logger.warning(
        "Aucun ffmpeg trouvé (%s) — repli sur le codec `raw` : %.2f Go pour "
        "%.0f s. Réduire avec FAKE_SECONDS ou FAKE_RGB_FPS=10, ou poser "
        "MEDIAMTX_FFMPEG_BIN=./ffmpeg (le binaire livré à la racine) pour du "
        "FFV1.", binary, raw_bytes / 1e9, seconds)
    return "raw"


def _print_replay_commands(out_dir):
    rel = os.path.relpath(out_dir, ROOT)
    if rel.startswith(".."):                   # session hors du dépôt
        rel = os.path.abspath(out_dir)
    logger.info("")
    logger.info("Rejeu — trois terminaux, aucune caméra :")
    logger.info("  1)  python server.py")
    logger.info("  2)  DEPTH_BACKEND=recording REPLAY_DIR=%s "
                "REPLAY_ACCEPT_PARAMS=1 python depth_publisher.py", rel)
    logger.info("  3)  WEBRTC_CAMERA_BACKEND=replay REPLAY_DIR=%s "
                "REPLAY_ACCEPT_PARAMS=1 python mediamtx_publisher.py", rel)
    logger.info("Le nuage doit retomber sur la mire de color_%d.png, et "
                "`fusion.status` valoir `ok`.", FAKE_PAIR)


def build(out_dir, seconds=FAKE_SECONDS, pair=FAKE_PAIR, preview=True,
          rgb_codec=None):
    """Écrit une session factice dans `out_dir` et rend son manifeste.

    Séparé de `main()` pour que le test puisse produire une session courte sans
    passer par l'environnement ni par la vérification d'espace disque, et pour
    qu'il puisse imposer `rgb_codec="raw"` — l'aller-retour FFV1 est déjà
    couvert par `TestRoundTrip`, et l'exiger ici rendrait la suite dépendante
    d'un ffmpeg installé.
    """
    depth = FakePlaneRangeSource(pair=pair)
    rgb = FakeColorSource(pair=pair)
    try:
        return record_session.record(
            {"rgb": rgb, "depth": depth},
            out_dir, seconds=seconds, note=FAKE_NOTE,
            rgb_codec=rgb_codec or _pick_codec(rgb.fps, rgb.width, rgb.height,
                                               seconds),
            rgb_fps=rgb.fps, preview=preview,
            # Le manifeste doit DIRE qu'il est factice : dans six mois, un
            # répertoire d'enregistrements ne doit pas laisser confondre cette
            # session avec une vraie capture.
            extras={"fake": {
                "generator": "fake_session.py",
                "pair": int(pair),
                "scene": "plan de la mire, pose exacte par solvePnP",
                "not_proven": "aucun bruit ToF réel, aucun mouvement, "
                              "aucun mode d'échec de capteur",
            }})
    finally:
        rgb.release()
        depth.release()


def main():
    logger.info("Session FACTICE — aucune caméra, paire %d de %s",
                FAKE_PAIR, os.path.relpath(FIXTURE_DIR, ROOT))
    out_dir = os.path.join(FAKE_DIR, "fake_%d_%s"
                           % (FAKE_PAIR, time.strftime("%Y%m%d_%H%M%S")))
    codec = _pick_codec(FAKE_RGB_FPS, *record_session.NOMINAL_RGB[:2],
                        seconds=FAKE_SECONDS)
    record_session._check_disk(FAKE_DIR, sr.estimate_bytes(
        FAKE_SECONDS,
        rgb=(record_session.NOMINAL_RGB[0], record_session.NOMINAL_RGB[1], FAKE_RGB_FPS),
        depth=(record_session.NOMINAL_DEPTH[0], record_session.NOMINAL_DEPTH[1],
               FAKE_DEPTH_FPS),
        rgb_ratio=1.0 if codec == "raw" else 2.2))

    build(out_dir)
    report = verify_recording.verify(out_dir)
    _print_replay_commands(out_dir)
    return 1 if report.errors else 0


if __name__ == "__main__":
    sys.exit(main())

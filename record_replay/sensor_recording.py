"""Format d'enregistrement des capteurs : DÉFINITION UNIQUE, partagée.

Ce module est importé par `record_session.py` (écriture), `replay_capture.py`
(lecture au rejeu) et `verify_recording.py` (vérification). C'est délibéré :
tant qu'il n'existe qu'une seule description du format, une dérive entre
l'écrivain et le lecteur est structurellement impossible. Même argument que
celui qui rend `camera_utils/ColorAndDepthFusion/plane_depth.py` fiable — il
est partagé entre `depth_replay.py` et `verify_fusion.py`, donc le générateur
est validé par ses deux usages.

## Pourquoi la profondeur n'est PAS compressée

`Scan3dCoordinateScale = 0.15259` (voir `blaze_camera.py`) : **un LSB vaut
0,15 mm**. Aucun schéma avec perte ne mérite ce risque. Au-delà de ça, le brut
permet `numpy.memmap` — accès O(1) à n'importe quelle frame, décodage nul — et
c'est ce qui rend le bouclage et le positionnement gratuits au rejeu.
640×480×2 = 614 400 o/frame, soit 12,3 Mo/s à 20 Hz.

## Pourquoi le RGB EST compressé, mais sans perte

1280×1024×3 = 3 932 160 o/frame, soit **118 Mo/s à 30 fps**. FFV1 (`-g 1`,
tout-intra) rend 2 à 2,5× sur de l'imagerie réelle → ~54 Mo/s, et l'écriture se
fait en `bgr0` — du BGR 8 bits plus un octet de bourrage, donc aucun
sous-échantillonnage, aucune quantification, aller-retour exact depuis `bgr24`
(voir `RGB_PIX_FMT`, et le piège qu'il documente). Le sans-perte est requis
parce qu'une régression de suivi doit être déterministe — un ré-encodage avec
perte changerait la sortie du tracker. Le tout-intra rend en prime un fichier
tronqué exploitable et le positionnement exact.

Le décodage passe par un sous-processus `ffmpeg`, PAS par `cv2.VideoCapture` :
le support FFV1 du FFmpeg embarqué dans un wheel `opencv-python` donné n'est
pas quelque chose sur quoi parier, et le sous-processus réutilise le binaire
que le dépôt utilise déjà pour publier.

## L'index, et pourquoi il n'a pas de compteur de frames

Le nombre de frames se DÉDUIT de la taille du fichier (`(taille - 8) // 32`),
recoupé avec la taille du fichier de données. Un enregistreur tué par Ctrl-C,
un disque plein ou une coupure de courant laissent donc un enregistrement
**valide et rejouable**. Stocker un compteur ferait du seul champ écrit en
dernier le champ critique — exactement le champ qu'une interruption perd.

`t_wall_ms` est `time.time() * 1000.0`, la **même horloge et la même base** que
`BlazeCameraCapture._latest_range_ts_ms`, `latency_overlay.draw_timestamp` et
l'endpoint `/time` de `server.py`. Les index des deux capteurs sont dans cette
unique horloge, et **c'est tout le mécanisme de corrélation inter-capteurs** :
aucun câblage de déclencheur, aucune hypothèse sur des cadences égales ou des
longueurs égales.

`crc32` est calculé sur les octets tels que remis à l'écrivain (donc AVANT
l'encodage FFV1 pour le RGB). C'est le champ le plus précieux du format : il
transforme « FFV1 est sans perte » d'une affirmation en un fait vérifiable
frame par frame, sur place, avant que le matériel ne reparte.
"""
import json
import logging
import os
import struct
import subprocess
import time
import zlib

import numpy as np

# Réexportés depuis le jumeau stdlib : `server.py` a besoin du format et de
# l'estimation sans tirer numpy, et il ne doit pas exister deux définitions.
from record_replay.recording_format import (  # noqa: F401
    FORMAT_ID, MANIFEST_NAME, estimate_bytes,
)

logger = logging.getLogger("sensor_recording")

# --- Index ------------------------------------------------------------------
INDEX_MAGIC = b"RIDX"
INDEX_VERSION = 1
INDEX_HEADER_FMT = "<4sHH"                       # magic, version, record_size
INDEX_HEADER_SIZE = struct.calcsize(INDEX_HEADER_FMT)
INDEX_FMT = "<IdQIII"                            # voir INDEX_DTYPE (miroir)
INDEX_SIZE = struct.calcsize(INDEX_FMT)
assert INDEX_HEADER_SIZE == 8, INDEX_HEADER_SIZE
assert INDEX_SIZE == 32, INDEX_SIZE

# Miroir numpy de INDEX_FMT, pour lire l'index en memmap plutôt qu'en
# `struct.unpack` par enregistrement : `frame_at()` fait un `searchsorted` sur
# la colonne des horodatages, ce qui exige une vue tabulaire.
INDEX_DTYPE = np.dtype([
    ("seq", "<u4"), ("t_wall_ms", "<f8"), ("offset", "<u8"),
    ("nbytes", "<u4"), ("flags", "<u4"), ("crc32", "<u4"),
])
assert INDEX_DTYPE.itemsize == INDEX_SIZE, INDEX_DTYPE.itemsize

FLAG_GAP_BEFORE = 1 << 0        # frame vue côté capteur mais non capturée avant celle-ci
FLAG_SETTINGS_CHANGED = 1 << 1  # un réglage a été appliqué à cette frame

# Format de pixel demandé à FFV1 pour le RGB.
#
# ⚠️ PAS `gbrp` : l'encodeur ffv1 n'accepte le planaire GBR qu'à partir de
# 9 bits (`gbrp9le`, `gbrp10le`, …) — le 8 bits n'est PAS dans sa liste. Demander
# `gbrp` ne provoque pas d'erreur : ffmpeg substitue en silence un format
# supporté (il a choisi `bgr0`, vérifié par ffprobe) et l'avertissement est
# invisible sous `-loglevel error`. L'aller-retour restait bit-exact, mais par
# CHANCE et non par garantie — un ffmpeg d'une autre version ou d'une autre
# architecture pourrait tomber sur `yuv444p`, dont la conversion depuis du RGB
# arrondit.
#
# `bgr0` est donc demandé explicitement : c'est du BGR 8 bits avec un octet de
# bourrage, présent dans la liste de l'encodeur, et la conversion depuis
# `bgr24` est exacte. Le bourrage constant ne coûte quasi rien après
# compression.
RGB_PIX_FMT = "bgr0"
# Formats dans lesquels un aller-retour depuis `bgr24` est exact. Sert au test
# qui vérifie qu'aucune substitution silencieuse n'a eu lieu — sur une autre
# version d'ffmpeg, l'échec doit dire « format substitué » et pas seulement
# « les pixels diffèrent ».
LOSSLESS_RGB_PIX_FMTS = ("bgr0", "bgra", "gbrp", "rgb0", "abgr", "0bgr")

NO_CRC = 0                      # `crc=False` : 0 signifie « non calculé », pas « nul »


def resolve_ffmpeg():
    """Binaire ffmpeg à utiliser.

    `mediamtx_publisher.py` a pour défaut `./mediamtx_test/ffmpeg`, un chemin
    relatif propre au déploiement Jetson. Sur un poste de développement le
    binaire est sur le PATH, et l'enregistrement/rejeu doit y fonctionner sans
    configuration : on ne retient donc le chemin de l'environnement que s'il
    existe vraiment.
    """
    configured = os.environ.get("MEDIAMTX_FFMPEG_BIN")
    if configured and os.path.exists(configured):
        return configured
    return "ffmpeg"


def _crc(buf, enabled):
    return zlib.crc32(buf) & 0xFFFFFFFF if enabled else NO_CRC


# --- Écriture ---------------------------------------------------------------

class IndexWriter:
    """Écrit `<nom>.idx`. Voir la docstring du module pour l'absence de
    compteur de frames dans l'en-tête."""

    def __init__(self, path):
        self._f = open(path, "wb")
        self._f.write(struct.pack(INDEX_HEADER_FMT, INDEX_MAGIC, INDEX_VERSION, INDEX_SIZE))
        self.count = 0

    def append(self, seq, t_wall_ms, offset, nbytes, flags, crc32):
        self._f.write(struct.pack(INDEX_FMT, int(seq) & 0xFFFFFFFF, float(t_wall_ms),
                                  int(offset), int(nbytes), int(flags), int(crc32)))
        self.count += 1

    def close(self):
        if self._f is not None:
            self._f.close()
            self._f = None


class FlatWriter:
    """Frames de taille FIXE écrites bout à bout, plus un index.

    Sert la profondeur (`uint16`) et le RGB en mode `raw` (repli quand FFV1
    n'arrive pas à suivre). Le fait que l'offset soit déductible de l'index
    rend le fichier lisible en `memmap` sans le parcourir.
    """

    def __init__(self, data_path, index_path, frame_bytes, crc=True):
        self.frame_bytes = int(frame_bytes)
        self._crc_enabled = bool(crc)
        self._f = open(data_path, "wb")
        self._index = IndexWriter(index_path)
        self._offset = 0
        self.frames = 0
        self.bytes_written = 0

    def append(self, array, seq, t_wall_ms, flags=0):
        buf = np.ascontiguousarray(array).tobytes()
        if len(buf) != self.frame_bytes:
            raise ValueError("Taille de frame inattendue : %d octets au lieu de %d"
                             % (len(buf), self.frame_bytes))
        self._f.write(buf)
        self._index.append(seq, t_wall_ms, self._offset, len(buf), flags,
                           _crc(buf, self._crc_enabled))
        self._offset += len(buf)
        self.frames += 1
        self.bytes_written += len(buf)
        return len(buf)

    def close(self):
        if self._f is not None:
            self._f.close()
            self._f = None
        self._index.close()


def ffv1_slices(width, height):
    """Nombre de tranches FFV1 pour ces dimensions.

    Les tranches sont ce qui rend l'encodage FFV1 multithreadé — 24 sur du
    1280×1024 utilise tous les cœurs. Mais ffmpeg refuse un découpage plus fin
    que l'image : les frames minuscules des tests unitaires ont besoin d'une
    valeur basse, sinon le test échouerait pour une raison sans rapport avec
    ce qu'il vérifie.
    """
    for slices in (24, 16, 12, 9, 6, 4):
        # ffv1 arrange les tranches en grille ; ~8 px de côté minimum par
        # tranche est une marge confortable pour toutes les grilles retenues.
        if width >= 8 * slices and height >= 8 * 4:
            return slices
    return 1


class VideoWriter:
    """Frames BGR24 → FFV1 sans perte dans un Matroska, via un sous-processus
    ffmpeg, plus un index.

    `offset`/`nbytes` de l'index valent 0 : le conteneur ne donne pas d'offset
    d'octet exploitable et le décodage est de toute façon séquentiel. Ce que
    l'index apporte ici, c'est l'HORODATAGE réel de chaque frame (donc la
    gigue) et son `crc32` d'avant encodage (donc la preuve du sans-perte).
    """

    def __init__(self, data_path, index_path, width, height, fps,
                 crc=True, ffmpeg_bin=None, log_path=None):
        self.width, self.height = int(width), int(height)
        self.frame_bytes = self.width * self.height * 3
        self._crc_enabled = bool(crc)
        self._index = IndexWriter(index_path)
        self.frames = 0
        self.bytes_written = 0
        slices = ffv1_slices(self.width, self.height)
        args = [
            # `warning` et non `error` : c'est à ce niveau qu'ffmpeg signale une
            # substitution de format de pixel. La masquer est précisément ce
            # qui a fait passer un `-pix_fmt gbrp` invalide pour valide
            # pendant tout un développement (voir RGB_PIX_FMT).
            ffmpeg_bin or resolve_ffmpeg(), "-hide_banner", "-loglevel", "warning", "-y",
            "-f", "rawvideo", "-pix_fmt", "bgr24",
            "-video_size", "%dx%d" % (self.width, self.height),
            "-framerate", str(fps), "-i", "-",
            # `-g 1` (tout-intra) : un fichier tronqué reste exploitable et
            # `-ss` est exact, ce dont le rejeu se sert pour boucler.
            "-c:v", "ffv1", "-level", "3", "-coder", "1", "-context", "1",
            "-g", "1", "-slices", str(slices), "-slicecrc", "1",
            "-pix_fmt", RGB_PIX_FMT, data_path,
        ]
        self._log = open(log_path, "wb") if log_path else subprocess.DEVNULL
        logger.info("Encodage FFV1 : %dx%d, %s tranches -> %s",
                    self.width, self.height, slices, data_path)
        self._proc = subprocess.Popen(args, stdin=subprocess.PIPE,
                                      stdout=self._log, stderr=self._log)

    def append(self, frame_bgr, seq, t_wall_ms, flags=0):
        buf = np.ascontiguousarray(frame_bgr).tobytes()
        if len(buf) != self.frame_bytes:
            raise ValueError("Taille de frame inattendue : %d octets au lieu de %d"
                             % (len(buf), self.frame_bytes))
        self._proc.stdin.write(buf)
        self._index.append(seq, t_wall_ms, 0, len(buf), flags,
                           _crc(buf, self._crc_enabled))
        self.frames += 1
        self.bytes_written += len(buf)
        return len(buf)

    def close(self):
        if self._proc is not None:
            try:
                self._proc.stdin.close()
            except Exception:
                pass
            self._proc.wait(timeout=30)
            if self._proc.returncode not in (0, None):
                logger.warning("ffmpeg a quitté avec le code %s", self._proc.returncode)
            self._proc = None
        if self._log not in (None, subprocess.DEVNULL):
            self._log.close()
        self._index.close()


# --- Lecture ----------------------------------------------------------------

class IndexReader:
    """Lit `<nom>.idx` en memmap.

    `t0_wall_ms` est l'origine de la SESSION (pas la première frame de ce
    capteur) : c'est ce qui permet aux deux capteurs de partager une même
    échelle de position, et donc aux deux processus de rejeu de rester en phase
    sans se parler.
    """

    def __init__(self, path, t0_wall_ms=None, frames_cap=None):
        size = os.path.getsize(path)
        with open(path, "rb") as f:
            magic, version, record_size = struct.unpack(
                INDEX_HEADER_FMT, f.read(INDEX_HEADER_SIZE))
        if magic != INDEX_MAGIC:
            raise ValueError("%s : signature d'index inattendue %r" % (path, magic))
        if version != INDEX_VERSION or record_size != INDEX_SIZE:
            raise ValueError("%s : index version=%d record_size=%d (attendu %d/%d)"
                             % (path, version, record_size, INDEX_VERSION, INDEX_SIZE))
        # Troncature tolérée : un enregistrement partiel en fin de fichier est
        # ignoré plutôt que de rendre tout l'enregistrement illisible.
        count = (size - INDEX_HEADER_SIZE) // INDEX_SIZE
        if frames_cap is not None:
            count = min(count, int(frames_cap))
        count = max(count, 0)
        self.path = path
        self.records = (np.memmap(path, dtype=INDEX_DTYPE, mode="r",
                                  offset=INDEX_HEADER_SIZE, shape=(count,))
                        if count > 0 else np.zeros(0, dtype=INDEX_DTYPE))
        self.t_wall_ms = np.asarray(self.records["t_wall_ms"], dtype=np.float64)
        self.t0_wall_ms = (float(t0_wall_ms) if t0_wall_ms is not None
                           else (float(self.t_wall_ms[0]) if count else 0.0))
        self.t_rel_ms = self.t_wall_ms - self.t0_wall_ms

    @property
    def frames(self):
        return len(self.records)

    @property
    def last_t_rel_ms(self):
        return float(self.t_rel_ms[-1]) if self.frames else 0.0

    def frame_at(self, pos_ms):
        """Index de la dernière frame dont l'échéance est atteinte à `pos_ms`.

        `side="right"` puis `-1` : à `pos_ms` exactement égal à l'horodatage
        d'une frame, c'est CETTE frame qui est due, pas la précédente.
        """
        if self.frames == 0:
            return -1
        i = int(np.searchsorted(self.t_rel_ms, float(pos_ms), side="right")) - 1
        return max(i, 0)

    def measured_fps(self):
        if self.frames < 2:
            return 0.0
        span = self.t_rel_ms[-1] - self.t_rel_ms[0]
        return (self.frames - 1) / (span / 1000.0) if span > 0 else 0.0


class VideoReader:
    """Décode `rgb.mkv` en BGR24 par un sous-processus ffmpeg.

    Le décodage est SÉQUENTIEL par conception : au rejeu on lit les frames dans
    l'ordre, et boucler revient à relancer le processus. `restart(at_frame)`
    utilise `-ss`, exact parce que FFV1 est encodé tout-intra.
    """

    def __init__(self, path, width, height, fps, ffmpeg_bin=None):
        self._path = path
        self.width, self.height = int(width), int(height)
        self.fps = float(fps) or 30.0
        self.frame_bytes = self.width * self.height * 3
        self._ffmpeg = ffmpeg_bin or resolve_ffmpeg()
        self._proc = None
        self.restart(0)

    def restart(self, at_frame=0):
        self.close()
        args = [self._ffmpeg, "-hide_banner", "-loglevel", "error"]
        if at_frame:
            args += ["-ss", "%.6f" % (at_frame / self.fps)]
        args += ["-i", self._path, "-f", "rawvideo", "-pix_fmt", "bgr24", "-"]
        self._proc = subprocess.Popen(args, stdout=subprocess.PIPE,
                                      stderr=subprocess.DEVNULL)

    def read(self):
        """Frame suivante en `(height, width, 3)` uint8, ou `None` en fin de flux."""
        if self._proc is None:
            return None
        buf = self._proc.stdout.read(self.frame_bytes)
        if not buf or len(buf) < self.frame_bytes:
            return None
        return np.frombuffer(buf, dtype=np.uint8).reshape(self.height, self.width, 3)

    def close(self):
        if self._proc is None:
            return
        try:
            self._proc.stdout.close()
        except Exception:
            pass
        try:
            self._proc.terminate()
            self._proc.wait(timeout=5)
        except Exception:
            pass
        self._proc = None


# --- Manifeste --------------------------------------------------------------
#
# `MANIFEST_NAME` vient de `recording_format` (voir les imports en tête).


def write_manifest(session_dir, manifest):
    path = os.path.join(session_dir, MANIFEST_NAME)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)          # même prudence que server.py::_save_camera_settings
    return path


class Recording:
    """Un enregistrement sur disque, ouvert en lecture.

    Point d'entrée unique du rejeu et du vérificateur : ils ne construisent
    jamais de chemin ni ne relisent le manifeste eux-mêmes.
    """

    def __init__(self, session_dir, manifest):
        self.dir = session_dir
        self.manifest = manifest

    @classmethod
    def load(cls, session_dir):
        path = os.path.join(session_dir, MANIFEST_NAME)
        if not os.path.exists(path):
            raise SystemExit("Manifeste absent : " + path)
        with open(path, "r", encoding="utf-8") as f:
            manifest = json.load(f)
        if manifest.get("format") != FORMAT_ID:
            logger.warning("Format de manifeste inattendu : %r (attendu %r)",
                           manifest.get("format"), FORMAT_ID)
        return cls(session_dir, manifest)

    # --- accès ------------------------------------------------------------

    @property
    def t0_wall_ms(self):
        return float(self.manifest.get("t0_wall_ms", 0.0))

    @property
    def duration_ms(self):
        return float(self.manifest.get("duration_ms", 0.0))

    def sensor(self, name):
        return (self.manifest.get("sensors") or {}).get(name)

    def path(self, name):
        return os.path.join(self.dir, name)

    def state(self, sensor_name):
        """`state_<capteur>.json` — le `describe()` enregistré. Rend `None`
        plutôt que de lever : un enregistrement sans état reste rejouable, le
        panneau sera simplement muet."""
        info = self.sensor(sensor_name) or {}
        name = info.get("state")
        if not name:
            return None
        path = self.path(name)
        if not os.path.exists(path):
            return None
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)

    def index(self, sensor_name):
        info = self.sensor(sensor_name)
        if not info:
            raise SystemExit("Capteur %r absent du manifeste" % sensor_name)
        # Recoupement avec le fichier de données : c'est ce qui rend un
        # enregistrement interrompu utilisable (voir docstring du module).
        cap = None
        if info.get("kind") == "range":
            frame_bytes = int(info["width"]) * int(info["height"]) * 2
            cap = os.path.getsize(self.path(info["path"])) // frame_bytes
        return IndexReader(self.path(info["index"]), t0_wall_ms=self.t0_wall_ms,
                           frames_cap=cap)

    def range_frames(self, sensor_name="depth"):
        """memmap `(frames, height, width)` uint16 — zéro copie, zéro décodage."""
        info = self.sensor(sensor_name)
        h, w = int(info["height"]), int(info["width"])
        frames = os.path.getsize(self.path(info["path"])) // (w * h * 2)
        return np.memmap(self.path(info["path"]), dtype="<u2", mode="r",
                         shape=(frames, h, w))

    def raw_video_frames(self, sensor_name="rgb"):
        """memmap `(frames, height, width, 3)` uint8 du repli `codec: "raw"`.

        Le pendant de `range_frames` pour la piste vidéo non compressée : accès
        direct, sans décodeur et donc sans ffmpeg — ce qui est tout l'intérêt du
        repli. `RecordedVideoCapture` et `verify_recording` en ont tous les deux
        besoin, d'où sa place ici plutôt que recopié dans les deux.
        """
        info = self.sensor(sensor_name)
        h, w = int(info["height"]), int(info["width"])
        frames = os.path.getsize(self.path(info["path"])) // (w * h * 3)
        return np.memmap(self.path(info["path"]), dtype=np.uint8, mode="r",
                         shape=(frames, h, w, 3))

    def video_reader(self, sensor_name="rgb", ffmpeg_bin=None):
        info = self.sensor(sensor_name)
        return VideoReader(self.path(info["path"]), info["width"], info["height"],
                           info.get("fps_nominal") or info.get("fps_measured") or 30.0,
                           ffmpeg_bin=ffmpeg_bin)


# --- Débit ------------------------------------------------------------------
#
# `estimate_bytes` vient de `recording_format` (voir les imports en tête) :
# c'est de l'arithmétique pure, et `server.py` doit pouvoir l'appeler sans
# charger numpy.


def _structured_bgr(w, h):
    """Frame BGR qui ressemble à une SCÈNE : dégradés lisses plus une forme
    franche.

    FFV1 prédit chaque pixel depuis ses voisins, donc son coût dépend fortement
    du contenu. Mesurer sur du bruit seul donnerait un verdict qui condamne des
    machines parfaitement capables ; mesurer sur du dégradé seul donnerait un
    verdict flatteur. On mesure donc les deux (voir `selftest`).
    """
    yy, xx = np.mgrid[0:h, 0:w]
    frame = np.dstack([(xx * 255 // w).astype(np.uint8),
                       (yy * 255 // h).astype(np.uint8),
                       np.full((h, w), 96, dtype=np.uint8)])
    frame[h // 3:2 * h // 3, w // 4:w // 2] = 255
    return frame


def _measure(writer, frame, seconds, required):
    t0 = time.monotonic()
    n = 0
    try:
        while time.monotonic() - t0 < seconds:
            writer.append(frame, n, time.time() * 1000.0)
            n += 1
    finally:
        writer.close()
    elapsed = time.monotonic() - t0
    # Débit compté sur les octets SOURCE : côté profondeur c'est ce que le
    # disque doit absorber, côté RGB ce que l'encodeur doit ingérer. La vraie
    # contrainte est la plus lente des deux, et cette mesure les enchaîne
    # telles qu'elles le seront le jour J.
    achieved = writer.bytes_written / elapsed if elapsed > 0 else 0.0
    return {"frames": n, "seconds": elapsed, "achieved_mb_s": achieved / 1e6,
            "headroom": achieved / required if required else 0.0}


def selftest(session_dir, rgb=None, depth=None, seconds=3.0, crc=True, ffmpeg_bin=None):
    """Mesure le débit d'écriture RÉEL de cette machine et de ce disque, avec
    des frames synthétiques et AUCUNE caméra.

    C'est la garde la plus importante de tout le dispositif : le risque n°1
    d'une journée de capture n'est pas le code, c'est un stockage ou un CPU qui
    ne suivent pas. Un NVMe de bureau passera largement sur du contenu réaliste
    — le verdict n'a donc de sens que mesuré sur la machine qui enregistrera
    vraiment.

    Côté RGB, DEUX mesures, parce que le coût de FFV1 dépend du contenu :

      * `achieved_mb_s` sur une frame structurée = ce à quoi s'attendre le jour
        J, et c'est ce qui décide du verdict ;
      * `worst_mb_s` sur du bruit incompressible = le plancher absolu. Un
        plancher sous la cible n'est pas une raison de renoncer, seulement de
        savoir qu'une scène très texturée (feuillage, gravier, mire fine)
        laissera peu de marge.

    Côté profondeur, une seule mesure : le flux n'est pas compressé, donc son
    coût ne dépend pas du contenu.
    """
    os.makedirs(session_dir, exist_ok=True)
    report = {}

    def _cleanup():
        for suffix in (".mkv", ".u16", ".idx"):
            for name in ("rgb", "depth"):
                leftover = os.path.join(session_dir, "selftest_%s%s" % (name, suffix))
                if os.path.exists(leftover):
                    os.remove(leftover)

    if depth:
        w, h, fps = depth
        required = w * h * 2 * fps
        entry = _measure(
            FlatWriter(os.path.join(session_dir, "selftest_depth.u16"),
                       os.path.join(session_dir, "selftest_depth.idx"),
                       w * h * 2, crc=crc),
            np.random.randint(0, 4096, (h, w), dtype=np.uint16), seconds, required)
        entry.update(required_mb_s=required / 1e6, ok=entry["headroom"] >= 1.0)
        report["depth"] = entry
        _cleanup()

    if rgb:
        w, h, fps = rgb
        required = w * h * 3 * fps

        def _rgb_writer():
            return VideoWriter(os.path.join(session_dir, "selftest_rgb.mkv"),
                               os.path.join(session_dir, "selftest_rgb.idx"),
                               w, h, fps, crc=crc, ffmpeg_bin=ffmpeg_bin)

        entry = _measure(_rgb_writer(), _structured_bgr(w, h), seconds, required)
        _cleanup()
        worst = _measure(_rgb_writer(),
                         np.random.randint(0, 256, (h, w, 3), dtype=np.uint8),
                         seconds, required)
        _cleanup()
        entry.update(required_mb_s=required / 1e6, ok=entry["headroom"] >= 1.0,
                     worst_mb_s=worst["achieved_mb_s"],
                     worst_headroom=worst["headroom"])
        report["rgb"] = entry

    return report

"""Chargeur de l'artefact d'étalonnage RGB ↔ profondeur, en bibliothèque standard.

Lit le XML `FileStorage` produit par `camera_utils/ColorAndDepthFusion/calibration.py`
et le traduit en un dictionnaire JSON — le bloc `fusion` que `server.py` insère dans
`depth_state` sur `/ws/depth`.

**Pourquoi `xml.etree` et pas `cv2.FileStorage`.** OpenCV lirait ce fichier en trois
lignes, mais `server.py` n'importe aujourd'hui ni cv2 ni numpy et doit le rester :

  * `import cv2` coûte ~100 Mo de RSS et ~1 s d'import dans le process qui doit rester
    debout en permanence ; sur un Orin Nano c'est du budget réel ;
  * surtout, ça garde `server.py` démarrable et testable sur un poste **sans opencv**,
    ce qui est la condition du mode rejeu (développer la fusion sur un PC sans Jetson).

Le sous-ensemble de `FileStorage` réellement utilisé ici est trivial à parser :
`type_id="opencv-matrix"` avec `<rows>`, `<cols>`, `<dt>` et des nombres séparés par
des blancs, plus des scalaires. Deux pièges, tous deux vérifiés sur l'artefact réel :

  * OpenCV écrit les **chaînes entourées de guillemets** —
    `<blazeSerial>"25579706"</blazeSerial>`. Sans les retirer, le numéro de série ne
    correspondrait jamais à celui annoncé par le publisher, et la fusion serait
    refusée en permanence pour une raison invisible.
  * les littéraux flottants sont de la forme `40.` ou `0.` (`float()` les accepte), et
    `<data>` est réparti sur plusieurs lignes (`.split()` sans argument les absorbe).

Pas de `defusedxml` : le fichier est local, borné en taille et fourni par
l'opérateur — pas une entrée réseau. C'est noté ici pour que la question ne se
repose pas.

**Sens de l'extrinsèque** (le n°1 des inversions) : `cv2.stereoCalibrate` a reçu la
blaze en caméra 1, donc `X_couleur = rotation · X_blaze + translation`, avec la
translation en **millimètres**. C'est expédié explicitement dans le JSON
(`extrinsics.from` / `.to`) plutôt que laissé en convention tacite.

`load()` **ne lève jamais** vers l'appelant : elle rend toujours un objet porteur d'un
`status`. Une calibration absente ou corrompue doit dégrader l'interface, pas empêcher
le serveur de démarrer.
"""
import glob
import logging
import math
import os
import struct
import xml.etree.ElementTree as ET

logger = logging.getLogger("fusion_calibration")

# Version de schéma comprise par ce lecteur. Doit suivre SCHEMA_VERSION dans
# `calibration.py` — c'est la charnière de compatibilité si un nœud change de sens.
SUPPORTED_SCHEMA = 1

# L'artefact fait ~2 ko. La borne empêche un fichier aberrant (un PNG renommé, un
# journal) d'être entièrement chargé en mémoire avant d'être rejeté.
MAX_FILE_BYTES = 16384

# Les six nœuds du format d'origine. Leur absence rend l'artefact inutilisable :
# aucune valeur par défaut ne serait honnête ici.
REQUIRED_NODES = ("colorCameraMatrix", "colorDistortion", "blazeCameraMatrix",
                  "blazeDistortion", "rotation", "translation")

# Seuils d'avertissement. Ce ne sont PAS des refus : un étalonnage médiocre reste
# meilleur qu'aucun étalonnage, mais l'opérateur doit savoir à quoi s'en tenir.
# Valeurs de l'artefact versionné, mesurées : RMS stéréo 2,59 px et couverture
# radiale 55,9 % — les deux dépassent ces seuils, donc les deux avertissements
# sont actifs par défaut. C'est voulu : la fusion sera juste au centre et dérivera
# vers les bords, et le dire est la seule façon d'éviter qu'on accuse le code.
# Jumeau de calibration.MAX_RMS_STEREO_PX : modifier les deux, sans importer
# camera_utils/cv2 dans le serveur (même choix que METADATA_FILENAME).
MAX_RMS_STEREO_PX = 1.5
MIN_COVERAGE_RADIAL_PCT = 60.0

# Écart toléré entre les intrinsèques blaze ÉTALONNÉES et celles annoncées par le
# publisher dans son `hello`. Au-delà, le capteur n'est plus dans la configuration
# où l'extrinsèque a été résolue (binning, ROI) et celle-ci ne veut plus rien dire.
MAX_BLAZE_INTRINSICS_DRIFT_PX = 0.5

DEFAULT_CALIB_DIRNAME = "calibration"
SAMPLE_SUBDIR = os.path.join("camera_utils", "ColorAndDepthFusion")

_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # racine du dépôt (ce module est dans calib/)


class FusionCalibrationError(Exception):
    """Interne au module : `load()` la rattrape et la traduit en `status`."""


# --- Lecture bas niveau -----------------------------------------------------

def png_size(path):
    """`(largeur, hauteur)` d'un PNG, lues dans son en-tête IHDR.

    Repli pour les artefacts antérieurs à `colorImageWidth`/`Height` : la taille est
    relue sur une image d'étalonnage voisine. Six lignes de `struct` plutôt qu'une
    dépendance à cv2 ou PIL — et ça évite de deviner 1280×1024, qui serait faux de
    32 px en vertical si les captures avaient été faites en 1280×960.
    """
    with open(path, "rb") as f:
        head = f.read(24)
    if len(head) < 24 or head[:8] != b"\x89PNG\r\n\x1a\n" or head[12:16] != b"IHDR":
        raise FusionCalibrationError("PNG invalide : " + path)
    width, height = struct.unpack(">II", head[16:24])
    return int(width), int(height)


def _node_value(elem):
    """Valeur d'un nœud `FileStorage` : matrice (liste de listes) ou scalaire."""
    if elem.get("type_id") == "opencv-matrix":
        rows_el = elem.find("rows")
        cols_el = elem.find("cols")
        data_el = elem.find("data")
        if rows_el is None or cols_el is None or data_el is None:
            raise FusionCalibrationError(
                "Matrice '" + elem.tag + "' incomplète (rows/cols/data)")
        rows = int((rows_el.text or "").strip())
        cols = int((cols_el.text or "").strip())
        raw = (data_el.text or "").split()
        # Le contrôle qui attrape un fichier tronqué en plein <data> : sans lui, la
        # matrice serait silencieusement remplie de travers et la fusion se
        # décalerait sans qu'aucune erreur ne soit levée.
        if rows <= 0 or cols <= 0 or rows * cols != len(raw):
            raise FusionCalibrationError(
                "Matrice '" + elem.tag + "' : " + str(rows) + "x" + str(cols) +
                " annoncé mais " + str(len(raw)) + " valeurs présentes")
        try:
            flat = [float(v) for v in raw]
        except ValueError as exc:
            raise FusionCalibrationError(
                "Matrice '" + elem.tag + "' : valeur non numérique (" + str(exc) + ")")
        return [flat[r * cols:(r + 1) * cols] for r in range(rows)]

    text = (elem.text or "").strip()
    # OpenCV entoure les chaînes de guillemets. Les laisser ferait échouer toute
    # comparaison de numéro de série, silencieusement et pour toujours.
    if len(text) >= 2 and text[0] == '"' and text[-1] == '"':
        return text[1:-1]
    try:
        return int(text)
    except ValueError:
        pass
    try:
        return float(text)
    except ValueError:
        return text


def parse_filestorage(path):
    """Nœuds de premier niveau d'un XML `FileStorage`, en types Python."""
    size = os.path.getsize(path)
    if size > MAX_FILE_BYTES:
        raise FusionCalibrationError(
            "Fichier d'étalonnage anormalement gros (" + str(size) + " o > " +
            str(MAX_FILE_BYTES) + ") : " + path)
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise FusionCalibrationError("XML illisible : " + str(exc))
    if root.tag != "opencv_storage":
        raise FusionCalibrationError(
            "Racine '" + root.tag + "' inattendue (attendu 'opencv_storage')")
    return {child.tag: _node_value(child) for child in root}


# --- Localisation de l'artefact --------------------------------------------

def discover_path(env_file=None, env_dir=None, blaze_serial=None):
    """`(chemin | None, source, candidats)`.

    Trois sources, dans cet ordre, et **jamais de silence** :

    1. `FUSION_CALIB_FILE` — chemin explicite, gagne toujours. S'il n'existe pas,
       c'est une **erreur de configuration**, pas une occasion de deviner : on rend
       `None` avec la source `"missing_explicit"` pour que le message porte le chemin.
    2. `FUSION_CALIB_DIR` (défaut `<racine>/calibration/`) — répertoire d'exécution,
       hors du dépôt, là où l'assistant de la Phase 2 écrira. Sélection par numéro de
       série si connu, sinon le candidat unique, sinon le plus récent avec un
       avertissement listant tous les candidats.
    3. `camera_utils/ColorAndDepthFusion/` — l'échantillon **versionné**, en lecture
       seule. C'est ce qui fait marcher le rejeu sur un poste vierge sans copie
       manuelle, et la source est rapportée comme `"sample"` pour que l'interface
       puisse dire « étalonnage de référence du dépôt » et non « votre étalonnage ».
    """
    if env_file:
        if os.path.isfile(env_file):
            return env_file, "explicit", [env_file]
        return None, "missing_explicit", [env_file]

    search = [
        (env_dir or os.path.join(_ROOT, DEFAULT_CALIB_DIRNAME), "runtime"),
        (os.path.join(_ROOT, SAMPLE_SUBDIR), "sample"),
    ]
    for directory, source in search:
        candidates = sorted(glob.glob(os.path.join(directory, "calibration_*.xml")))
        if not candidates:
            continue
        if blaze_serial:
            prefix = "calibration_" + str(blaze_serial) + "_"
            matching = [c for c in candidates if os.path.basename(c).startswith(prefix)]
            if matching:
                candidates = matching
        if len(candidates) == 1:
            return candidates[0], source, candidates
        newest = max(candidates, key=os.path.getmtime)
        logger.warning(
            "Plusieurs étalonnages candidats dans %s — le plus récent est retenu (%s). "
            "Candidats : %s", directory, os.path.basename(newest),
            ", ".join(os.path.basename(c) for c in candidates))
        return newest, source, candidates
    return None, "none", []


# --- Objet chargé -----------------------------------------------------------

def _camera_block(matrix, dist, width, height):
    return {
        "width": width,
        "height": height,
        "fx": matrix[0][0],
        # `fy` est expédié explicitement même quand il vaut `fx` : l'étalonnage
        # courant utilise CALIB_FIX_ASPECT_RATIO, mais un ré-étalonnage peut le
        # relâcher, et le consommateur ne doit pas coder en dur l'hypothèse
        # « pixels carrés ».
        "fy": matrix[1][1],
        "cx": matrix[0][2],
        "cy": matrix[1][2],
        # Toujours 5 coefficients (k1, k2, p1, p2, k3), même quand les tangentiels
        # sont nuls par construction : le modèle transporté reste GÉNÉRAL, pour
        # qu'un ré-étalonnage qui les libère ne demande aucun changement de code.
        "dist": (list(dist[0]) + [0.0] * 5)[:5],
        "dist_model": "plumb_bob_5",
    }


class FusionCalibration:
    """Artefact chargé, ou l'explication de son absence.

    Ne lève jamais : l'interface doit pouvoir afficher *pourquoi* la fusion est
    indisponible, et un serveur qui refuse de démarrer parce qu'un fichier
    d'étalonnage manque serait une régression de disponibilité.
    """

    def __init__(self, status, path=None, source=None, nodes=None,
                 warnings=None, detail=None, rev=0):
        self.status = status
        self.path = path
        self.source = source
        self.nodes = nodes or {}
        self.warnings = list(warnings or [])
        self.detail = detail
        self.rev = rev

    # --- Accès pratiques ---------------------------------------------------

    @property
    def blaze_serial(self):
        return self.nodes.get("blazeSerial")

    @property
    def color_device_id(self):
        return self.nodes.get("colorDeviceId")

    @property
    def color_size(self):
        w = self.nodes.get("colorImageWidth")
        h = self.nodes.get("colorImageHeight")
        return (int(w), int(h)) if w and h else None

    def summary(self):
        """Ligne de journal au démarrage — le seul contrôle qui ne demande aucun outil."""
        if self.status not in ("ok", "degraded"):
            return "étalonnage fusion : %s (%s)" % (
                self.status, self.detail or self.path or "-")
        size = self.color_size
        return (
            "étalonnage fusion : %s [%s] blaze=%s couleur=%s %s "
            "rms=%s/%s couverture=%s%%%s" % (
                self.status, self.source,
                self.blaze_serial, self.color_device_id,
                ("%dx%d" % size) if size else "taille couleur INCONNUE",
                _fmt(self.nodes.get("rmsColor")), _fmt(self.nodes.get("rmsStereo")),
                _fmt(self.nodes.get("coverageRadialPct")),
                (" avertissements=" + ",".join(self.warnings)) if self.warnings else "",
            ))

    # --- Sérialisation pour le fil -----------------------------------------

    def to_json(self, color_geom=None, depth_hello=None):
        """Le bloc `fusion` de `depth_state`.

        `color_geom` (extrait de `camera_report["device"]`) et `depth_hello` ne sont
        que des **contre-vérifications** : ils produisent des avertissements et, pour
        le numéro de série blaze, un refus — jamais une entrée de calcul. L'autorité
        sur la taille réellement affichée est `HTMLVideoElement.videoWidth`, côté
        navigateur, parce que c'est ce que le décodeur H.264 rend vraiment.
        """
        if self.status in ("missing", "unreadable", "disabled"):
            return {
                "status": self.status,
                "rev": self.rev,
                "source": self.source,
                "path": self.path,
                "detail": self.detail,
                "warnings": self.warnings,
            }

        nodes = self.nodes
        status = self.status
        warnings = list(self.warnings)

        color_size = self.color_size
        blaze_size = (int(nodes.get("blazeImageWidth") or 0),
                      int(nodes.get("blazeImageHeight") or 0))

        block = {
            "status": status,
            "rev": self.rev,
            "source": self.source,
            "path": self.path,
            "schema": nodes.get("schemaVersion"),
            "color": _camera_block(nodes["colorCameraMatrix"], nodes["colorDistortion"],
                                   color_size[0] if color_size else None,
                                   color_size[1] if color_size else None),
            "depth": _camera_block(nodes["blazeCameraMatrix"], nodes["blazeDistortion"],
                                   blaze_size[0] or None, blaze_size[1] or None),
            "extrinsics": {
                # Chaînes explicites, pas une convention tacite : c'est le garde-fou
                # contre l'inversion de sens, l'erreur la plus coûteuse du chantier.
                "from": "depth",
                "to": "color",
                "rotation": nodes["rotation"],
                # L'unité est DANS le nom de la clé, même discipline que `near_mm` /
                # `scale_mm` dans depth_link.py.
                "translation_mm": [row[0] for row in nodes["translation"]],
                # Trois personnes sur quatre transposent une 3x3 qui traverse du JSON
                # vers un THREE.Matrix3, qui est column-major à la construction.
                "row_major": True,
            },
            "quality": {
                # `null` plutôt qu'absent : l'interface affiche « inconnue », pas « 0 ».
                "rms_color_px": nodes.get("rmsColor"),
                "rms_stereo_px": nodes.get("rmsStereo"),
                "pair_count": nodes.get("pairCount"),
                "coverage_radial_pct": nodes.get("coverageRadialPct"),
                "coverage_cells_visited": nodes.get("coverageCellsVisited"),
                "coverage_area_span": nodes.get("coverageAreaSpan"),
                "created_at": nodes.get("createdAt"),
                "calib_flags": nodes.get("calibFlags"),
            },
            "chessboard": {
                "rows": nodes.get("chessboardRows"),
                "cols": nodes.get("chessboardCols"),
                "field_size_mm": nodes.get("chessboardFieldSize"),
            },
            "devices": {
                "blaze_serial": self.blaze_serial,
                "color_device_id": self.color_device_id,
            },
            "depth_scale_mm": nodes.get("blazeCoordinateScale"),
            "baseline_mm": baseline_mm(nodes),
            "tilt_deg": tilt_deg(nodes),
        }

        # --- Contre-vérification côté couleur ---
        if color_geom:
            block["stream"] = {
                "color_width": color_geom.get("width"),
                "color_height": color_geom.get("height"),
                "color_serial": color_geom.get("serial"),
                "color_offset_x": color_geom.get("offset_x"),
                "color_offset_y": color_geom.get("offset_y"),
            }
            if color_size and color_geom.get("width") and color_geom.get("height"):
                if (int(color_geom["width"]), int(color_geom["height"])) != color_size:
                    warnings.append("size_mismatch")
            if (self.color_device_id and color_geom.get("serial")
                    and str(color_geom["serial"]) != str(self.color_device_id)):
                # Volontairement un avertissement et NON un refus : le nom de fichier
                # encode `DeviceID` alors que le publisher rapporte
                # `DeviceSerialNumber`. Sur les GigE Basler les deux coïncident
                # habituellement, mais ce n'est pas garanti — bloquer sur une
                # déduction non vérifiée serait pire que prévenir.
                warnings.append("color_serial_mismatch")
        else:
            block["stream"] = None

        # --- Contre-vérification côté blaze ---
        if depth_hello:
            recu = str(depth_hello.get("serial") or "")
            if self.blaze_serial and recu and recu != str(self.blaze_serial):
                # L'extrinsèque d'un AUTRE montage est pire que pas d'extrinsèque :
                # elle produit un recalage plausible et faux.
                status = "mismatch"
                block["mismatch"] = {"expected": str(self.blaze_serial), "received": recu}
            drift = _intrinsics_drift(nodes["blazeCameraMatrix"], depth_hello)
            if drift is not None and drift > MAX_BLAZE_INTRINSICS_DRIFT_PX:
                warnings.append("blaze_intrinsics_mismatch")
                block["blaze_drift_px"] = round(drift, 3)

        if color_size is None and status == "ok":
            status = "degraded"

        block["status"] = status
        block["warnings"] = warnings
        return block


def _fmt(value):
    if value is None:
        return "?"
    return ("%.3f" % value) if isinstance(value, float) else str(value)


def _intrinsics_drift(blaze_matrix, depth_hello):
    """Écart max, en pixels, entre les intrinsèques étalonnées et celles annoncées."""
    try:
        pairs = (
            (blaze_matrix[0][0], float(depth_hello["fx"])),
            (blaze_matrix[0][2], float(depth_hello["cx"])),
            (blaze_matrix[1][2], float(depth_hello["cy"])),
        )
    except (KeyError, TypeError, ValueError):
        return None
    # Un publisher qui n'a pas encore lu ses intrinsèques annonce des zéros : ce
    # n'est pas une dérive, c'est une absence d'information.
    if not all(recu for _, recu in pairs):
        return None
    return max(abs(calib - recu) for calib, recu in pairs)


def baseline_mm(nodes):
    """Distance entre les deux optiques, en mm — lecture d'opérateur utile."""
    t = [row[0] for row in nodes["translation"]]
    return math.sqrt(sum(v * v for v in t))


def tilt_deg(nodes):
    """Angle de la rotation blaze → couleur, en degrés."""
    r = nodes["rotation"]
    trace = r[0][0] + r[1][1] + r[2][2]
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


# --- Point d'entrée ---------------------------------------------------------

def load(env_file=None, env_dir=None, blaze_serial=None, enabled=True, rev=0):
    """Charge l'artefact. **Ne lève jamais.**"""
    if not enabled:
        return FusionCalibration("disabled", rev=rev, detail="FUSION_ENABLED=0")

    path, source, candidates = discover_path(env_file, env_dir, blaze_serial)
    if path is None:
        detail = ("chemin explicite introuvable : " + str(candidates[0])
                  if source == "missing_explicit"
                  else "aucun calibration_*.xml trouvé")
        return FusionCalibration("missing", source=source, rev=rev, detail=detail)

    try:
        nodes = parse_filestorage(path)
        missing = [n for n in REQUIRED_NODES if n not in nodes]
        if missing:
            raise FusionCalibrationError("nœuds manquants : " + ", ".join(missing))
        _validate_shapes(nodes)
    except FusionCalibrationError as exc:
        logger.warning("Étalonnage fusion illisible (%s) : %s", path, exc)
        return FusionCalibration("unreadable", path=path, source=source, rev=rev,
                                 detail=str(exc))
    except OSError as exc:
        return FusionCalibration("unreadable", path=path, source=source, rev=rev,
                                 detail=str(exc))

    warnings = []
    schema = nodes.get("schemaVersion")
    if isinstance(schema, int) and schema > SUPPORTED_SCHEMA:
        warnings.append("schema_newer")

    # Repli de taille couleur pour les artefacts antérieurs à l'enrichissement.
    if not (nodes.get("colorImageWidth") and nodes.get("colorImageHeight")):
        recovered = _color_size_from_png(os.path.dirname(path))
        if recovered:
            nodes["colorImageWidth"], nodes["colorImageHeight"] = recovered
            warnings.append("color_size_from_png")
            logger.warning(
                "L'artefact %s ne porte pas la résolution d'étalonnage — déduite de "
                "%dx%d sur une image color_*.png voisine. Relancer calibration.py "
                "l'inscrira définitivement.", os.path.basename(path), *recovered)
        else:
            # Ni nœud ni image : deviner 1280x1024 serait faux de 32 px en vertical
            # si les captures avaient été faites autrement. On dégrade, et le
            # frontend refusera de projeter plutôt que d'afficher un décalage.
            warnings.append("color_size_unknown")

    if nodes.get("rmsStereo") is None:
        warnings.append("quality_unknown")
    elif nodes["rmsStereo"] > MAX_RMS_STEREO_PX:
        warnings.append("high_rms")

    coverage = nodes.get("coverageRadialPct")
    if coverage is not None and coverage < MIN_COVERAGE_RADIAL_PCT:
        warnings.append("low_coverage")

    pair_count = nodes.get("pairCount")
    if pair_count is not None and pair_count < 10:
        warnings.append("few_pairs")

    if source == "sample":
        warnings.append("sample_calibration")
    if len(candidates) > 1:
        warnings.append("ambiguous_candidates")

    status = "ok" if nodes.get("colorImageWidth") else "degraded"
    return FusionCalibration(status, path=path, source=source, nodes=nodes,
                             warnings=warnings, rev=rev)


def _validate_shapes(nodes):
    expected = {
        "colorCameraMatrix": (3, 3), "blazeCameraMatrix": (3, 3),
        "rotation": (3, 3), "translation": (3, 1),
        "colorDistortion": (1, None), "blazeDistortion": (1, None),
    }
    for name, (rows, cols) in expected.items():
        value = nodes[name]
        if not isinstance(value, list) or len(value) != rows:
            raise FusionCalibrationError(
                "'" + name + "' devrait avoir " + str(rows) + " ligne(s)")
        if cols is not None and any(len(row) != cols for row in value):
            raise FusionCalibrationError(
                "'" + name + "' devrait avoir " + str(cols) + " colonne(s)")
    # Une matrice de rotation doit l'être vraiment : det(R) = +1. Un artefact bricolé
    # à la main, ou une transposition accidentelle lors d'une édition, se voit ici
    # plutôt que sous la forme d'un nuage inexplicablement retourné.
    det = _det3(nodes["rotation"])
    if not 0.99 < det < 1.01:
        raise FusionCalibrationError(
            "'rotation' n'est pas une rotation (déterminant %.4f, attendu 1)" % det)


def _det3(m):
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def _color_size_from_png(directory):
    for candidate in sorted(glob.glob(os.path.join(directory, "color_*.png"))):
        try:
            return png_size(candidate)
        except (FusionCalibrationError, OSError):
            continue
    return None

"""Guidage de couverture d'étalonnage — JUMEAU en bibliothèque standard.

Pourquoi ce fichier existe alors que `camera_utils/ColorAndDepthFusion/
calibration.py` fait déjà ce calcul : `server.py` doit l'afficher EN DIRECT,
pose après pose, pour que l'opérateur voie la cellule qu'il s'apprête à remplir
avant d'appuyer. Or importer `calibration.py` tirerait cv2 et numpy dans le
process aiohttp — ~100 Mo de RSS et ~1 s d'import dans le process qui doit
rester debout, et surtout la fin de la garantie « `server.py` démarre et se
teste sur un poste sans opencv », qui est la condition du mode rejeu.

C'est la troisième fois que ce dépôt tranche ainsi (voir `METADATA_FILENAME` et
`MAX_RMS_STEREO_PX` dans `calibration.py`) : dupliquer une constante ou une
petite fonction coûte moins cher que le couplage. La duplication est rendue sûre
par `test_calib.py`, qui compare les deux implémentations sur les dix paires
versionnées ET sur des poses synthétiques — si l'une dérive, le test tombe.

**Toute modification ici doit être reportée dans `calibration.py`, et
réciproquement.** Les seuils sont l'autorité de `calibration.py` ; ce module les
recopie.

Vocabulaire : les slugs rendus ici sont ceux de `coverage_verdict`, eux-mêmes
alignés sur les avertissements du bloc `fusion` (`low_coverage`, `high_rms`,
`few_pairs`). Jamais de phrase sur le fil — le frontend traduit (§4).
"""
import math

# --- Seuils — TWIN of calibration.py, à changer des deux côtés ---------------
MIN_PAIRS = 8
RECOMMENDED_PAIRS = 10
MIN_COVERAGE_RADIAL_PCT = 60.0
MIN_CELLS_VISITED = 5
MIN_EDGE_CELLS = 2
MIN_AREA_SPAN = 2.5
MIN_TILT_POSES = 2
MIN_TILT_RATIO = 1.15
MAX_RMS_STEREO_PX = 1.5

# Cellules 3×3 qui touchent le bord du cadre ; la centrale (4) est la seule qui
# ne le fait pas. TWIN of calibration.EDGE_CELLS.
EDGE_CELLS = (0, 1, 2, 3, 5, 6, 7, 8)


def tilt_ratio(corners, rows, cols):
    """TWIN of calibration.tilt_ratio — voir sa docstring pour le pourquoi du
    rapport de CÔTÉS opposés plutôt que de diagonales."""
    pts = [(float(x), float(y)) for x, y in corners]
    if len(pts) != rows * cols or rows < 2 or cols < 2:
        return 0.0
    p0, p1 = pts[0], pts[rows - 1]
    p2, p3 = pts[(cols - 1) * rows], pts[rows * cols - 1]

    def length(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    ratio = 0.0
    for a, b in ((length(p0, p1), length(p2, p3)),
                 (length(p0, p2), length(p1, p3))):
        lo, hi = min(a, b), max(a, b)
        if lo > 0.0:
            ratio = max(ratio, hi / lo)
    return ratio


def coverage(poses, width, height, rows, cols, cx=None, cy=None):
    """Statistiques 2D de couverture. TWIN of Calibration.coverage.

    `poses` : une liste de poses, chacune une séquence de `(x, y)` en pixels de
    l'image COULEUR, dans l'ordre de `findChessboardCorners` pour
    `patternSize = (rows, cols)`.

    `cx`/`cy` : le point principal. Pendant une session il n'est pas encore
    résolu — comme `--check`, on retombe alors sur le centre de l'image. Ce
    n'est pas une approximation gratuite : sur l'échantillon elle donne 54,2 %
    contre 55,9 % une fois résolu, soit le même verdict.

    Rend `None` si aucune pose : « rien à juger » et « tout à zéro » sont deux
    choses différentes, et l'interface doit pouvoir les distinguer.
    """
    poses = [[(float(x), float(y)) for x, y in pose] for pose in poses if len(pose)]
    if not poses:
        return None

    width = float(width)
    height = float(height)
    cx = width / 2.0 if cx is None else float(cx)
    cy = height / 2.0 if cy is None else float(cy)

    xs = [x for pose in poses for x, _y in pose]
    ys = [y for pose in poses for _x, y in pose]

    # Le rayon est mesuré depuis le POINT PRINCIPAL, pas depuis le centre de
    # l'image : le modèle de distorsion est lui-même centré là, c'est le rayon
    # dont son polynôme est une fonction.
    max_radius = max(math.hypot(x - cx, y - cy) for pose in poses for x, y in pose)
    corner_radius = max(math.hypot(x - cx, y - cy)
                        for x in (0.0, width) for y in (0.0, height))
    radial_pct = 100.0 * max_radius / corner_radius if corner_radius else 0.0

    cells = [False] * 9
    areas = []
    tilt_ratios = []
    for pose in poses:
        mean_x = math.fsum(x for x, _y in pose) / len(pose)
        mean_y = math.fsum(y for _x, y in pose) / len(pose)
        col = min(2, max(0, int(mean_x * 3 // max(width, 1.0))))
        row = min(2, max(0, int(mean_y * 3 // max(height, 1.0))))
        cells[row * 3 + col] = True
        pose_xs = [x for x, _y in pose]
        pose_ys = [y for _x, y in pose]
        areas.append((max(pose_xs) - min(pose_xs)) * (max(pose_ys) - min(pose_ys)))
        tilt_ratios.append(tilt_ratio(pose, rows, cols))

    area_span = (max(areas) / min(areas)) if areas and min(areas) > 0 else 0.0

    return {
        "radial_pct": radial_pct,
        "bbox": [min(xs), min(ys), max(xs), max(ys)],
        "cells": cells,
        "cells_visited": sum(cells),
        "edge_cells": sum(1 for i in EDGE_CELLS if cells[i]),
        "area_span": area_span,
        "tilt_poses": sum(1 for r in tilt_ratios if r >= MIN_TILT_RATIO),
        "tilt_ratios": tilt_ratios,
    }


def verdict(cov, pair_count, rms_stereo=None):
    """Les seuils que cette session échoue, en SLUGS. Liste vide = accepté.

    TWIN of calibration.coverage_verdict, dont il ne reprend que les slugs : les
    phrases anglaises de la ligne de commande n'ont rien à faire sur le fil, le
    wizard rend son propre texte français depuis le slug.

    `rms_stereo` vaut None tant qu'on n'a pas résolu — pendant la session, donc,
    toujours. Le paramètre existe pour que l'état d'après-résolution passe par
    la même fonction.
    """
    failures = []
    if pair_count < MIN_PAIRS:
        failures.append("few_pairs")
    if cov is None:
        return failures + ["no_pairs"]
    if not math.isfinite(cov["radial_pct"]) or cov["radial_pct"] < MIN_COVERAGE_RADIAL_PCT:
        failures.append("low_coverage")
    if cov["cells_visited"] < MIN_CELLS_VISITED:
        failures.append("few_cells")
    if cov["edge_cells"] < MIN_EDGE_CELLS:
        failures.append("few_edge_cells")
    if not math.isfinite(cov["area_span"]) or cov["area_span"] < MIN_AREA_SPAN:
        failures.append("low_area_span")
    if cov["tilt_poses"] < MIN_TILT_POSES:
        failures.append("few_tilted")
    if rms_stereo is not None and (not math.isfinite(rms_stereo)
                                   or rms_stereo > MAX_RMS_STEREO_PX):
        failures.append("high_rms")
    return failures


def next_cell_hint(cov):
    """Index de cellule 3×3 à viser ensuite, ou `None` si tout est couvert.

    Les cellules de BORD d'abord, parce que ce sont elles qui contraignent la
    distorsion — et parce qu'un opérateur laissé à lui-même remplit le centre.
    Ce n'est qu'un conseil : rien ne refuse une pose posée ailleurs.
    """
    cells = [False] * 9 if cov is None else cov["cells"]
    for index in EDGE_CELLS:
        if not cells[index]:
            return index
    return None if all(cells) else 4


def targets():
    """Les seuils, tels quels, pour que l'interface affiche « x sur y ».

    Expédiés plutôt que codés en dur côté frontend : un seuil qui bouge ici ne
    doit pas laisser l'interface annoncer l'ancien.
    """
    return {
        "min_pairs": MIN_PAIRS,
        "recommended_pairs": RECOMMENDED_PAIRS,
        "min_radial_pct": MIN_COVERAGE_RADIAL_PCT,
        "min_cells": MIN_CELLS_VISITED,
        "min_edge_cells": MIN_EDGE_CELLS,
        "min_area_span": MIN_AREA_SPAN,
        "min_tilt_poses": MIN_TILT_POSES,
        "min_tilt_ratio": MIN_TILT_RATIO,
        "max_rms_stereo_px": MAX_RMS_STEREO_PX,
    }

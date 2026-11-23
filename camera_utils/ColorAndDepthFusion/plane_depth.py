"""Profondeur synthétique du plan de la mire, pour le mode rejeu et sa validation.

**Le constat qui rend ce module nécessaire** : les `blaze_N.png` versionnées sont des
images d'**intensité** (le composant `Intensity` de la blaze), pas des cartes de
portée. Il n'existe donc AUCUNE profondeur réelle dans le dépôt, et un rejeu de la
fusion doit la fabriquer. La fabriquer au hasard ne servirait à rien : on obtiendrait
un nuage joli et invérifiable.

L'astuce est de la fabriquer **géométriquement vraie**. La mire est un plan, et
`solvePnP` donne sa pose exacte dans le repère blaze à partir des coins détectés.
On peut donc rendre, pour chaque pixel, la profondeur du plan réel — celle que la
blaze aurait mesurée si elle avait regardé cette scène. Conséquence décisive : le
nuage projeté dans l'image couleur **doit** retomber sur la mire photographiée. La
fusion devient vérifiable au pixel, sans matériel.

Ce module est importé **à la fois** par `depth_replay.py` (le publisher de rejeu) et
par `verify_fusion.py` (le test numérique). C'est ce partage qui fait que le
générateur de rejeu est lui-même validé, plutôt que pris sur parole.

Dépend de cv2 et numpy (`solvePnP`, `fillPoly`). C'est un outil hors ligne, pas le
process aiohttp : la règle « pas d'opencv dans `server.py` » n'est pas concernée.
"""
import numpy as np
import cv2

# `Range` sur la blaze est la profondeur le long de l'AXE OPTIQUE, pas la distance
# radiale au capteur — établi par comparaison pixel à pixel dans blaze_camera.py.
# Tout ce module respecte cette convention : aucune correction en 1/‖rayon‖. S'en
# écarter ferait mentir le rejeu par rapport au vrai capteur, ce qui est le pire
# défaut possible pour un outil de validation.
RANGE_IS_OPTICAL_AXIS_Z = True


def board_object_points(rows, cols, field_size):
    """Points objet de la mire, en mm, dans l'ORDRE de `calibration.py`.

    Doit rester identique à `Calibration.run` : `np.mgrid[0:rows, 0:cols]`. Un ordre
    différent donnerait une pose `solvePnP` retournée ou pivotée, donc un plan faux,
    donc un rejeu faux — sans aucun message d'erreur.
    """
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:rows, 0:cols].T.reshape(-1, 2)
    return objp * float(field_size)


def find_corners(gray, rows, cols):
    """`(trouvé, coins)` — mêmes paramètres de raffinement que `calibration.py`.

    Le `cornerSubPix` (7,7) n'est pas décoratif : sans lui les coins sont au pixel
    entier, ce qui suffirait à masquer un désalignement de quelques pixels — soit
    exactement l'ordre de grandeur qu'on cherche à mesurer.
    """
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 40, 0.001)
    found, corners = cv2.findChessboardCorners(gray, (rows, cols))
    if found:
        corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1), criteria)
    return found, corners


def solve_board_pose(corners, objp, camera_matrix, dist):
    """Pose de la mire dans le repère caméra : `(rvec, tvec)`, translation en mm."""
    ok, rvec, tvec = cv2.solvePnP(objp, corners, camera_matrix, dist)
    if not ok:
        raise RuntimeError("solvePnP a échoué sur cette mire")
    return rvec, tvec


def board_points_in_camera(rvec, tvec, objp):
    """Points 3D de la mire dans le repère caméra, en mm — `X = R·objp + t`."""
    rot, _ = cv2.Rodrigues(rvec)
    return (rot @ objp.T + tvec.reshape(3, 1)).T


def plane_from_pose(rvec, tvec):
    """`(normale, point)` du plan de la mire dans le repère caméra.

    La mire a `z = 0` en espace objet, donc sa normale est la TROISIÈME colonne de la
    rotation, et n'importe quel point du plan convient — on prend `tvec`, qui est
    l'origine de la mire.
    """
    rot, _ = cv2.Rodrigues(rvec)
    normal = rot[:, 2].astype(np.float64)
    point = tvec.reshape(3).astype(np.float64)
    return normal, point


def board_quad_object(rows, cols, field_size, margin_ratio=1.0):
    """Les 4 coins de la surface IMPRIMÉE, en espace objet.

    `findChessboardCorners` ne rend que les coins INTÉRIEURS, et la mire dépasse
    d'**une case entière** au-delà du dernier d'entre eux : un damier à `rows`×`cols`
    coins intérieurs est imprimé en `(rows+1)`×`(cols+1)` cases. C'est une propriété
    de la définition même d'un coin intérieur, pas une particularité de cette mire —
    et `chessboard.pdf` la confirme (9×6 cases pour 8×5 coins).

    Sans cette marge, le rectangle synthétique serait plus petit que la mire visible
    et la comparaison à l'œil serait trompeuse — on croirait à un décalage là où il
    n'y a qu'un cadrage différent. C'est exactement ce qu'un `margin_ratio` de 0,5
    a produit : un nuage à 89 % de la largeur de la mire et 83 % de sa hauteur, pris
    pour un défaut d'étalonnage alors que la reprojection est juste à 6,5 px près.
    Avec 1,0, l'arête tombe sur le **bord de la mire**, un repère visible, au lieu
    de couper une case en deux.
    """
    m = float(field_size) * float(margin_ratio)
    x0, x1 = -m, (rows - 1) * float(field_size) + m
    y0, y1 = -m, (cols - 1) * float(field_size) + m
    return np.array([[x0, y0, 0.0], [x1, y0, 0.0],
                     [x1, y1, 0.0], [x0, y1, 0.0]], np.float32)


def rasterize_plane_depth(width, height, camera_matrix, normal, point,
                          quad_image=None, scale_mm=0.15259, invalid_raw=0,
                          backdrop_mm=None):
    """Carte de portée BRUTE (uint16), dans les unités du capteur.

    Rend exactement ce que `blaze_camera.read_range()` rendrait : des unités à
    l'échelle `scale_mm`, et `invalid_raw` là où il n'y a pas de mesure.

    Hors de la mire, la valeur est **invalide par défaut** — pas un plan de fond.
    C'est délibéré : un fond synthétique remplirait l'écran et masquerait une erreur
    de fusion en donnant au nuage l'air correct. On veut au contraire que le nuage
    soit **exactement un rectangle**, qui doit se poser sur la mire de l'image
    couleur. C'est le maximum de valeur diagnostique. `backdrop_mm` permet d'en
    ajouter un si on veut juger du rendu, mais ce n'est pas le mode de validation.
    """
    fx = float(camera_matrix[0][0])
    fy = float(camera_matrix[1][1]) or fx
    cx = float(camera_matrix[0][2])
    cy = float(camera_matrix[1][2])

    # Rayons de tous les pixels, en une passe vectorisée : d = ((u-cx)/fx, (v-cy)/fy, 1).
    us = (np.arange(width, dtype=np.float64) - cx) / fx
    vs = (np.arange(height, dtype=np.float64) - cy) / fy
    dx = np.broadcast_to(us.reshape(1, width), (height, width))
    dy = np.broadcast_to(vs.reshape(height, 1), (height, width))

    # Intersection rayon/plan : n·(s·d − p0) = 0 → s = (n·p0)/(n·d). Comme d_z = 1,
    # la profondeur SUR L'AXE OPTIQUE valt exactement s — c'est la convention Range.
    n_dot_p = float(np.dot(normal, point))
    denom = normal[0] * dx + normal[1] * dy + normal[2]
    with np.errstate(divide="ignore", invalid="ignore"):
        z_mm = n_dot_p / denom
    # Un plan vu par la tranche donne un denominateur nul : profondeur infinie, donc
    # aucune mesure. Idem pour un plan derrière la caméra.
    valid = np.isfinite(z_mm) & (z_mm > 0)

    if quad_image is not None:
        mask = np.zeros((height, width), np.uint8)
        cv2.fillPoly(mask, [np.round(quad_image).astype(np.int32)], 1)
        inside = mask.astype(bool)
        if backdrop_mm:
            z_mm = np.where(inside, z_mm, float(backdrop_mm))
            valid = valid | ~inside
        else:
            valid &= inside

    raw = np.zeros((height, width), np.uint16)
    scaled = np.zeros_like(z_mm)
    np.divide(z_mm, float(scale_mm), out=scaled, where=valid)
    # Borné à uint16 : au-delà, la valeur reboucle silencieusement et fabrique un
    # relief qui n'existe pas.
    np.clip(scaled, 0, 65535, out=scaled)
    raw[valid] = scaled[valid].astype(np.uint16)
    if invalid_raw:
        raw[~valid] = np.uint16(invalid_raw)
    return raw


def plane_depth_for_pair(blaze_gray, rows, cols, field_size, blaze_matrix,
                         blaze_dist, scale_mm=0.15259, invalid_raw=0,
                         backdrop_mm=None):
    """Chaîne complète pour une image blaze : coins → pose → plan → carte brute.

    Rend `(raw, info)`. `info` porte la pose et les coins, dont `verify_fusion.py` a
    besoin — les recalculer de son côté risquerait de faire diverger les deux.
    """
    height, width = blaze_gray.shape[:2]
    objp = board_object_points(rows, cols, field_size)
    found, corners = find_corners(blaze_gray, rows, cols)
    if not found:
        return None, {"found": False}

    rvec, tvec = solve_board_pose(corners, objp, np.array(blaze_matrix, np.float64),
                                  np.array(blaze_dist, np.float64))
    normal, point = plane_from_pose(rvec, tvec)

    quad_obj = board_quad_object(rows, cols, field_size)
    quad_img, _ = cv2.projectPoints(quad_obj, rvec, tvec,
                                    np.array(blaze_matrix, np.float64),
                                    np.array(blaze_dist, np.float64))
    raw = rasterize_plane_depth(width, height, blaze_matrix, normal, point,
                                quad_image=quad_img.reshape(-1, 2), scale_mm=scale_mm,
                                invalid_raw=invalid_raw, backdrop_mm=backdrop_mm)
    info = {
        "found": True,
        "rvec": rvec,
        "tvec": tvec,
        "corners": corners,
        "objp": objp,
        "points_mm": board_points_in_camera(rvec, tvec, objp),
        "quad_image": quad_img.reshape(-1, 2),
        "valid_px": int((raw != invalid_raw).sum()),
    }
    return raw, info

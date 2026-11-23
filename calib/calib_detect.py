"""Détection de mire et encodage d'aperçu, pour les DEUX publishers.

Pourquoi ce module existe à la racine et non dans `camera_utils/` : il est
importé par `mediamtx_publisher.py` et `depth_publisher.py`, alors que
`camera_utils/ColorAndDepthFusion/calibration.py` est un script hors ligne qui
relit les PNG depuis le disque. Les deux détectent la même mire, mais à des
moments et pour des raisons différentes — ici pour DÉCIDER d'accepter une pose,
là-bas pour résoudre. Partager le fichier coupleraient le chemin temps réel à un
script qui fait `print` et `sys.exit`.

Ce qui est en revanche NON négociable, et vérifié par `test_calib.py` : l'ordre
des coins doit être identique des deux côtés, donc `patternSize` vaut
`(rows, cols)` ici comme dans `Calibration.locate_chessboard_corners` — inverser
les deux donnerait une pose retournée, donc des centroïdes et des aires faux, et
un guidage de couverture qui mentirait à l'opérateur.

`cv2` est importé au niveau module : les deux publishers l'ont déjà. C'est
`server.py` qui ne doit jamais le voir (voir sa docstring, et §4 de
CALIBRATION.md) — d'où le jumeau stdlib `calib_coverage.py`.
"""
import numpy as np
import cv2

# Mêmes paramètres que `Calibration.locate_chessboard_corners` : le sous-pixel
# d'une pose acceptée ici est celui que le solveur retrouvera sur le PNG.
SUBPIX_WINDOW = (7, 7)
SUBPIX_CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 40, 0.001)

# Aperçu : JPEG réduit, PAS le PNG plein cadre.
#
# CALIBRATION.md §6 justifie la socket dédiée par « un PNG plein cadre fait
# ~500 ko » — c'est vrai de l'ARTEFACT écrit sur disque, que `calibration.py`
# relira, et faux de la vignette. À 3 Hz et deux rôles, 500 ko donneraient
# 3 Mo/s pour une image affichée à 640 px de large. La socket dédiée reste
# justifiée (même 300 ko/s n'ont rien à faire dans le broadcast gimbal à 50 Hz),
# mais on ne paie pas le plein cadre pour la regarder.
PREVIEW_MAX_WIDTH = 640
PREVIEW_QUALITY = 70


def detect(gray, rows, cols, subpix=True):
    """Coins de la mire dans une image en niveaux de gris.

    Rend `(ok, corners)` avec `corners` de forme `(rows*cols, 2)` en float32, ou
    `None`. `subpix=False` sert au chemin d'APERÇU : `cornerSubPix` coûte plus
    cher que la détection elle-même et n'apporte rien à un rectangle dessiné à
    640 px de large. Le chemin de CAPTURE, lui, l'active toujours.
    """
    found, corners = cv2.findChessboardCorners(gray, (rows, cols))
    if not found:
        return False, None
    if subpix:
        corners = cv2.cornerSubPix(gray, corners, SUBPIX_WINDOW, (-1, -1),
                                   SUBPIX_CRITERIA)
    return True, np.asarray(corners, np.float32).reshape(-1, 2)


def drift_px(a, b):
    """Plus grand déplacement d'un coin entre deux détections, en pixels.

    C'est la mesure de quasi-simultanéité de CALIBRATION.md §6.2 : les deux
    caméras tournent librement dans deux process sans trigger commun, et une
    mire à 10 cm/s se décale de 3 mm entre les deux prises. On ne peut pas
    mesurer ce décalage entre les caméras (rien ne les relie), mais on peut
    refuser une pose où la mire bougeait — c'est la même protection, prise par
    l'autre bout.

    Rend `inf` si les deux jeux ne se correspondent pas : un appelant qui
    compare des détections de tailles différentes a un bug, et le seuil doit
    alors rejeter, jamais accepter.
    """
    a = np.asarray(a, np.float64).reshape(-1, 2)
    b = np.asarray(b, np.float64).reshape(-1, 2)
    if a.shape != b.shape or a.size == 0:
        return float("inf")
    return float(np.hypot(a[:, 0] - b[:, 0], a[:, 1] - b[:, 1]).max())


def mean_corners(detections):
    """Moyenne de plusieurs détections du même damier immobile.

    §6.2 attend DEUX choses des 3 frames consécutives : la preuve que la mire ne
    bougeait pas (c'est `drift_px`) et un meilleur sous-pixel. La seconde n'est
    acquise que si on moyenne effectivement — saisir trois frames pour n'en
    garder qu'une paierait le coût sans le bénéfice.
    """
    stack = np.stack([np.asarray(d, np.float64).reshape(-1, 2) for d in detections])
    return stack.mean(axis=0).astype(np.float32)


def encode_preview(gray, max_width=PREVIEW_MAX_WIDTH, quality=PREVIEW_QUALITY):
    """Vignette JPEG et facteur d'échelle appliqué.

    Rend `(octets, scale)`. `scale` doit voyager avec l'aperçu : les coins
    dessinés par-dessus sont exprimés dans le repère de la VIGNETTE, et un
    frontend qui supposerait l'échelle 1 les poserait hors de l'image sans que
    rien ne signale l'erreur.
    """
    height, width = gray.shape[:2]
    scale = min(1.0, float(max_width) / float(width)) if width else 1.0
    if scale < 1.0:
        gray = cv2.resize(gray, (int(round(width * scale)), int(round(height * scale))),
                          interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", gray, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("Échec de l'encodage JPEG de l'aperçu")
    return buf.tobytes(), scale


def to_u8(image):
    """Ramène une image de capteur en niveaux de gris 8 bits pour la détection.

    Le Mono16 de l'intensité blaze est réduit par un DÉCALAGE FIXE de 8 bits,
    jamais par une normalisation min/max par frame : le gain varierait alors
    avec le contenu de la scène, donc le sous-pixel de `cornerSubPix` aussi, et
    deux poses de la même session ne seraient plus comparables.
    """
    image = np.asarray(image)
    if image.dtype == np.uint8:
        gray = image
    elif image.dtype == np.uint16:
        gray = (image >> 8).astype(np.uint8)
    else:
        raise TypeError("Format d'image non géré pour la détection : %r" % (image.dtype,))
    if gray.ndim == 3:
        gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
    return gray

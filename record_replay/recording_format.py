"""Constantes et arithmétique du format d'enregistrement — BIBLIOTHÈQUE STANDARD.

Jumeau stdlib de `sensor_recording.py`, dans le même esprit que
`calib_coverage.py` face au solveur d'étalonnage : `server.py` doit pouvoir
nommer le format, lire un manifeste et estimer une taille SANS importer numpy.

`sensor_recording` et `record_session` réexportent ce qui se trouve ici : il n'y
a donc qu'une seule définition de `FORMAT_ID`, et un lecteur de ces modules
continue de les y trouver.
"""

FORMAT_ID = "rayops-recording/1"
MANIFEST_NAME = "session.json"

# Géométries nominales pour l'estimation d'espace et l'auto-test, quand aucune
# caméra n'est ouverte pour les demander.
NOMINAL_RGB = (1280, 1024, 30)
NOMINAL_DEPTH = (640, 480, 20)


def estimate_bytes(seconds, rgb=None, depth=None, rgb_ratio=2.2):
    """Octets attendus pour une session. `rgb`/`depth` : `(w, h, fps)`.

    `rgb_ratio` = taux de compression FFV1 observé sur de l'imagerie réelle.
    Volontairement PESSIMISTE côté garde d'espace disque : l'appelant double
    encore cette estimation avant de refuser de démarrer.
    """
    total = 0.0
    if rgb:
        w, h, fps = rgb
        total += w * h * 3 * fps * seconds / max(rgb_ratio, 1.0)
    if depth:
        w, h, fps = depth
        total += w * h * 2 * fps * seconds
    return int(total)

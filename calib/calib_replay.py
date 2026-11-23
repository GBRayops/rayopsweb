"""Source d'étalonnage REJOUÉE — les dix paires versionnées, sans caméra.

Ce que ce module rend possible : capturer dix poses depuis le navigateur, voir
la grille de couverture se remplir, obtenir le refus documenté, forcer, et
obtenir un VRAI fichier XML résolu par `cv2.stereoCalibrate` — sur un poste qui
n'a ni Jetson, ni blaze, ni acA1300.

Le principe qui rend ça honnête plutôt que maquetté : la source ne court-circuite
rien. Elle rend des images en niveaux de gris comme le ferait un capteur, et
c'est `calib_link.py` qui détecte, contrôle la dérive, moyenne les trois frames
et écrit le PNG — exactement le code qui tournera sur la Jetson. Le seul chemin
qui diffère entre le rejeu et le direct est celui qui produit les pixels.

Deux conséquences délibérées :

  * **le curseur est le `pose_id` attribué par le SERVEUR**, jamais un compteur
    interne. C'est ce qui garantit que `color_3.png` est apparié à `blaze_3.png`
    des deux côtés — deux compteurs indépendants se désynchroniseraient au
    premier rejet de pose, et le solveur produirait alors une extrinsèque
    plausible et fausse, ce qui est le pire mode de défaillance possible ;
  * **les pixels re-servis sont identiques**, donc la dérive de coin mesurée est
    nulle et le contrôle des 3 frames de §6.2 passe *honnêtement*, sans être
    court-circuité. Ce contrôle n'est donc pas exercé par le rejeu : il l'est
    par `test_calib.py`, sur des coins translatés.

Ce que le rejeu NE prouve pas, et qu'il ne faut pas lui faire dire : aucun bruit
de capteur, aucun mouvement, et un écart d'horodatage de ~0 ms par construction
— donc la règle des 60 ms n'est pas exercée ici non plus.
"""
import logging
import os
import time

import cv2

logger = logging.getLogger("calib_replay")

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # racine du dépôt (ce module est dans calib/)
DEFAULT_FIXTURE_DIR = os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion")

# Les deux rôles de `/ws/calib`, et le préfixe de fichier que chacun porte.
# `calibration.py::find_image_pairs` cherche `blaze_N.png` / `color_N.png` ;
# ces noms ne sont donc pas un choix, c'est le format d'entrée du solveur.
ROLE_PREFIX = {"calib_color": "color", "calib_depth": "blaze"}

# Nombre de paires versionnées. Au-delà, la source refuse explicitement plutôt
# que de reboucler : dix poses rejouées deux fois donneraient vingt paires
# identiques, une couverture inchangée et un solveur convaincu d'avoir vingt
# observations indépendantes.
FIXTURE_PAIRS = 10


class FixtureCalibSource:
    """Source d'étalonnage lisant les paires versionnées.

    Implémente le même protocole canard-typé que les sources réelles :
    `describe_device()`, `read_gray_stamped()`, `select_pose()`,
    `enter_calibration_mode()`, `exit_calibration_mode()`.
    """

    def __init__(self, role, fixture_dir=None, pairs=FIXTURE_PAIRS):
        if role not in ROLE_PREFIX:
            raise ValueError("Rôle d'étalonnage inconnu : %r" % (role,))
        self.role = role
        self.prefix = ROLE_PREFIX[role]
        self.fixture_dir = os.path.abspath(fixture_dir or DEFAULT_FIXTURE_DIR)
        self.pairs = int(pairs)
        self._pose = 0
        self._seq = 0
        self._cache = {}
        self._calibrating = False

    # --- Protocole de source ------------------------------------------------

    def describe_device(self):
        gray = self._load(0)
        height, width = (0, 0) if gray is None else gray.shape[:2]
        return {
            "role": self.role,
            # `source: "fixture"` voyage jusqu'à l'interface, qui doit dire
            # « FIXTURE » en toutes lettres : confondre une session rejouée avec
            # une vraie session est l'erreur qui ferait déployer un étalonnage
            # de laboratoire sur une tourelle.
            "source": "fixture",
            "serial": "25579706" if self.role == "calib_depth" else "22474043",
            "model": "fixture:" + os.path.basename(self.fixture_dir),
            "width": width,
            "height": height,
            "pairs": self.pairs,
        }

    def select_pose(self, pose_id):
        """Positionne le curseur sur la paire à servir.

        Rend `False` quand les fixtures sont épuisées — le serveur en fait un
        rejet `exhausted`, affiché tel quel. Reboucler serait pire que refuser.
        """
        if not 0 <= int(pose_id) < self.pairs:
            return False
        self._pose = int(pose_id)
        return True

    def read_gray_stamped(self):
        """`(seq, gray_u8 | None, ts_ms)`.

        Le `seq` avance à chaque appel — c'est ce qui fait que le contrôle des
        trois frames consécutives de `calib_link` accepte la pose — mais les
        PIXELS sont identiques, donc la dérive mesurée est nulle. On rejoue une
        caméra parfaitement immobile, pas une caméra figée.
        """
        gray = self._load(self._pose)
        self._seq += 1
        return self._seq, gray, time.time() * 1000.0

    def enter_calibration_mode(self):
        """Sans objet ici : les `blaze_N.png` versionnées SONT déjà des images
        d'intensité (c'est ce qui les rend inutilisables comme profondeur, et
        c'est tout le point de `plane_depth.py`). Le vrai
        `BlazeCameraCapture.enter_calibration_mode` bascule le composant ; ici
        il n'y a rien à basculer, et c'est précisément pourquoi l'étape H n'est
        pas validable sans matériel."""
        self._calibrating = True
        return True

    def exit_calibration_mode(self):
        self._calibrating = False
        return True

    # --- Interne -------------------------------------------------------------

    def _load(self, index):
        if index in self._cache:
            return self._cache[index]
        path = os.path.join(self.fixture_dir, "%s_%d.png" % (self.prefix, index))
        gray = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
        if gray is None:
            logger.error("Fixture d'étalonnage illisible : %s", path)
        self._cache[index] = gray
        return gray


def count_pairs(fixture_dir=None):
    """Paires complètes réellement présentes sur le disque.

    Le compte n'est pas codé en dur à 10 : un opérateur peut pointer
    `CALIB_FIXTURE_DIR` sur une session enregistrée par `fake_session.py`, qui
    en contient un autre nombre.
    """
    fixture_dir = os.path.abspath(fixture_dir or DEFAULT_FIXTURE_DIR)
    count = 0
    while True:
        pair = [os.path.join(fixture_dir, "%s_%d.png" % (prefix, count))
                for prefix in ROLE_PREFIX.values()]
        if not all(os.path.isfile(p) for p in pair):
            return count
        count += 1

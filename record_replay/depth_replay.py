"""Publie une profondeur SYNTHÉTIQUE vers `/ws/depth`, sans aucune caméra.

Remplace `depth_publisher.py` pour développer et démontrer le recalage
RGB ↔ profondeur sur un poste sans Jetson. Même protocole, même `DepthLink`, même
en-tête 56 octets : rien du chemin réel n'est simulé, seule la SOURCE des mesures
change.

**Pourquoi une profondeur fabriquée plutôt que rejouer un enregistrement** : les
`blaze_N.png` versionnées sont des images d'**intensité**, pas des cartes de portée.
Il n'y a donc aucune profondeur réelle à rejouer dans le dépôt. Mais la mire est un
plan, et `solvePnP` donne sa pose exacte — on peut donc reconstruire la profondeur
que la blaze *aurait* mesurée (voir `camera_utils/ColorAndDepthFusion/plane_depth.py`).

Ce que ça rend possible, et qui est tout l'intérêt : le nuage projeté dans l'image
couleur **doit** retomber sur la mire photographiée de `color_N.png`. Le recalage
devient un critère **binaire**, vérifiable à l'œil et au pixel, sans matériel.

⚠️ **Mutuellement exclusif avec `depth_publisher.py`** — même emplacement de source
côté serveur, qui journalise déjà « Second publisher profondeur annoncé ». C'est la
même exclusion que celle documentée pour `WEBRTC_CAMERA_BACKEND=blaze`.

Dépend de cv2 et numpy (via `plane_depth`), comme les autres outils hors ligne. La
règle « pas d'opencv dans `server.py` » ne concerne pas ce script.

Usage :

    FUSION_REPLAY=1 python server.py          # dans un terminal
    python -m record_replay.depth_replay      # dans un autre
    navigateur -> http://localhost:8080/?fixture=0
"""
import json
import logging
import os
import sys
import time

import numpy as np
import cv2

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # racine du dépôt (ce module est dans record_replay/)
sys.path.insert(0, os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion"))
import plane_depth                                          # noqa: E402
from links.depth_link import DEFAULT_DENSITY, DENSITIES, DepthLink  # noqa: E402

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger("depth_replay")

FIXTURE_DIR = os.environ.get(
    "FUSION_REPLAY_DIR", os.path.join(ROOT, "camera_utils", "ColorAndDepthFusion"))
# Une seule paire, pas de cycle : cycler créerait un problème de synchronisation
# entre l'index de la profondeur émise et celui du PNG servi au navigateur, pour un
# bénéfice nul. L'index est publié par le serveur dans `fusion.replay.pair` pour que
# l'interface ne puisse pas mentir sur ce qu'elle montre.
FIXTURE_PAIR = int(os.environ.get("FUSION_REPLAY_PAIR", "0"))
# Plan de fond synthétique, DÉSACTIVÉ par défaut : il remplirait l'écran et
# masquerait une erreur de recalage en donnant au nuage l'air correct. On veut au
# contraire un rectangle isolé, qui doit se poser sur la mire.
BACKDROP_MM = os.environ.get("FUSION_REPLAY_BACKDROP_MM")

DEPTH_WS_URL = os.environ.get(
    "DEPTH_WS_URL",
    "ws://localhost:%s/ws/depth" % os.environ.get("WEBRTC_PORT", "8080"))
DEPTH_DENSITY = os.environ.get("DEPTH_DENSITY", DEFAULT_DENSITY)
DEPTH_HZ = float(os.environ.get("DEPTH_HZ", "20"))
STATS_EVERY_S = float(os.environ.get("DEPTH_STATS_EVERY_S", "30"))


class FixtureRangeCapture:
    """Expose le contrat que `DepthLink` consomme d'une `BlazeCameraCapture`.

    Ce n'est pas un faux serveur ni un protocole imité : `DepthLink` n'attend
    d'une capture que `read_range()` et `.intrinsics`, et sa méthode `_describe`
    rend déjà `None` quand `describe()` est absent — sa docstring cite
    littéralement « mire de test, capture factice dans un test ». **Le chemin
    fixture est donc déjà prévu dans le code de production**, ce qui est le meilleur
    argument pour cette approche.

    La carte de portée est calculée UNE FOIS au chargement puis réémise avec un
    `seq` croissant : la scène est fixe, recalculer le plan 20 fois par seconde ne
    changerait rien et ne ferait que chauffer le CPU.
    """

    def __init__(self, fixture_dir, pair, backdrop_mm=None):
        calib = self._load_calibration(fixture_dir)
        meta = self._load_metadata(fixture_dir)

        blaze_path = os.path.join(fixture_dir, "blaze_%d.png" % pair)
        if not os.path.exists(blaze_path):
            raise SystemExit("Fixture absente : " + blaze_path)
        blaze = cv2.imread(blaze_path, cv2.IMREAD_GRAYSCALE)

        scale_mm = float(meta.get("blaze_coordinate_scale", 0.15259))
        invalid_raw = int(meta.get("blaze_invalid_data_value", 0) or 0)

        raw, info = plane_depth.plane_depth_for_pair(
            blaze, meta["chessboard_rows"], meta["chessboard_cols"],
            meta["field_size"], calib["blazeCameraMatrix"], calib["blazeDistortion"],
            scale_mm=scale_mm, invalid_raw=invalid_raw,
            backdrop_mm=float(backdrop_mm) if backdrop_mm else None)
        if raw is None:
            raise SystemExit(
                "Mire introuvable dans " + blaze_path + " — impossible d'en "
                "déduire un plan. Choisir une autre paire via FUSION_REPLAY_PAIR.")

        self._raw = raw
        self._seq = 0
        height, width = raw.shape
        valid = int((raw != invalid_raw).sum())
        depths = raw[raw != invalid_raw].astype(np.float64) * scale_mm

        # Les intrinsèques partent dans le `hello` ET dans chaque en-tête de frame.
        # `serial` doit être celui de l'artefact : c'est ce que `server.py` compare
        # pour décider `status: "mismatch"`, et un rejeu qui déclencherait un
        # mismatch n'aurait aucun intérêt pédagogique.
        self.intrinsics = {
            "model": "blaze-101 (rejeu)",
            "serial": str(meta.get("blaze_serial_number", "")),
            "width": int(width),
            "height": int(height),
            "fx": float(calib["blazeCameraMatrix"][0][0]),
            "cx": float(calib["blazeCameraMatrix"][0][2]),
            "cy": float(calib["blazeCameraMatrix"][1][2]),
            "scale_mm": scale_mm,
            "invalid_raw": invalid_raw,
            # Bornes serrées autour du contenu réel : la colorisation automatique du
            # frontend s'y adapte de toute façon, mais des bornes honnêtes évitent de
            # faire croire à une portée matérielle qui n'est pas exercée ici.
            "near_mm": float(depths.min()) if valid else 0.0,
            "far_mm": float(depths.max()) if valid else 1000.0,
            "fps": DEPTH_HZ,
        }

        logger.info(
            "Rejeu paire %d : plan à %.0f mm (%.0f..%.0f), %d px valides sur %d (%.1f %%)",
            pair, float(np.median(depths)) if valid else 0.0,
            self.intrinsics["near_mm"], self.intrinsics["far_mm"],
            valid, width * height, 100.0 * valid / (width * height))
        logger.info("Intrinsèques annoncées : %dx%d fx=%.3f cx=%.3f cy=%.3f scale=%.5f",
                    width, height, self.intrinsics["fx"], self.intrinsics["cx"],
                    self.intrinsics["cy"], scale_mm)

    @staticmethod
    def _load_calibration(fixture_dir):
        names = [f for f in sorted(os.listdir(fixture_dir))
                 if f.startswith("calibration_") and f.endswith(".xml")]
        if not names:
            raise SystemExit("Aucun calibration_*.xml dans " + fixture_dir)
        fs = cv2.FileStorage(os.path.join(fixture_dir, names[0]), cv2.FILE_STORAGE_READ)
        calib = {k: fs.getNode(k).mat()
                 for k in ("blazeCameraMatrix", "blazeDistortion")}
        fs.release()
        if any(v is None for v in calib.values()):
            raise SystemExit("Nœuds blaze manquants dans " + names[0])
        return calib

    @staticmethod
    def _load_metadata(fixture_dir):
        path = os.path.join(fixture_dir, "capture_metadata.json")
        if not os.path.exists(path):
            raise SystemExit("capture_metadata.json absent de " + fixture_dir)
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)

    def read_range(self):
        """`(seq, raw, ts_ms)` — contrat de `BlazeCameraCapture.read_range`.

        `seq` s'incrémente à chaque appel pour que `DepthLink._tx` considère la frame
        comme neuve ; sans ça sa garde anti-doublon n'émettrait jamais rien.
        """
        self._seq += 1
        return self._seq, self._raw, time.time() * 1000.0

    def release(self):
        pass


def main():
    logger.info("Rejeu de profondeur — AUCUNE caméra, plan reconstruit par solvePnP")
    cap = FixtureRangeCapture(FIXTURE_DIR, FIXTURE_PAIR, BACKDROP_MM)
    link = DepthLink(DEPTH_WS_URL, cap, density=DEPTH_DENSITY, hz=DEPTH_HZ)
    link.start()

    last_stats = time.monotonic()
    last_frames = 0
    try:
        while True:
            time.sleep(1.0)
            now = time.monotonic()
            if now - last_stats < STATS_EVERY_S:
                continue
            stats = link.stats
            frames = stats["frames"] - last_frames
            elapsed = now - last_stats
            last_stats, last_frames = now, stats["frames"]
            if frames:
                logger.info("Rejeu : %.1f fps, densité %s %s, %d abonné(s)",
                            frames / elapsed, stats["density"],
                            DENSITIES[stats["density"]], stats["subscribers"])
            else:
                logger.info("Rejeu : aucune émission (%d abonné(s) — le toggle « nuage "
                            "de points » du HUD est-il allumé ?)", stats["subscribers"])
    except KeyboardInterrupt:
        logger.info("Arrêt demandé")
    finally:
        link.stop()
        cap.release()


if __name__ == "__main__":
    main()

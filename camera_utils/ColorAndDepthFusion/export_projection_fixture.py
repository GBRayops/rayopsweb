"""Exporte la fixture de projection consommée par le test frontend.

`python camera_utils/ColorAndDepthFusion/export_projection_fixture.py`

Aucun matériel. Écrit `frontend/src/lib/__fixtures__/fusion_projection.json`,
qui contient le bloc `fusion` RÉEL (tel que `FusionCalibration.to_json()`
l'expédie) et des centaines de correspondances profondeur → pixel couleur
calculées par `cv2.projectPoints`.

**Pourquoi ce détour.** `verify_fusion.py` est structurellement AVEUGLE à la
distorsion : supprimer entièrement le modèle de la projection ne change son
résultat que de 6,2 à 6,4 px, parce que les dix mires occupent les rayons où le
modèle ne déplace que ~3 px, noyés sous les 6,5 px d'erreur propre de
l'étalonnage. Le seul contrôle qui verrouille réellement la distorsion est une
comparaison à `cv2.projectPoints` sur des points RÉPARTIS DANS TOUTE L'IMAGE,
là où le modèle prédit jusqu'à −82 px. C'est exactement ce que produit ce
script, et c'est pourquoi la fixture est générée ici plutôt qu'écrite à la main :
le frontend n'a ainsi jamais besoin de Python, mais il est confronté à la vérité
d'OpenCV.

Le script REFUSE d'écrire une fixture qui ne solliciterait pas la distorsion :
une fixture molle donnerait un test vert sur une implémentation fausse.
"""
import hashlib
import io
import json
import os
import sys

import numpy as np
import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, REPO)

from calib import fusion_calibration  # noqa: E402  (après sys.path)

OUT_DIR = os.path.join(REPO, "frontend", "src", "lib", "__fixtures__")
OUT_PATH = os.path.join(OUT_DIR, "fusion_projection.json")

# Grille sur TOUTE la trame blaze, pas seulement le centre : ce sont les points
# périphériques qui verrouillent la distorsion.
GRID = 16
DISTANCES_MM = (400.0, 650.0, 1200.0, 3000.0)

# En deçà, la fixture ne testerait pas la distorsion et le test serait décoratif.
MIN_DISTORTION_SPREAD_PX = 30.0
# Rayon maximal RÉELLEMENT observé par l'étalonnage (les coins de mire détectés
# couvrent 10 à 483 px, médiane 173 px). Au-delà, le modèle de distorsion est
# EXTRAPOLÉ : c'est là qu'une implémentation fausse diverge, et c'est donc la
# seule zone où le test a une valeur discriminante. Le champ de la blaze étant
# plus étroit que celui de la couleur, les points de profondeur ne peuvent pas
# dépasser ~653 px de rayon — le coin de l'image (819 px) reste hors d'atteinte.
LARGE_RADIUS_PX = 483.0
MIN_LARGE_RADIUS_CASES = 50


def load_block():
    """Le bloc `fusion` tel qu'il circule sur `/ws/depth`.

    On passe par le VRAI chargeur plutôt que de relire le XML à la main : la
    fixture doit confronter le frontend au format qu'il recevra en production,
    pas à une paraphrase.
    """
    calib = fusion_calibration.load(env_file=None, env_dir=None, blaze_serial=None)
    if calib.status not in ("ok", "degraded"):
        raise SystemExit("Étalonnage inutilisable : %s (%s)" % (calib.status, calib.detail))
    block = calib.to_json()
    if block["status"] != "ok":
        raise SystemExit("Étalonnage %s — fixture impossible." % block["status"])
    return calib.path, block


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def project(points_mm, rvec, tvec, K, D):
    px, _ = cv2.projectPoints(points_mm, rvec, tvec, K, D)
    return px.reshape(-1, 2)


def main():
    path, block = load_block()

    color = block["color"]
    depth = block["depth"]
    ext = block["extrinsics"]

    K = np.array([[color["fx"], 0.0, color["cx"]],
                  [0.0, color["fy"], color["cy"]],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.array(color["dist"], dtype=np.float64).reshape(1, 5)
    R = np.array(ext["rotation"], dtype=np.float64)
    t = np.array(ext["translation_mm"], dtype=np.float64).reshape(3, 1)
    rvec, _ = cv2.Rodrigues(R)

    # Déprojection blaze : pixel + portée -> point 3D en mm, convention OpenCV.
    # `blazeDistortion` est nul par construction, donc pas de correction ici —
    # ce qui est aussi ce que fait la boucle du frontend.
    bw = depth["width"] or 640
    bh = depth["height"] or 480
    bfx, bfy = depth["fx"], depth["fy"]
    bcx, bcy = depth["cx"], depth["cy"]

    cases = []
    dropped = 0
    for gy in range(GRID):
        v = (gy + 0.5) * bh / GRID
        for gx in range(GRID):
            u = (gx + 0.5) * bw / GRID
            for z in DISTANCES_MM:
                xb = (u - bcx) * z / bfx
                yb = (v - bcy) * z / bfy
                pts = np.array([[xb, yb, z]], dtype=np.float64).reshape(-1, 1, 3)
                uv = project(pts, rvec, t, K, D)[0]
                uv0 = project(pts, rvec, t, K, np.zeros((1, 5)))[0]
                # Hors de l'image couleur : aucun pixel n'existe, et un test qui
                # les inclurait vérifierait une extrapolation que le rendu ne fait
                # jamais.
                if not (0 <= uv[0] < color["width"] and 0 <= uv[1] < color["height"]):
                    dropped += 1
                    continue
                cases.append({
                    "depth_px": [round(float(u), 6), round(float(v), 6)],
                    "depth_mm": float(z),
                    "point_mm": [float(xb), float(yb), float(z)],
                    "color_px": [float(uv[0]), float(uv[1])],
                    "color_px_no_distortion": [float(uv0[0]), float(uv0[1])],
                })

    if not cases:
        raise SystemExit("Aucun cas retenu — la grille ne tombe pas dans l'image couleur.")

    # --- Garde-fous sur la VALEUR du jeu de cas ---
    spread = max(
        max(abs(c["color_px"][0] - c["color_px_no_distortion"][0]),
            abs(c["color_px"][1] - c["color_px_no_distortion"][1]))
        for c in cases)
    if spread <= MIN_DISTORTION_SPREAD_PX:
        raise SystemExit(
            "La fixture ne sollicite pas la distorsion (écart max %.2f px <= %.1f). "
            "Un test bâti dessus serait vert sur une implémentation fausse."
            % (spread, MIN_DISTORTION_SPREAD_PX))

    cx0 = color["width"] / 2.0
    cy0 = color["height"] / 2.0
    large = sum(1 for c in cases
                if ((c["color_px"][0] - cx0) ** 2 + (c["color_px"][1] - cy0) ** 2) ** 0.5
                > LARGE_RADIUS_PX)
    if large < MIN_LARGE_RADIUS_CASES:
        raise SystemExit(
            "Seulement %d cas au-delà de %.0f px de rayon (minimum %d) : la fixture "
            "ne couvre plus la périphérie, où le modèle est extrapolé."
            % (large, LARGE_RADIUS_PX, MIN_LARGE_RADIUS_CASES))

    # --- Contrôles négatifs ---
    # Chaque perturbation est une faute RÉELLE, déjà commise ailleurs sur ce genre
    # de chantier. On enregistre l'ampleur qu'elle produit pour que le test
    # frontend puisse exiger que SA propre implémentation, saisie de la même
    # perturbation, s'écarte d'au moins autant — sans quoi il passerait aussi sur
    # une implémentation qui recopierait bêtement la fixture.
    pts_all = np.array([c["point_mm"] for c in cases], dtype=np.float64).reshape(-1, 1, 3)
    ref = np.array([c["color_px"] for c in cases], dtype=np.float64)

    def max_dev(px):
        return float(np.max(np.linalg.norm(px - ref, axis=1)))

    rvec_T, _ = cv2.Rodrigues(R.T)
    R_inv = R.T
    t_inv = -R.T @ t
    rvec_inv, _ = cv2.Rodrigues(R_inv)

    negatives = {
        "rotation_transposed_max_px": max_dev(project(pts_all, rvec_T, t, K, D)),
        "extrinsics_inverted_max_px": max_dev(project(pts_all, rvec_inv, t_inv, K, D)),
        "translation_in_metres_max_px": max_dev(project(pts_all, rvec, t / 1000.0, K, D)),
        "translation_negated_max_px": max_dev(project(pts_all, rvec, -t, K, D)),
        "points_in_metres_max_px": max_dev(project(pts_all / 1000.0, rvec, t, K, D)),
        "no_distortion_max_px": max_dev(
            np.array([c["color_px_no_distortion"] for c in cases], dtype=np.float64)),
    }

    fixture = {
        "generated_by": os.path.basename(__file__),
        "calibration_path": os.path.relpath(path, REPO).replace(os.sep, "/"),
        "calibration_sha256": sha256(path),
        "distortion_spread_max_px": round(spread, 4),
        "large_radius_cases": large,
        "dropped_out_of_frame": dropped,
        "fusion": block,
        "cases": cases,
        "negative_controls": {k: round(v, 4) for k, v in negatives.items()},
    }

    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)
    # Écriture en LF explicite : le dépôt mélange déjà CRLF (l'artefact) et LF,
    # et un JSON qui change de fins de ligne d'une plateforme à l'autre produit
    # un diff de tout le fichier sans qu'aucune valeur n'ait bougé.
    with io.open(OUT_PATH, "w", encoding="utf-8", newline="\n") as fh:
        json.dump(fixture, fh, ensure_ascii=False, indent=1, sort_keys=False)
        fh.write("\n")

    print("Fixture écrite : %s" % os.path.relpath(OUT_PATH, REPO))
    print("  étalonnage      : %s" % fixture["calibration_path"])
    print("  cas             : %d (%d hors cadre écartés)" % (len(cases), dropped))
    print("  dont rayon>%.0fpx: %d" % (LARGE_RADIUS_PX, large))
    print("  effet distorsion: %.2f px au maximum" % spread)
    print("  contrôles négatifs (px d'écart maximal) :")
    for k, v in negatives.items():
        print("    %-32s %10.2f" % (k, v))


if __name__ == "__main__":
    main()

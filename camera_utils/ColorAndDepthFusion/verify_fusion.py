"""Validation numérique de la chaîne de fusion, sur les paires versionnées.

`python camera_utils/ColorAndDepthFusion/verify_fusion.py`

Aucun matériel. Pour chaque paire d'images du dépôt :

  1. détection des coins de la mire dans l'image blaze et dans l'image couleur ;
  2. `solvePnP` côté blaze → pose de la mire → points 3D dans le repère blaze
     (via `plane_depth.py`, LE MÊME module que le publisher de rejeu) ;
  3. `cv2.projectPoints(points, rotation, translation, colorK, colorDist)` →
     pixels couleur prédits ;
  4. comparaison aux coins réellement détectés dans l'image couleur.

**Ce que ce test mesure, et ce qu'il ne mesure pas.** Ces dix paires sont
exactement celles sur lesquelles l'étalonnage a été résolu. Le test mesure donc la
COHÉRENCE DE REPROJECTION de la chaîne, pas la capacité de l'étalonnage à
généraliser. La couverture radiale des données est de 55,9 % et une seule cellule
sur neuf de l'image a été visitée : la distorsion est extrapolée sur tout le reste
du champ, où le modèle doit prédire une correction bien plus grande que tout ce que
les données ont montré. Un résultat vert ici ne veut donc PAS dire que la fusion
sera bonne dans les coins de l'image.

Ce qu'il attrape, en revanche, et c'est sa raison d'être : toute inversion de sens
de l'extrinsèque, toute transposition de matrice, toute confusion ligne/colonne,
toute erreur d'unité (m au lieu de mm) et toute omission de la distorsion. Ces
fautes produisent des écarts de plusieurs centaines de pixels, pas de quelques-uns.
"""
import argparse
import os
import sys

import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import plane_depth
from calibration import Calibration, METADATA_FILENAME

HERE = os.path.dirname(os.path.abspath(__file__))

# Seuils calés sur la MESURE, pas sur un vœu. Les valeurs observées sur l'artefact
# versionné sont imprimées par ce script ; la marge est modeste et volontairement
# serrée, pour que le test reste sensible. Les modes de panne qu'il vise (signe,
# transposition, unité, distorsion oubliée) donnent des centaines de pixels et
# seraient détectés même avec un seuil dix fois plus large.
MAX_RMS_PX = 8.0
MAX_ERROR_PX = 16.0


def load_calibration(image_dir=HERE):
    path_candidates = [f for f in sorted(os.listdir(image_dir))
                       if f.startswith("calibration_") and f.endswith(".xml")]
    if not path_candidates:
        raise SystemExit("Aucun calibration_*.xml dans " + image_dir)
    if len(path_candidates) != 1:
        raise SystemExit("Un seul calibration_*.xml attendu dans " + image_dir)
    path = os.path.join(image_dir, path_candidates[0])
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    calib = {
        "colorCameraMatrix": fs.getNode("colorCameraMatrix").mat(),
        "colorDistortion": fs.getNode("colorDistortion").mat(),
        "blazeCameraMatrix": fs.getNode("blazeCameraMatrix").mat(),
        "blazeDistortion": fs.getNode("blazeDistortion").mat(),
        "rotation": fs.getNode("rotation").mat(),
        "translation": fs.getNode("translation").mat(),
    }
    fs.release()
    missing = [k for k, v in calib.items() if v is None]
    if missing:
        raise SystemExit("Nœuds manquants dans " + path + " : " + ", ".join(missing))
    return os.path.basename(path), calib


def load_metadata(image_dir=HERE):
    import json
    with open(os.path.join(image_dir, METADATA_FILENAME), "r", encoding="utf-8") as f:
        return json.load(f)


def distortion_report(calib, board_errors, image_shape=(1280, 1024), sample=True):
    """Ce que le test ci-dessus NE peut PAS voir : la distorsion.

    Mesuré : les dix mires occupent des rayons de 10 à 483 px, de médiane 173 px.
    À 173 px le modèle ne déplace que ~3 px, ce qui disparaît sous les ~6,5 px
    d'erreur propre de l'étalonnage. Conséquence contre-intuitive et vérifiée :
    **supprimer complètement la distorsion de la projection ne change pas le
    résultat du test par mire** (6,4 px au lieu de 6,2 px sur la paire 0).

    Il ne faut donc surtout pas conclure que la distorsion est négligeable : sur la
    trame complète elle déplace de plusieurs dizaines de pixels. Cette section le
    quantifie sur une grille synthétique couvrant tout le champ, pour que la limite
    du test soit visible dans sa propre sortie plutôt que dans un commentaire.

    Le contrôle qui verrouille réellement l'implémentation de la distorsion est le
    test frontend contre `cv2.projectPoints` sur des points répartis dans TOUTE
    l'image (fixture `fusion_projection.json`), pas celui-ci.
    """
    K = np.array(calib["colorCameraMatrix"], np.float64)
    D = np.array(calib["colorDistortion"], np.float64).reshape(1, -1)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]

    # Grille de points 3D à 1 m couvrant la trame 1280x1024, déprojetée depuis les
    # pixels pour être sûr de balayer tous les rayons, bords compris.
    zs = 1000.0
    us, vs = np.meshgrid(np.linspace(0, image_shape[0], 17), np.linspace(0, image_shape[1], 13))
    pts = np.stack([(us.ravel() - cx) * zs / fx,
                    (vs.ravel() - cy) * zs / fy,
                    np.full(us.size, zs)], axis=1)

    zero = np.zeros((1, 5), np.float64)
    with_d, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), K, D)
    without, _ = cv2.projectPoints(pts, np.zeros(3), np.zeros(3), K, zero)
    delta = np.linalg.norm(with_d.reshape(-1, 2) - without.reshape(-1, 2), axis=1)

    radii = np.hypot(us.ravel() - cx, vs.ravel() - cy)
    print("  Sensibilité à la distorsion (grille synthétique, trame complète) :")
    print("    déplacement du modèle : médiane %.1f px, max %.1f px (au rayon %.0f px)"
          % (np.median(delta), delta.max(), radii[int(np.argmax(delta))]))
    if sample:
        print("    or les mires n'occupent que des rayons <= 483 px (médiane 173 px),")
        print("    où le déplacement reste sous ~3 px — donc noyé dans les %.1f px"
              % float(np.sqrt((board_errors ** 2).mean())))
        print("    d'erreur propre de l'étalonnage. LE TEST PAR MIRE CI-DESSUS EST DONC")
        print("    AVEUGLE À LA DISTORSION : c'est la fixture frontend, comparée à")
        print("    cv2.projectPoints sur toute l'image, qui verrouille ce morceau.")
    else:
        print("    Contrôler aussi la projection sur toute la trame avec les tests frontend.")
    print()
    if delta.max() < 20.0:
        # Si ce jour arrive, c'est que les coefficients ont changé du tout au tout et
        # que les avertissements de l'interface sur la dérive aux bords sont à revoir.
        print("    ATTENTION : la distorsion est devenue marginale (< 20 px) — les")
        print("    avertissements de dérive aux bords ne sont peut-être plus justifiés.")


def check_quad_extent(rows, cols, field_size):
    """Le quad synthétique doit couvrir la mire IMPRIMÉE entière.

    Invariant d'espace objet, sans image et sans seuil : un damier à `rows`×`cols`
    coins intérieurs est imprimé en `(rows+1)`×`(cols+1)` cases, donc le quad doit
    mesurer exactement ça. Ce contrôle existe parce qu'un `margin_ratio` de 0,5 a
    fait passer un nuage 12 % trop petit pour un défaut d'étalonnage — un mode de
    panne invisible pour la reprojection des coins, qui ne dépend pas du cadrage.
    """
    quad = plane_depth.board_quad_object(rows, cols, field_size)
    width = float(quad[:, 0].max() - quad[:, 0].min())
    height = float(quad[:, 1].max() - quad[:, 1].min())
    want_w = (rows + 1) * float(field_size)
    want_h = (cols + 1) * float(field_size)
    ok = abs(width - want_w) < 1e-3 and abs(height - want_h) < 1e-3
    print("  quad de la mire : %.0f x %.0f mm pour %d x %d cases attendues "
          "(%.0f x %.0f mm) — %s"
          % (width, height, rows + 1, cols + 1, want_w, want_h,
             "OK" if ok else "ÉCART"))
    if not ok:
        print("    Le rectangle synthétique ne coïncide pas avec la mire imprimée :")
        print("    le nuage paraîtra décalé en taille à l'écran, et on cherchera")
        print("    un défaut d'étalonnage là où il n'y en a pas. Voir")
        print("    plane_depth.board_quad_object.")
    return ok


def main(argv=None):
    parser = argparse.ArgumentParser(description="Vérifier la chaîne de fusion sur les paires capturées.")
    parser.add_argument("--image-dir", default=HERE, help="paires et artefact (défaut : échantillon versionné)")
    args = parser.parse_args(argv)
    image_dir = os.path.realpath(args.image_dir)
    name, calib = load_calibration(image_dir)
    meta = load_metadata(image_dir)
    rows = meta["chessboard_rows"]
    cols = meta["chessboard_cols"]
    field = meta["field_size"]
    scale_mm = meta.get("blaze_coordinate_scale", 0.15259)

    print("Vérification de la chaîne de fusion")
    print("  étalonnage : " + name)
    print("  mire       : %dx%d, %g mm" % (rows, cols, field))
    print()
    print("  paire   coins   RMS px   max px   dist. mire")
    print("  " + "-" * 46)

    all_errors = []
    per_pair = []
    for pair_index, blaze_path, color_path in Calibration(image_dir).find_image_pairs():
        index = pair_index + 1

        blaze = cv2.imread(blaze_path, cv2.IMREAD_GRAYSCALE)
        color = cv2.imread(color_path, cv2.IMREAD_GRAYSCALE)

        raw, info = plane_depth.plane_depth_for_pair(
            blaze, rows, cols, field, calib["blazeCameraMatrix"],
            calib["blazeDistortion"], scale_mm=scale_mm)
        if not info["found"]:
            print("  %5d   mire introuvable côté blaze" % (index - 1))
            continue

        found_color, color_corners = plane_depth.find_corners(color, rows, cols)
        if not found_color:
            print("  %5d   mire introuvable côté couleur" % (index - 1))
            continue

        # LE calcul que le frontend devra reproduire. `rotation`/`translation` vont
        # de la blaze vers la couleur, et `translation` est en millimètres — comme
        # `points_mm`. Mélanger m et mm ici donnerait un décalage de plusieurs
        # centaines de pixels, ce que les seuils attrapent immédiatement.
        projected, _ = cv2.projectPoints(
            info["points_mm"].astype(np.float64),
            calib["rotation"], calib["translation"],
            calib["colorCameraMatrix"], calib["colorDistortion"])

        predicted = projected.reshape(-1, 2)
        observed = color_corners.reshape(-1, 2)
        errors = np.linalg.norm(predicted - observed, axis=1)
        rms = float(np.sqrt((errors ** 2).mean()))
        worst = float(errors.max())
        all_errors.append(errors)
        per_pair.append((index - 1, rms, worst))

        depth_mm = float(np.median(info["points_mm"][:, 2]))
        print("  %5d   %5d   %6.2f   %6.2f   %7.0f mm"
              % (index - 1, len(observed), rms, worst, depth_mm))

    if not all_errors:
        raise SystemExit("Aucune paire exploitable — fixtures absentes ?")

    stacked = np.concatenate(all_errors)
    global_rms = float(np.sqrt((stacked ** 2).mean()))
    global_max = float(stacked.max())

    print("  " + "-" * 46)
    print("  global  %5d   %6.2f   %6.2f" % (len(stacked), global_rms, global_max))
    print()

    # Contrôle de cohérence du générateur de rejeu lui-même : la carte de portée
    # doit contenir un rectangle plein. Une carte vide voudrait dire que le quad
    # projeté tombe hors image (donc une pose fausse) sans que la reprojection des
    # coins, elle, s'en aperçoive.
    print("  pixels valides dans la dernière carte de rejeu : %d (%.1f %%)"
          % (info["valid_px"], 100.0 * info["valid_px"] / raw.size))
    quad_ok = check_quad_extent(rows, cols, field)
    print()

    distortion_report(calib, np.concatenate([e.reshape(-1) for e in all_errors]),
                      color.shape[::-1], image_dir == os.path.realpath(HERE))

    ok = global_rms < MAX_RMS_PX and global_max < MAX_ERROR_PX and quad_ok
    if ok:
        print("  RÉSULTAT : OK (rms %.2f < %.1f, max %.2f < %.1f)"
              % (global_rms, MAX_RMS_PX, global_max, MAX_ERROR_PX))
        print()
        print("  Rappel : ces paires sont celles qui ont SERVI à l'étalonnage.")
        print("  Ce vert mesure la cohérence")
        print("  de la chaîne, pas la qualité de la généralisation.")
        return 0

    print("  RÉSULTAT : ÉCHEC (rms %.2f / seuil %.1f, max %.2f / seuil %.1f)"
          % (global_rms, MAX_RMS_PX, global_max, MAX_ERROR_PX))
    print()
    print("  Un écart de plusieurs centaines de pixels indique typiquement :")
    print("    - une extrinsèque inversée (couleur → blaze au lieu de blaze → couleur)")
    print("    - une matrice de rotation transposée")
    print("    - des points en mètres alors que la translation est en millimètres")
    print("    - la distorsion oubliée dans la projection")
    return 1


if __name__ == "__main__":
    raise SystemExit(main())

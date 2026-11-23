"""
This sample demonstrates how to calibrate a system consisting of a Basler GigE color camera
and a Basler blaze camera, using chessboard image pairs previously captured with
capture_images.py.

The project consists of three files:
 - capture_images.py: connects to the cameras and saves chessboard image pairs to disk.
 - calibration.py (this file): performs the calibration offline, from the saved images and
   the metadata file written by capture_images.py. No camera connection is required.
 - fusion.py: uses the resulting calibration file to fuse color and depth data.

Run capture_images.py first to take 10 to 15 images of a chessboard, covering the whole field
of view of both cameras. A suitable chessboard is provided with this sample. This should be
printed as DIN A3 (297 x 420 mm), so that the squares have a side length of 40 mm each. If the
side length of the squares in your printout is different, adjust the specified size in
capture_images.py before capturing. Then run this script to perform the calibration.

The application note "Merging Color Data of Basler 2D Cameras with Basler blaze Depth Data"
(AW001665) explains how by combining a 3D camera with a 2D color camera, depth values can be
displayed in true RGB colors. For more information and to download the application note,
visit: https://www.baslerweb.com/blaze-rgbd
"""

import argparse
import datetime
import glob
import io
import json
import math
import os
import re
import sys

# This is used for reshaping the image buffers.
import numpy as np

# This is used for image processing.
import cv2

from calibration_paths import default_image_dir, require_writable_directory

# Deliberately NOT imported from capture_images: that module imports harvesters at
# module level, so importing it would make this script -- which is documented above as
# requiring no camera connection -- fail on any machine without the GenICam stack
# installed. Duplicating one filename constant is much cheaper than that coupling.
METADATA_FILENAME = "capture_metadata.json"

# Schema version of the calibration artifact. Bump whenever a node is renamed or its
# meaning changes; fusion_calibration.py (the consumer) keys its compatibility on it.
SCHEMA_VERSION = 1

# Minimum image pairs accepted for a solve. The vendor note asks for 10 to 15; the
# original sample accepted 2, which is nonsense for 9 intrinsic plus 6 extrinsic
# degrees of freedom -- it produces a numerically "successful" but meaningless result.
MIN_PAIRS = 8
RECOMMENDED_PAIRS = 10

# Radial coverage below which the distortion model is being extrapolated far beyond
# the data. See the coverage discussion in CALIBRATION.md section 2: the artifact
# shipped with this repository sits at 55.9 %, and its k1/k2 have to predict an 82 px
# correction at radius 744 px while the data never went past radius 483 px, where the
# model moves a point by about 3 px.
MIN_COVERAGE_RADIAL_PCT = 60.0

# The three thresholds the coverage guard adds to the radial one. They are not
# invented here: CALIBRATION.md section 6 already specifies them as the Phase 2
# coverage guidance, and this guard is that guidance applied offline.
#
#   - cells: a 3x3 occupancy grid marked by each board centroid. Nine boards in the
#     middle cell constrain nothing about k1/k2, which is exactly how the current
#     artifact was produced (1 cell out of 9).
#   - edge cells: visiting the border of the frame is the only thing that puts data
#     where the distortion is large.
#   - area span: the ratio between the largest and smallest apparent board. Without
#     it, fx and the board distance trade off against each other freely.
#   - tilt: at least two poses seen clearly off-axis. Without them the board
#     plane is nearly parallel to the sensor in every view, and fx/cx are only
#     weakly separated from the board's distance and lateral offset.
MIN_CELLS_VISITED = 5
MIN_EDGE_CELLS = 2
MIN_AREA_SPAN = 2.5
MIN_TILT_POSES = 2

# A pose counts as tilted when two OPPOSITE EDGES of the board quad differ in
# length by more than this ratio. Deliberately not the diagonal ratio, which is
# the obvious choice and the wrong one: a board tilted about one of its own axes
# keeps both diagonals equal, so a diagonal test is blind to exactly the case an
# operator produces most often. Measured on the ten reference pairs, the edge
# ratio separates them cleanly (0: 1.04 flat, 4: 1.27 tilted) where the diagonal
# ratio does not (0: 1.005, 4: 1.036 -- both look flat).
MIN_TILT_RATIO = 1.15

# Stereo RMS above which the artifact is not fit to ship. TWIN of
# fusion_calibration.MAX_RMS_STEREO_PX -- change both. The duplication is the choice
# already made for METADATA_FILENAME above: server.py must not end up importing
# camera_utils, which would drag cv2 into the aiohttp process.
MAX_RMS_STEREO_PX = 1.5

# Fallback for Scan3dCoordinateScale when the capture metadata predates its recording.
# 0.15259 = 10000/65535, i.e. full uint16 scale over 10 m -- established by pixel-wise
# comparison of Mono16 and Coord3D_ABC32f frames; see the blaze_camera.py docstring.
DEFAULT_BLAZE_COORDINATE_SCALE = 0.15259


class Calibration:
    def __init__(self, image_dir=None, force=False):
        self.image_dir = os.path.abspath(image_dir or default_image_dir())
        self.force = bool(force)
        self.metadata = self.load_metadata()

    def load_metadata(self):
        path = os.path.join(self.image_dir, METADATA_FILENAME)
        if not os.path.exists(path):
            raise FileNotFoundError(
                "Capture metadata not found at '" + path + "'.\n"
                "Run capture_images.py first to capture chessboard images.")
        with open(path, "r") as f:
            return json.load(f)

    def find_image_pairs(self):
        # Find all blaze_N.png / color_N.png pairs in the image directory, sorted by index.
        blaze_files = glob.glob(os.path.join(self.image_dir, "blaze_*.png"))

        pairs = []
        for blaze_path in blaze_files:
            match = re.search(r"blaze_(\d+)\.png$", os.path.basename(blaze_path))
            if not match:
                continue
            idx = match.group(1)
            color_path = os.path.join(self.image_dir, "color_" + idx + ".png")
            if os.path.exists(color_path):
                pairs.append((int(idx), blaze_path, color_path))

        pairs.sort(key=lambda p: p[0])
        return pairs

    def locate_chessboard_corners(self, gray):
        # Find the chess board corners.
        criteria = (cv2.TERM_CRITERIA_EPS +
                    cv2.TERM_CRITERIA_COUNT, 40, 0.001)
        ret, corners = cv2.findChessboardCorners(
            gray, (self.metadata["chessboard_rows"], self.metadata["chessboard_cols"]))

        if ret == True:
            corners = cv2.cornerSubPix(
                gray, corners, (7, 7), (-1, -1), criteria)

        return ret, corners

    def color_calibration(self, obj_points, color_points, color_shape):
        rms, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_points, color_points,
                                                           color_shape, None, None,
                                                           flags= (cv2.CALIB_FIX_ASPECT_RATIO | cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3))
        print('Reprojection error color camera:', rms)

        # The RMS is returned, not just printed: it is the only number that lets a
        # consumer refuse a bad calibration instead of silently fusing with it.
        return mtx, dist, rms

    def blaze_calibration(self):
        f = self.metadata["blaze_focal_length"]
        cx = self.metadata["blaze_principal_point_u"]
        cy = self.metadata["blaze_principal_point_v"]

        mtx = np.zeros((3, 3), np.float32)
        mtx[0, 0] = f
        mtx[0, 2] = cx
        mtx[1, 1] = f
        mtx[1, 2] = cy
        mtx[2, 2] = 1

        dist = np.zeros((1, 5), np.float32)

        return mtx, dist

    def stereo_calibration(self, obj_points, color_points, color_camera_matrix,
                           color_dist, color_shape, blaze_points, blaze_camera_matrix, blaze_dist):
        # Calculate transformation between the two cameras.
        #
        # Argument order matters and is the single most misread thing in this file:
        # the blaze is camera 1 and the color camera is camera 2, so the resulting
        # rotation/translation map a point FROM the blaze frame INTO the color frame,
        #     X_color = rotation * X_blaze + translation
        # with translation in MILLIMETRES (because objp is scaled by field_size, in mm).
        # fusion.py relies on exactly this orientation when it calls projectPoints.
        rms, new_mtxL, distL, new_mtxR, distR, rot, trns, emat, fmat = cv2.stereoCalibrate(
                    obj_points, \
                    blaze_points, \
                    color_points, \
                    blaze_camera_matrix, \
                    blaze_dist, \
                    color_camera_matrix, \
                    color_dist, \
                    color_shape)
        print('Reprojection error stereo setup:', rms)

        return rot, trns, rms

    def coverage(self, color_points, color_camera_matrix, color_shape):
        """How much of the color image the chessboard actually visited.

        This is not a nicety. The distortion coefficients are only constrained where
        corners were observed; everywhere else the model extrapolates. Recording the
        coverage alongside the coefficients is what allows the interface to warn that
        the fusion will drift at the frame edges instead of letting the operator
        conclude that the code is broken.

        Pure numpy, no solvePnP: these are 2D image statistics only.
        """
        width, height = color_shape
        cx = float(color_camera_matrix[0, 2])
        cy = float(color_camera_matrix[1, 2])

        all_corners = np.concatenate([p.reshape(-1, 2) for p in color_points], axis=0)
        x_min, y_min = all_corners.min(axis=0)
        x_max, y_max = all_corners.max(axis=0)

        # Radial coverage is measured from the principal point, not from the image
        # centre, because the distortion model is itself centred on the principal
        # point -- that is the radius its polynomial is a function of.
        radii = np.hypot(all_corners[:, 0] - cx, all_corners[:, 1] - cy)
        corner_radius = max(
            math.hypot(x - cx, y - cy)
            for x in (0.0, float(width))
            for y in (0.0, float(height))
        )
        radial_pct = 100.0 * float(radii.max()) / corner_radius if corner_radius else 0.0

        # 3x3 occupancy, marked by each board's centroid. Visiting edge cells is what
        # constrains k1/k2; staying in the middle cell nine times constrains nothing.
        cells = [False] * 9
        areas = []
        tilt_ratios = []
        rows = int(self.metadata["chessboard_rows"])
        cols = int(self.metadata["chessboard_cols"])
        for pts in color_points:
            flat = pts.reshape(-1, 2)
            mean_x, mean_y = flat.mean(axis=0)
            col = min(2, max(0, int(mean_x * 3 // max(width, 1))))
            row = min(2, max(0, int(mean_y * 3 // max(height, 1))))
            cells[row * 3 + col] = True
            lo = flat.min(axis=0)
            hi = flat.max(axis=0)
            areas.append(float((hi[0] - lo[0]) * (hi[1] - lo[1])))
            tilt_ratios.append(tilt_ratio(flat, rows, cols))

        # Poses seen clearly off-axis. Counted here rather than from solvePnP
        # because this whole method is 2D image statistics by design -- and
        # because the pre-flight check runs BEFORE any intrinsics exist, so a
        # pose-based measure would simply not be available when it matters most.
        tilt_poses = sum(1 for r in tilt_ratios if r >= MIN_TILT_RATIO)

        # Spread of apparent board size, i.e. how much depth variation the poses had.
        # It is what separates fx from the board distance; without it the two trade
        # off against each other freely.
        area_span = (max(areas) / min(areas)) if areas and min(areas) > 0 else 0.0

        return {
            "radial_pct": radial_pct,
            "bbox": (float(x_min), float(y_min), float(x_max), float(y_max)),
            "cells": cells,
            "cells_visited": sum(cells),
            "area_span": area_span,
            "tilt_poses": tilt_poses,
            "tilt_ratios": tilt_ratios,
        }

    def write_calibration(self, path, color_camera_matrix, color_dist,
                          blaze_camera_matrix, blaze_dist, rot, trns,
                          color_shape, blaze_shape, rms_color, rms_stereo,
                          pair_count, coverage):
        """Write the calibration artifact.

        The first six nodes are exactly what the vendor sample wrote, in the same
        order, so fusion.py keeps working against this file unchanged. Everything
        after them is metadata that the sample computed and then threw away -- most
        importantly the COLOR IMAGE SIZE, without which the intrinsics cannot be
        interpreted at all: a principal point of (680.9, 490.6) means one thing on a
        1280x1024 frame and something 32 px different on a 1280x960 one, and nothing
        in the six original nodes says which.
        """
        require_writable_directory(os.path.dirname(os.path.realpath(path)), self.force)
        cv_file = cv2.FileStorage(path, cv2.FILE_STORAGE_WRITE)
        cv_file.write("colorCameraMatrix", color_camera_matrix)
        cv_file.write("colorDistortion", color_dist)
        cv_file.write("blazeCameraMatrix", blaze_camera_matrix)
        cv_file.write("blazeDistortion", blaze_dist)
        cv_file.write("rotation", rot)
        cv_file.write("translation", trns)

        cv_file.write("schemaVersion", SCHEMA_VERSION)
        cv_file.write("createdAt", datetime.datetime.now().astimezone().isoformat(timespec="seconds"))
        cv_file.write("calibSource", "offline")

        # The resolutions the intrinsics belong to. Nothing else in the file implies them.
        cv_file.write("colorImageWidth", int(color_shape[0]))
        cv_file.write("colorImageHeight", int(color_shape[1]))
        cv_file.write("blazeImageWidth", int(blaze_shape[0]))
        cv_file.write("blazeImageHeight", int(blaze_shape[1]))

        # Explains why fx == fy exactly and why p1/p2/k3 are all zero -- otherwise a
        # reader is left wondering whether the solve failed.
        cv_file.write("calibFlags", "CALIB_FIX_ASPECT_RATIO|CALIB_ZERO_TANGENT_DIST|CALIB_FIX_K3")

        cv_file.write("rmsColor", float(rms_color))
        cv_file.write("rmsStereo", float(rms_stereo))
        cv_file.write("pairCount", int(pair_count))
        cv_file.write("coverageRadialPct", float(coverage["radial_pct"]))
        cv_file.write("coverageCellsVisited", int(coverage["cells_visited"]))
        cv_file.write("coverageAreaSpan", float(coverage["area_span"]))
        cv_file.write("coverageBBox", np.array(coverage["bbox"], np.float64).reshape(1, 4))

        cv_file.write("chessboardRows", int(self.metadata["chessboard_rows"]))
        cv_file.write("chessboardCols", int(self.metadata["chessboard_cols"]))
        cv_file.write("chessboardFieldSize", float(self.metadata["field_size"]))

        # Until now these lived only in the FILENAME, so they were lost on the first
        # rename -- and the consumer needs them to refuse an artifact belonging to a
        # different pair of cameras.
        cv_file.write("blazeSerial", str(self.metadata["blaze_serial_number"]))
        cv_file.write("colorDeviceId", str(self.metadata["color_device_id"]))
        cv_file.write("blazeCoordinateScale", float(self.metadata.get(
            "blaze_coordinate_scale", DEFAULT_BLAZE_COORDINATE_SCALE)))

        cv_file.release()
        print("Wrote calibration to", path)

    def collect_points(self, objp):
        """Charge les paires et détecte les coins. Rend
        `(obj_points, blaze_points, color_points, color_shape, blaze_shape)`.

        Extrait de `run()` pour que `--check` exerce EXACTEMENT le même chargement
        et la même détection que la résolution : un contrôle qui accepterait des
        paires que le solveur rejette ensuite ne servirait à rien.
        """
        obj_points = []
        blaze_points = []
        color_points = []
        color_shape = None
        blaze_shape = None

        pairs = self.find_image_pairs()
        if not pairs:
            raise RuntimeError(
                "No blaze_*.png / color_*.png image pairs found in '" + self.image_dir + "'.\n"
                "Run capture_images.py first to capture chessboard images.")

        for idx, blaze_path, color_path in pairs:
            blaze_img = cv2.imread(blaze_path, cv2.IMREAD_GRAYSCALE)
            color_img = cv2.imread(color_path, cv2.IMREAD_GRAYSCALE)

            if blaze_img is None or color_img is None:
                print('Could not read image pair', idx, '- skipping.')
                continue

            # Every pair must share one resolution. The original sample simply
            # overwrote color_shape on each iteration, so whichever pair happened to
            # come last decided the shape handed to calibrateCamera -- harmless while
            # all ten images match, silently wrong the moment an odd-sized image is
            # left in the directory.
            this_color_shape = color_img.shape[::-1]
            this_blaze_shape = blaze_img.shape[::-1]
            if color_shape is None:
                color_shape = this_color_shape
                blaze_shape = this_blaze_shape
            elif (this_color_shape, this_blaze_shape) != (color_shape, blaze_shape):
                raise RuntimeError(
                    "Image pair " + str(idx) + " has resolution " +
                    str(this_color_shape) + "/" + str(this_blaze_shape) +
                    " but earlier pairs are " + str(color_shape) + "/" + str(blaze_shape) +
                    ".\nAll pairs must come from one capture session: the intrinsics are "
                    "only meaningful for a single resolution.")

            blaze_found, blaze_corners = self.locate_chessboard_corners(blaze_img)
            color_found, color_corners = self.locate_chessboard_corners(color_img)

            if blaze_found and color_found:
                print('Using image pair', idx)
                obj_points.append(objp)
                blaze_points.append(blaze_corners)
                color_points.append(color_corners)
            else:
                print(
                    'Chessboard was not found in image pair', idx, '- skipping.')


        return obj_points, blaze_points, color_points, color_shape, blaze_shape

    def object_points(self):
        """Points objet de la mire, dans l'ordre de `run()`.

        Extrait pour que `check()` détecte sur la même grille : un ordre différent
        donnerait une pose retournée, donc des aires et des centroïdes faux.
        """
        rows = self.metadata["chessboard_rows"]
        cols = self.metadata["chessboard_cols"]
        objp = np.zeros((rows*cols, 3), np.float32)
        objp[:, :2] = np.mgrid[0:rows, 0:cols].T.reshape(-1, 2)
        return objp*self.metadata["field_size"]

    def check(self):
        """Verdict de couverture SANS résoudre. Rend un dict de résultat.

        C'est le contrôle à passer **pendant que le montage est encore en place** :
        il ne coûte que la détection des coins, là où `stereoCalibrate` coûte
        plusieurs secondes et, surtout, ne dit rien d'utile une fois les caméras
        démontées. L'artefact livré avec ce dépôt (55,9 % de couverture, 1 cellule
        sur 9) est exactement ce que ce contrôle refuse.

        Le code de sortie est dérivé de `ok` par `main()`, et non rendu ici : le
        même dict part aussi en JSON vers l'assistant d'étalonnage, qui a besoin
        des chiffres et des slugs, pas d'un 0/1.
        """
        print('')
        print('Coverage pre-flight -- no solve, no camera')
        print("Images: " + self.image_dir)
        print('')

        (obj_points, _blaze_points, color_points,
         color_shape, _blaze_shape) = self.collect_points(self.object_points())
        if not color_points:
            print('No usable pair: nothing to judge.')
            return self.result(
                failures=[("no_pairs",
                           "no image pair in '" + self.image_dir + "' had a "
                           "chessboard detectable in BOTH images")])

        # Avant résolution, utiliser le centre de l'image. Sur l'échantillon,
        # cette approximation donne 54,2 % contre 55,9 % avec le point principal
        # résolu ; les deux restent sous le seuil de 60 %.
        width, height = color_shape
        approx_k = np.array([[1.0, 0.0, width / 2.0],
                             [0.0, 1.0, height / 2.0],
                             [0.0, 0.0, 1.0]], np.float64)
        cov = self.coverage(color_points, approx_k, color_shape)
        failures = coverage_verdict(cov, len(obj_points))

        print('')
        print('Board centroids across the frame (principal point approximated by '
              'the image centre):')
        for line in grid_picture(cov["cells"]):
            print('    ' + line)
        print('')
        self.print_coverage(cov, len(obj_points))

        if failures:
            print('NOT READY -- do not take the rig down yet:')
            for _slug, text in failures:
                print('  - ' + text)
            print('')
            print('Add pairs where the grid above is empty, especially the border '
                  'cells, and vary the distance to the board.')
        else:
            print('READY: these pairs meet the acceptance thresholds. Run without '
                  '--check to solve.')
        return self.result(coverage=cov, pair_count=len(obj_points), failures=failures)

    def print_coverage(self, cov, pair_count):
        """Le tableau des seuils, partagé par `--check` et la résolution.

        Il n'était imprimé que par `--check`, si bien qu'une résolution refusée
        annonçait ses griefs sans jamais montrer les nombres qui les motivent.
        """
        print('    pairs used ............ %d (floor %d, recommended %d to 15)'
              % (pair_count, MIN_PAIRS, RECOMMENDED_PAIRS))
        print('    radial coverage ....... %.1f %% (need >= %.0f %%)'
              % (cov["radial_pct"], MIN_COVERAGE_RADIAL_PCT))
        print('    cells visited ......... %d of 9 (need >= %d)'
              % (cov["cells_visited"], MIN_CELLS_VISITED))
        print('    edge cells visited .... %d (need >= %d)'
              % (edge_cells_visited(cov), MIN_EDGE_CELLS))
        print('    apparent-size span .... %.1fx (need >= %.1fx)'
              % (cov["area_span"], MIN_AREA_SPAN))
        print('    tilted poses .......... %d (need >= %d, at >= %.2fx)'
              % (cov.get("tilt_poses", 0), MIN_TILT_POSES, MIN_TILT_RATIO))
        print('')

    def result(self, coverage=None, pair_count=0, failures=(), rms_color=None,
               rms_stereo=None, xml=None, error=None):
        """Le dict rendu par `check()` et `solve()`, et sérialisé par `--json`.

        Une seule fabrique pour que les deux chemins aient EXACTEMENT les mêmes
        clés : l'assistant lit le même objet qu'il vienne d'un contrôle ou d'une
        résolution, et n'a donc aucune branche à écrire pour distinguer les deux
        autrement que par `solved`.
        """
        failures = list(failures)
        return {
            "ok": not failures and error is None,
            "solved": xml is not None,
            "forced": self.force,
            "image_dir": self.image_dir,
            "xml": xml,
            "pair_count": int(pair_count),
            "rms_color": None if rms_color is None else float(rms_color),
            "rms_stereo": None if rms_stereo is None else float(rms_stereo),
            "coverage": None if coverage is None else {
                "radial_pct": float(coverage["radial_pct"]),
                "cells": [bool(c) for c in coverage["cells"]],
                "cells_visited": int(coverage["cells_visited"]),
                "edge_cells": edge_cells_visited(coverage),
                "area_span": float(coverage["area_span"]),
                "tilt_poses": int(coverage.get("tilt_poses", 0)),
                "tilt_ratios": [float(r) for r in coverage.get("tilt_ratios", ())],
                "bbox": [float(v) for v in coverage["bbox"]],
            },
            "failures": [{"slug": slug, "text": text} for slug, text in failures],
            "error": error,
        }

    def solve(self):
        """Résout et écrit l'artefact. Rend le même dict que `check()`.

        Anciennement `run()`. Tout ce qui était imprimé l'est toujours, au même
        endroit : la sortie de la ligne de commande est inchangée, et c'est
        `main()` qui la fait taire pour `--json` -- de sorte que le contrat
        « un seul objet JSON sur stdout » ne dépende pas de la discipline de
        chaque `print` du fichier, ni de ceux d'OpenCV.
        """
        require_writable_directory(self.image_dir, self.force)
        print('')
        print('Calibration of the camera system')
        print('Using images and metadata previously captured with capture_images.py.')
        print('')

        objp = self.object_points()

        (obj_points, blaze_points, color_points,
         color_shape, blaze_shape) = self.collect_points(objp)

        if len(obj_points) < MIN_PAIRS:
            print('Not enough valid image pairs for calibration: got ' +
                  str(len(obj_points)) + ', need at least ' + str(MIN_PAIRS) + '.')
            print('The solve has 15 degrees of freedom; fewer pairs than that produce a '
                  'result that looks successful but means nothing.')
            # Le plancher de paires n'est PAS contournable par --force : en
            # dessous, `stereoCalibrate` ne converge pas vers une géométrie, il
            # interpole du bruit. --force couvre les défauts de couverture, pas
            # l'absence de données.
            return self.result(
                pair_count=len(obj_points),
                failures=coverage_verdict(
                    {"radial_pct": 0.0, "cells": [False] * 9, "cells_visited": 0,
                     "area_span": 0.0, "tilt_poses": 0}, len(obj_points)))

        if len(obj_points) < RECOMMENDED_PAIRS:
            print('WARNING: only ' + str(len(obj_points)) + ' pairs. The vendor note '
                  'recommends ' + str(RECOMMENDED_PAIRS) + ' to 15.')

        print('Calibration')
        color_camera_matrix, color_dist, rms_color = self.color_calibration(
            obj_points, color_points, color_shape)
        blaze_camera_matrix, blaze_dist = self.blaze_calibration()
        rot, trns, rms_stereo = self.stereo_calibration(
            obj_points, color_points, color_camera_matrix,
            color_dist, color_shape, blaze_points, blaze_camera_matrix, blaze_dist)

        cov = self.coverage(color_points, color_camera_matrix, color_shape)
        print('Radial coverage: %.1f %% of the image radius, %d/9 cells visited, '
              'apparent-size span %.1fx'
              % (cov["radial_pct"], cov["cells_visited"], cov["area_span"]))
        if cov["radial_pct"] < MIN_COVERAGE_RADIAL_PCT:
            print('WARNING: the chessboard never reached the outer part of the frame, so '
                  'the distortion coefficients are extrapolated over the remaining %.0f %% '
                  'of the radius. Expect the fusion to be accurate near the centre and to '
                  'drift towards the edges.' % (100.0 - cov["radial_pct"]))

        failures = coverage_verdict(cov, len(obj_points), rms_stereo)
        if failures and not self.force:
            print('')
            self.print_coverage(cov, len(obj_points))
            print('REFUSING to write the calibration: this set of pairs does not meet '
                  'the acceptance thresholds.')
            for _slug, text in failures:
                print('  - ' + text)
            print('')
            print('An artifact written anyway looks usable and drifts at the frame '
                  'edges, which is how the sample shipped with this repository came '
                  'to be. Capture more pairs (calibration.py --check tells you '
                  'where), or pass --force if you know why you want this one.')
            return self.result(coverage=cov, pair_count=len(obj_points),
                               failures=failures, rms_color=rms_color,
                               rms_stereo=rms_stereo)
        if failures:
            print('')
            print('WARNING: writing because of --force, with these defects:')
            for _slug, text in failures:
                print('  - ' + text)

        filename = "calibration_" + self.metadata["blaze_serial_number"] + \
            "_" + self.metadata["color_device_id"] + ".xml"
        path = os.path.join(self.image_dir, filename)
        self.write_calibration(
            path,
            color_camera_matrix, color_dist, blaze_camera_matrix, blaze_dist,
            rot, trns, color_shape, blaze_shape, rms_color, rms_stereo,
            len(obj_points), cov)
        print('Done')
        # `ok` reste FAUX quand on a écrit sous --force : l'artefact existe, et
        # ses défauts restent des défauts. C'est ce qui permet à l'assistant
        # d'afficher « écrit malgré N défauts » plutôt qu'un succès franc.
        return self.result(coverage=cov, pair_count=len(obj_points),
                           failures=failures, rms_color=rms_color,
                           rms_stereo=rms_stereo, xml=path)


# 3x3 cell indices that touch the border of the frame. The centre cell (4) is the
# only one that does not. The edge threshold is redundant at five visited cells,
# but remains explicit so each documented requirement is reported independently.
EDGE_CELLS = (0, 1, 2, 3, 5, 6, 7, 8)


def tilt_ratio(corners, rows, cols):
    """How far off-axis one board pose was seen, as an opposite-edge length ratio.

    1.0 means the board plane is parallel to the sensor; larger means more
    perspective foreshortening. Uses only the four OUTER corners, so it is plain
    arithmetic on four points -- which is what lets calib_coverage.py mirror it
    in the standard library, without numpy, for the live wizard.

    `corners` must be in findChessboardCorners order for patternSize
    (rows, cols): index i + j*rows, i along rows, j along cols. Passing the
    transposed ordering would pair the wrong edges and silently rate a tilted
    pose as flat.
    """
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


def grid_picture(cells):
    """The 3x3 occupancy as three lines of text.

    Printed rather than summarised because "1 cell out of 9" does not tell the
    operator WHERE to move the board next, which is the only actionable part.
    """
    rows = []
    for row in range(3):
        rows.append(" ".join("[X]" if cells[row * 3 + col] else "[ ]"
                             for col in range(3)))
    return rows


def coverage_verdict(coverage, pair_count, rms_stereo=None):
    """Which acceptance thresholds this set of pairs fails. Empty list = accepted.

    Returns (slug, sentence) pairs. The SLUG is what crosses the wire to the
    calibration wizard, which renders its own French text; the sentence is for
    the command line. CALIBRATION.md section 4 states the rule the wizard's
    warnings already follow -- stable slugs on the wire, never phrases -- and
    this guard is the same guidance applied offline, so it obeys the same rule.
    The slugs reuse the fusion block's vocabulary (`low_coverage`, `high_rms`,
    `few_pairs`) rather than inventing synonyms for the same defects.

    Pure data in, pure data out: no printing, no images, no OpenCV. That is what
    makes it testable without a calibration session, and the reason the checks live
    here rather than inline in run().

    `rms_stereo` is None before solving -- the pre-flight check cannot know it, and
    must not pretend otherwise.
    """
    failures = []
    if pair_count < MIN_PAIRS:
        failures.append((
            "few_pairs",
            "only %d image pair(s): the solve has 9 intrinsic plus 6 extrinsic "
            "degrees of freedom, %d is the floor and %d to 15 is the recommendation"
            % (pair_count, MIN_PAIRS, RECOMMENDED_PAIRS)))
    if not math.isfinite(coverage["radial_pct"]) or coverage["radial_pct"] < MIN_COVERAGE_RADIAL_PCT:
        failures.append((
            "low_coverage",
            "radial coverage %.1f %% below %.0f %%: the distortion model would be "
            "extrapolated over the outer %.0f %% of the radius, so the fusion will "
            "drift towards the frame edges"
            % (coverage["radial_pct"], MIN_COVERAGE_RADIAL_PCT,
               100.0 - coverage["radial_pct"])))
    if coverage["cells_visited"] < MIN_CELLS_VISITED:
        failures.append((
            "few_cells",
            "%d of 9 grid cells visited, %d required: move the board around the "
            "frame instead of keeping it in the same place"
            % (coverage["cells_visited"], MIN_CELLS_VISITED)))
    edge_visited = edge_cells_visited(coverage)
    if edge_visited < MIN_EDGE_CELLS:
        failures.append((
            "few_edge_cells",
            "%d edge cell(s) visited, %d required: only the border of the frame "
            "puts data where the distortion is large" % (edge_visited, MIN_EDGE_CELLS)))
    if not math.isfinite(coverage["area_span"]) or coverage["area_span"] < MIN_AREA_SPAN:
        failures.append((
            "low_area_span",
            "apparent-size span %.1fx below %.1fx: without near and far poses, fx "
            "and the board distance are not separable"
            % (coverage["area_span"], MIN_AREA_SPAN)))
    # `.get` rather than `[...]`: a coverage dict built by an older caller (or by
    # a test fixture written before this threshold existed) must degrade to "not
    # measured", not crash the guard that is supposed to protect the artifact.
    tilt_poses = coverage.get("tilt_poses")
    if tilt_poses is not None and tilt_poses < MIN_TILT_POSES:
        failures.append((
            "few_tilted",
            "%d pose(s) tilted beyond %.2fx edge foreshortening, %d required: with "
            "the board always parallel to the sensor, fx and cx stay entangled with "
            "its distance and lateral offset"
            % (tilt_poses, MIN_TILT_RATIO, MIN_TILT_POSES)))
    if rms_stereo is not None and (not math.isfinite(rms_stereo) or rms_stereo > MAX_RMS_STEREO_PX):
        failures.append((
            "high_rms",
            "stereo RMS %.2f px above %.1f px: the pairs disagree about the relative "
            "pose of the two cameras -- a camera moved during capture, or corner "
            "detection picked up a reflection" % (rms_stereo, MAX_RMS_STEREO_PX)))
    return failures


def edge_cells_visited(coverage):
    """Border cells touched by at least one board centroid."""
    return sum(1 for i in EDGE_CELLS if coverage["cells"][i])


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Solve the color/blaze calibration from captured image pairs.")
    parser.add_argument(
        "--image-dir", default=None,
        help="directory holding blaze_N.png / color_N.png / " + METADATA_FILENAME
             + " (default: a fresh calibration/<timestamp>/ session; pass the "
             "directory printed by capture_images.py to use existing pairs)")
    parser.add_argument(
        "--check", action="store_true",
        help="coverage pre-flight only: judge the captured pairs and exit, without "
             "solving. Run it while the rig is still set up.")
    parser.add_argument(
        "--force", action="store_true",
        help="write the calibration even when the acceptance thresholds are not "
             "met, and allow writing into the versioned sample directory.")
    parser.add_argument(
        "--json", action="store_true",
        help="print the result as a single JSON object on stdout, and the human "
             "log on stderr. This is how the calibration wizard runs the solve, "
             "out of process.")
    args = parser.parse_args(argv)

    if args.json:
        return _main_json(args)
    return 0 if _run(args)["ok"] else 1


def _run(args):
    """Le corps commun aux deux sorties. Rend toujours un dict de résultat.

    Les exceptions attendues (répertoire protégé, métadonnées absentes, paires
    de résolutions incohérentes) deviennent un `error` DANS le dict plutôt qu'une
    trace : l'assistant doit pouvoir afficher la cause au même endroit que les
    défauts de couverture, sans avoir à distinguer « refusé » de « cassé » par la
    présence ou non d'une pile d'appels sur stderr.
    """
    image_dir = os.path.abspath(args.image_dir or default_image_dir())
    try:
        if not args.check:
            require_writable_directory(image_dir, args.force)
        session = Calibration(image_dir=image_dir, force=args.force)
        return session.check() if args.check else session.solve()
    except (OSError, ValueError, RuntimeError) as exc:
        print(str(exc), file=sys.stderr)
        return {"ok": False, "solved": False, "forced": bool(args.force),
                "image_dir": image_dir, "xml": None, "pair_count": 0,
                "rms_color": None, "rms_stereo": None, "coverage": None,
                "failures": [], "error": str(exc)}


def _main_json(args):
    """`--json` : un seul objet JSON sur stdout, le journal humain sur stderr.

    Le détournement de `sys.stdout` est délibérément une CEINTURE, pas une
    élégance. Le contrat « rien d'autre que le JSON » est ce sur quoi repose le
    lecteur de sous-process de `calib_solver.py` ; le faire reposer plutôt sur la
    discipline de chaque `print` de ce fichier — dont ceux de `collect_points`,
    de `color_calibration`, de `write_calibration`, et ceux qu'OpenCV lui-même
    peut émettre — serait le garantir jusqu'au premier ajout distrait.

    Le journal n'est pas jeté pour autant : il part sur stderr, où
    `calib_solver.py` le capture et le remonte en queue de message quand la
    résolution échoue. Un solve raté sans son log est indiagnosticable à
    distance.
    """
    buffer = io.StringIO()
    stdout = sys.stdout
    try:
        sys.stdout = buffer
        result = _run(args)
    finally:
        sys.stdout = stdout
    log = buffer.getvalue()
    if log:
        sys.stderr.write(log)
    json.dump(result, stdout)
    stdout.write("\n")
    stdout.flush()
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

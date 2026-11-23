"""
Standalone re-implementation (Python, no dependencies) of Rayops Visualizer's
pixel -> turret angle pipeline, for offline experimentation outside the
browser app.

Mirrors, in order:
  - src/camera/camera-model.js      (effectiveIntrinsics, pixelToCameraRay)
  - src/camera/depth-model.js       (cameraPointFromRayDepth)
  - src/geometry/transforms.js      (matrixFromTransform, composeTransforms)
  - src/simplified/rgbd-turret-targeting.js
        (cameraPointToTurretPoint, solveTurretAnglesFromTurretPoint)

Conventions (see docs/SYSTEM_SPEC.md / README section 6):
  - World: right-handed, Y up.
  - Public camera coordinates: +X right, +Y up, +Z forward.
  - Images: origin top-left, y down, pixel-centre sampling.
  - Rotations: radians, Euler order XYZ.
  - "azimuth" below is yaw (pan), "elevation" is pitch (tilt) -- the same two
    numbers the app calls yaw/pitch and displays as pan/tilt degrees.

Default numeric values below are copied from
src/config/simplified-robot-profile.js (the PROVISIONAL shipped profile).
Edit PROFILE to match your real/measured device.
"""

import copy
import logging
import math
import os
import sys

logger = logging.getLogger("pixel_to_turret_angles")


# ---------------------------------------------------------------------------
# Profile (edit these to match your device -- see README section 9)
# ---------------------------------------------------------------------------

# ---------------------------------------------------------------------------
# Real OpenCV calibration (colour camera), transcribed from the XML you
# provided. `width`/`height` are not in that file and are not actually used
# when intrinsicsSource == 'CALIBRATED' (see effective_intrinsics below) --
# only fx/fy/cx/cy and the distortion coefficients matter for the math.
#
# OpenCV's 5-coefficient distortion order is (k1, k2, p1, p2, k3); the app's
# Brown-Conrady model (see camera-model.js:distortNormalized) uses the same
# forward formula but orders its fields (k1, k2, k3, p1, p2) -- reordered
# below accordingly. colorDistortion = [-0.351220906038747, 0.265602804420356,
# 0, 0, 0] -> k1, k2, p1, p2, k3 in that OpenCV order.
#
# IMPORTANT -- still open: this assumes (u, v, depth) are all expressed on
# the COLOR image's own pixel grid (e.g. depth already aligned/registered to
# color). If instead your (u, v) come from the raw depth ("blaze") sensor's
# own pixel grid, unprojection must use BLAZE_CAMERA_MATRIX instead, and the
# resulting 3D point must then be rotated/translated into the color camera
# frame with BLAZE_TO_COLOR_ROTATION / _TRANSLATION_METRES before it can be
# treated as "camera point" for cameraPointToTurretPoint. See
# blaze_pixel_to_color_camera_point() below for that path.
# ---------------------------------------------------------------------------

COLOR_CAMERA_MATRIX = {
    "fx": 830.61931016108304,
    "fy": 830.61931016108304,
    "cx": 680.94526574279348,
    "cy": 490.61355604031024,
}
COLOR_DISTORTION_BROWN_CONRADY = {
    "k1": -0.35122090603874684,
    "k2": 0.26560280442035611,
    "k3": 0.0,
    "p1": 0.0,
    "p2": 0.0,
}

BLAZE_CAMERA_MATRIX = {
    "fx": 513.148071,
    "fy": 513.148071,
    "cx": 343.154602,
    "cy": 229.769165,
}
BLAZE_DISTORTION_BROWN_CONRADY = {"k1": 0.0, "k2": 0.0, "k3": 0.0, "p1": 0.0, "p2": 0.0}

# From <rotation>/<translation> in the XML: maps a point in the blaze (depth)
# camera frame into the color camera frame, i.e.
# P_color = BLAZE_TO_COLOR_ROTATION @ P_blaze + BLAZE_TO_COLOR_TRANSLATION_METRES
# (translation was in millimetres in the XML; converted to metres here since
# this whole script works in metres, matching the app's convention).
BLAZE_TO_COLOR_ROTATION = (
    (0.99991962758098485, 0.012420768505468416, 0.0025422210836607609),
    (-0.012331377469726817, 0.99939285852556015, -0.03258606232438549),
    (-0.0029454215324396693, 0.032552094215936175, 0.99946570008887892),
)
BLAZE_TO_COLOR_TRANSLATION_METRES = (
    -46.813258099772661 / 1000.0,
    4.952756218972536 / 1000.0,
    -16.834294857418353 / 1000.0,
)

# ---------------------------------------------------------------------------
# Override from the RUNTIME fusion calibration, when one is present.
#
# The six constants above are the values transcribed by hand from the XML this
# profile was first built against. They stay as the FALLBACK, so this file
# still runs standalone with no calibration deployed -- but whenever
# fusion_calibration.load() finds an artefact (the same one server.py and the
# frontend's FUSION panel use), that artefact WINS. Two sources of truth for
# the same physical measurement is how they silently drift apart: the sample
# files in motor_drives/ were recorded against the calibration, while the
# hard-coded blaze matrix held the camera's FACTORY intrinsics, which differ
# by ~10 px in cx/cy -- enough to matter at the angles this script computes.
#
# Never raises: load() is documented as "Ne lève jamais" and reports a status
# instead, and an ImportError just means this file was copied out of the repo,
# which is exactly the standalone case the fallback exists for.
# ---------------------------------------------------------------------------

CALIBRATION_SOURCE = "builtin"

# Resolution the colour intrinsics above are expressed AT. Overridden from the
# calibration's colorImageWidth/Height below. Unused while intrinsicsSource is
# 'CALIBRATED' (see effective_intrinsics) -- it only feeds the 'FOV' fallback --
# but it must still track the artefact: fx/cx/cy are pixel quantities, so an
# artefact solved at another resolution would need them rescaled, and keeping
# the size next to them is what makes that mismatch visible instead of silent.
COLOR_IMAGE_WIDTH = 1280
COLOR_IMAGE_HEIGHT = 1024


def _matrix_nodes_to_intrinsics(m):
    return {"fx": m[0][0], "fy": m[1][1], "cx": m[0][2], "cy": m[1][2]}


def _distortion_node_to_brown_conrady(d):
    """OpenCV stores (k1, k2, p1, p2, k3); this file orders (k1, k2, k3, p1, p2)."""
    row = d[0]
    return {"k1": row[0], "k2": row[1], "k3": row[4], "p1": row[2], "p2": row[3]}


def _load_fusion_calibration():
    global CALIBRATION_SOURCE
    global BLAZE_CAMERA_MATRIX, BLAZE_DISTORTION_BROWN_CONRADY
    global COLOR_CAMERA_MATRIX, COLOR_DISTORTION_BROWN_CONRADY
    global BLAZE_TO_COLOR_ROTATION, BLAZE_TO_COLOR_TRANSLATION_METRES
    global COLOR_IMAGE_WIDTH, COLOR_IMAGE_HEIGHT

    # Racine du dépôt, pour le paquet `calib` : ce module est importé depuis le
    # serveur (racine déjà dans sys.path) ET par calibrate_camera_turret.py.
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    try:
        from calib import fusion_calibration
    except ImportError:
        logger.info("pixel_to_turret_angles : fusion_calibration absent — intrinsèques codées en dur")
        return
    # MÊMES variables d'environnement que server.py::_load_fusion_calibration :
    # si les deux ne lisaient pas la même configuration, ce module pourrait
    # viser avec un artefact pendant que le serveur en affiche un autre --
    # précisément la divergence que ce chargement est censé supprimer.
    calibration = fusion_calibration.load(
        env_file=os.environ.get("FUSION_CALIB_FILE") or None,
        env_dir=os.environ.get("FUSION_CALIB_DIR") or None,
        blaze_serial=os.environ.get("WEBRTC_BLAZE_SERIAL") or None,
        enabled=os.environ.get("FUSION_ENABLED", "1") not in ("0", "false", "False"))
    if calibration.status not in ("ok", "degraded"):
        logger.warning(
            "pixel_to_turret_angles : étalonnage fusion indisponible (%s : %s) — "
            "intrinsèques codées en dur, possiblement périmées",
            calibration.status, calibration.detail)
        return
    if calibration.status == "degraded":
        logger.warning(
            "pixel_to_turret_angles : étalonnage fusion DÉGRADÉ (%s) — utilisé quand même, "
            "les angles héritent de ses réserves", calibration.detail)

    nodes = calibration.nodes
    BLAZE_CAMERA_MATRIX = _matrix_nodes_to_intrinsics(nodes["blazeCameraMatrix"])
    BLAZE_DISTORTION_BROWN_CONRADY = _distortion_node_to_brown_conrady(nodes["blazeDistortion"])
    COLOR_CAMERA_MATRIX = _matrix_nodes_to_intrinsics(nodes["colorCameraMatrix"])
    COLOR_DISTORTION_BROWN_CONRADY = _distortion_node_to_brown_conrady(nodes["colorDistortion"])
    BLAZE_TO_COLOR_ROTATION = tuple(tuple(row) for row in nodes["rotation"])
    # XML carries millimetres; this script is metres throughout.
    BLAZE_TO_COLOR_TRANSLATION_METRES = tuple(row[0] / 1000.0 for row in nodes["translation"])
    COLOR_IMAGE_WIDTH = int(nodes["colorImageWidth"])
    COLOR_IMAGE_HEIGHT = int(nodes["colorImageHeight"])
    CALIBRATION_SOURCE = calibration.path
    logger.info("pixel_to_turret_angles : intrinsèques lues de %s", calibration.path)


_load_fusion_calibration()



PROFILE = {
    "camera": {
        "projection": {
            "width": COLOR_IMAGE_WIDTH,
            "height": COLOR_IMAGE_HEIGHT,
            "intrinsicsSource": "CALIBRATED",   # 'FOV' or 'CALIBRATED'
            # Only consulted when intrinsicsSource is 'FOV', i.e. when there is
            # no calibration to read. These are the REAL optics of the rig --
            # Basler acA1300-75gc (1280x1024, 4.8 um pixels) behind the 4 mm
            # C125-0418-5M -- which give 2*atan(1280 / (2 * 4/0.0048)) = 75.4
            # horizontal, 63.5 vertical, matching the calibrated fx = 827.8 to
            # within 0.6%. They were 67/51 before: figures from no lens this
            # rig has ever worn, harmless while an artefact loads and an
            # 8-to-12 degree error the moment one does not.
            "horizontalFovDegrees": 75.4,
            "verticalFovDegrees": 63.5,
            # Real calibrated colour-camera intrinsics (see COLOR_CAMERA_MATRIX above):
            "fx": COLOR_CAMERA_MATRIX["fx"],
            "fy": COLOR_CAMERA_MATRIX["fy"],
            "cx": COLOR_CAMERA_MATRIX["cx"],
            "cy": COLOR_CAMERA_MATRIX["cy"],
        },
        "lens": {
            "distortionModel": "BROWN_CONRADY",  # 'NONE' or 'BROWN_CONRADY'
            "distortionCoefficients": dict(COLOR_DISTORTION_BROWN_CONRADY),
        },
        "depth": {
            "convention": "AXIAL_Z",            # 'AXIAL_Z' or 'EUCLIDEAN_RANGE'
            "validRangeMetres": (0.05, 12.0),
        },
        # Body -> camera mount, then mount -> optical centre.
        #
        # WHICH CAMERA THIS DESCRIBES -- read before changing the numbers.
        # The primary aiming path is now colour-pixel based
        # (color_pixel_and_depth_to_turret_angles), so the point handed to
        # camera_point_to_turret_point sits in the COLOR camera's frame.
        # bodyToMount is a single transform and therefore describes whichever
        # camera that is: measure it to the COLOR lens' optical centre, NOT
        # the ToF one. The two are ~46 mm apart (BLAZE_TO_COLOR_TRANSLATION_
        # METRES above), which is ~1.7 deg of aim at 1.4 m -- small enough to
        # look like a calibration residual and never be found.
        #
        # SIGN CONVENTION (body frame is +X LEFT, +Y UP, +Z FORWARD -- the X
        # flip comes from mountToOptical's pi rotation below). This vector runs
        # from the turret centre TO the camera, so: camera to the RIGHT of the
        # turret => X negative; camera BELOW it => Y negative; camera IN FRONT
        # of it => Z positive. Only the difference bodyToMount - bodyToYaw
        # enters the maths, so the body origin itself is arbitrary.
        #
        # Deliberately kept FIXED (not fit) in calibrate_camera_turret.py's
        # least-squares solve: letting the optimizer move translation was
        # degenerate against rotation with only a handful of noisy angle
        # samples (large unphysical translations came out of early fit
        # attempts that "cancelled" against rotation without actually being
        # correct) -- calibration only fits eulerRadiansXYZ (the harder-to-
        # measure-by-hand mounting misalignment) below.
        "bodyToMount": {
            # MEASURED on the 3D scan of the rig (2026-09-23), colour camera ->
            # turret pivot: dX 48.33 mm, dY 157.78 mm, dZ 196.81 mm (total
            # 256.84 mm, consistent). Scan axes -> body frame:
            #   scan dY (lateral, camera to the RIGHT)  -> X = -0.15778
            #   scan dZ (vertical, camera BELOW pivot)  -> Y = -0.19681
            #   scan dX (forward, camera IN FRONT)      -> Z = +0.04833
            # The previous value (-0.171, 0.185, 0.045) had Y POSITIVE, i.e.
            # camera above the pivot -- the opposite of the rig -- which
            # flips the sign of every elevation (~7 deg at 1.5 m).
            #"translationMetres": (-0.157780, -0.196810, 0.048330), #Original
            "translationMetres" : (-0.11, -0.25, 0.0), #Manual setting set on 2026-11-19 
            # Zeroed deliberately. The previous fit
            # (0.003066, -0.104788, 0.049298) was solved by
            # calibrate_camera_turret.py against ToF-frame samples, so it
            # absorbed ToF-specific error and means nothing once the point
            # arrives in the colour frame. Re-fit against a fresh colour
            # sample set (motor_drives/calibration_samples_color.json) rather
            # than carrying the old number across the frame change.
            "eulerRadiansXYZ": (0.0, 0.0, 0.0),
        },
        "mountToOptical": {
            "translationMetres": (0.0, 0.0, 0.00),
            "eulerRadiansXYZ": (0.0, math.pi, 0.0),
        },
    },
    "turret": {
        # Body -> yaw pivot, then yaw -> pitch pivot.
        "bodyToYaw": {
            "translationMetres": (0.0, 0.0, 0),
            "eulerRadiansXYZ": (0.0, 0.0, 0.0),
        },
        "yawToPitch": {
            "translationMetres": (0.0, 0.0, 0.0),
            "eulerRadiansXYZ": (0.0, 0.0, 0.0),
        },
        # Pitch pivot -> beam origin (arm), and beam direction in that local frame.
        "pointerFromPitch": {
            "translationMetres": (0.0, 0.0, 0.09),
            "direction": (0.0, 0.0, 1.0),
        },
        # Software limits (2026-09-28): a click beyond them is reported
        # UNREACHABLE (pan-travel / tilt-travel) instead of being clamped by
        # the drive or pushing the tilt into a stop.
        #   pan : drive Work Zone limits 7 500 000 / 11 000 000 counts =
        #         -38.7 / +35.4 deg (motor_drives/turret_send.py) -> 1.5 deg inside.
        #   tilt: +/-30 deg of BEAM (operator, 2026-10-05; was +/-15). Inside
        #         the drive limits set the same day (7 720 000 / 9 058 000 =
        #         -31.3 / +30.3 deg) and the stops (~+/-32.6 = 2x the mirror's
        #         +/-16.3, see turret_send.py). Beyond -20 / +8 deg the tilt
        #         table is anchored on the stops only (gauge, ~5 deg rough):
        #         aiming there is less accurate until samples cover it.
        "provisionalTravelDegrees": {
            "pan": (-37.0, 34.0),
            # +29, not +30: with the pan->tilt coupling (turret_send.py, 59-sample
            # refit), az -37 / el +29.5 would land just past the drive limit.
            "tiltOffset": (-30.0, 29.0),
        },
    },
}


# ---------------------------------------------------------------------------
# Minimal 4x4 matrix helpers (row-major 4x4 list-of-lists), enough to
# reproduce THREE.Matrix4().compose(...) for translation + XYZ Euler rotation.
# ---------------------------------------------------------------------------

def _rotation_matrix_xyz(euler_radians_xyz):
    """Intrinsic rotation R = Rx * Ry * Rz applied as R = Rz then Ry then Rx
    to a column vector, i.e. matches THREE.js Euler order 'XYZ' composed via
    quaternion (equivalent 3x3 rotation matrix)."""
    rx, ry, rz = euler_radians_xyz
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    # Standard XYZ intrinsic Euler -> rotation matrix (same convention THREE.js
    # uses for Euler('XYZ')): R = Rx(rx) * Ry(ry) * Rz(rz)
    return [
        [cy * cz, -cy * sz, sy],
        [sx * sy * cz + cx * sz, -sx * sy * sz + cx * cz, -sx * cy],
        [-cx * sy * cz + sx * sz, cx * sy * sz + sx * cz, cx * cy],
    ]


def matrix_from_transform(transform):
    """4x4 homogeneous matrix (translation + XYZ-Euler rotation), as
    transforms.js:matrixFromTransform does."""
    r = _rotation_matrix_xyz(transform["eulerRadiansXYZ"])
    tx, ty, tz = transform["translationMetres"]
    return [
        [r[0][0], r[0][1], r[0][2], tx],
        [r[1][0], r[1][1], r[1][2], ty],
        [r[2][0], r[2][1], r[2][2], tz],
        [0.0, 0.0, 0.0, 1.0],
    ]


def matrix_multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def compose_transforms(*transforms):
    """As transforms.js:composeTransforms -- left-to-right multiplication."""
    result = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
    for transform in transforms:
        result = matrix_multiply(result, matrix_from_transform(transform))
    return result


def apply_matrix4(matrix, point):
    x, y, z = point
    return (
        matrix[0][0] * x + matrix[0][1] * y + matrix[0][2] * z + matrix[0][3],
        matrix[1][0] * x + matrix[1][1] * y + matrix[1][2] * z + matrix[1][3],
        matrix[2][0] * x + matrix[2][1] * y + matrix[2][2] * z + matrix[2][3],
    )


def matrix_translation(matrix):
    return (matrix[0][3], matrix[1][3], matrix[2][3])


# ---------------------------------------------------------------------------
# Step 1: pixel (u, v) + depth -> camera-frame point (X, Y, Z)
# Mirrors camera-model.js: effectiveIntrinsics, pixelToCameraRay,
# depth-model.js: cameraPointFromRayDepth.
# ---------------------------------------------------------------------------

def effective_intrinsics(projection):
    if projection["intrinsicsSource"] == "CALIBRATED":
        return projection["fx"], projection["fy"], projection["cx"], projection["cy"]
    half_h = math.radians(projection["horizontalFovDegrees"] / 2)
    half_v = math.radians(projection["verticalFovDegrees"] / 2)
    fx = projection["width"] / (2 * math.tan(half_h))
    fy = projection["height"] / (2 * math.tan(half_v))
    cx = projection["width"] / 2 - 0.5
    cy = projection["height"] / 2 - 0.5
    return fx, fy, cx, cy


def distort_normalized(x, y, k1, k2, k3, p1, p2):
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    radial = 1 + k1 * r2 + k2 * r4 + k3 * r6
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return xd, yd


def undistort_normalized(x_distorted, y_distorted, k1, k2, k3, p1, p2, iterations=8):
    x, y = x_distorted, y_distorted
    for _ in range(iterations):
        ex, ey = distort_normalized(x, y, k1, k2, k3, p1, p2)
        x -= ex - x_distorted
        y -= ey - y_distorted
    return x, y


def pixel_to_camera_ray(u, v, projection, lens):
    fx, fy, cx, cy = effective_intrinsics(projection)
    xd, yd = (u - cx) / fx, (cy - v) / fy
    if lens["distortionModel"] == "BROWN_CONRADY":
        c = lens["distortionCoefficients"]
        x, y = undistort_normalized(xd, yd, c["k1"], c["k2"], c["k3"], c["p1"], c["p2"])
    else:
        x, y = xd, yd
    length = math.sqrt(x * x + y * y + 1.0)
    return (x / length, y / length, 1.0 / length)


def unproject_pixel_with_depth(u, v, depth_metres, camera_config):
    projection = camera_config["projection"]
    lens = camera_config["lens"]
    depth = camera_config["depth"]
    ray = pixel_to_camera_ray(u, v, projection, lens)
    if ray[2] <= 0:
        raise ValueError("A finite forward public-camera ray is required for unprojection")
    minimum, maximum = depth["validRangeMetres"]
    if not (minimum <= depth_metres <= maximum):
        raise ValueError(f"Depth {depth_metres} m outside valid range {depth['validRangeMetres']}")
    scale = depth_metres / ray[2] if depth["convention"] == "AXIAL_Z" else depth_metres
    return (ray[0] * scale, ray[1] * scale, ray[2] * scale)


def blaze_pixel_to_color_camera_point(u, v, depth_metres, depth_convention="AXIAL_Z"):
    """Alternate Step 1, only if your (u, v) are on the RAW depth ("blaze")
    sensor's own pixel grid rather than already aligned to the color image.

    Unprojects with BLAZE_CAMERA_MATRIX (undistorted -- BLAZE_DISTORTION is
    all zero in your XML), then applies the measured blaze->color
    rotation/translation, producing a point already in the color camera's
    frame -- pass that straight into camera_point_to_turret_point(), skipping
    unproject_pixel_with_depth()/PROFILE's projection block entirely.

    Not wired into pixel_to_turret_angles() by default: which path is
    correct depends on what your alignment script actually does.
    """
    fx, fy, cx, cy = (
        BLAZE_CAMERA_MATRIX["fx"], BLAZE_CAMERA_MATRIX["fy"],
        BLAZE_CAMERA_MATRIX["cx"], BLAZE_CAMERA_MATRIX["cy"],
    )
    xd, yd = (u - cx) / fx, (cy - v) / fy
    c = BLAZE_DISTORTION_BROWN_CONRADY
    x, y = undistort_normalized(xd, yd, c["k1"], c["k2"], c["k3"], c["p1"], c["p2"])
    length = math.sqrt(x * x + y * y + 1.0)
    ray = (x / length, y / length, 1.0 / length)
    scale = depth_metres / ray[2] if depth_convention == "AXIAL_Z" else depth_metres
    blaze_point = (ray[0] * scale, ray[1] * scale, ray[2] * scale)

    r = BLAZE_TO_COLOR_ROTATION
    tx, ty, tz = BLAZE_TO_COLOR_TRANSLATION_METRES
    bx, by, bz = blaze_point
    return (
        r[0][0] * bx + r[0][1] * by + r[0][2] * bz + tx,
        r[1][0] * bx + r[1][1] * by + r[1][2] * bz + ty,
        r[2][0] * bx + r[2][1] * by + r[2][2] * bz + tz,
    )


# ---------------------------------------------------------------------------
# Step 2: camera-frame point -> turret-frame point.
# Mirrors rgbd-turret-targeting.js:cameraPointToTurretPoint.
# ---------------------------------------------------------------------------

def camera_point_to_turret_point(camera_point, profile):
    camera = profile["camera"]
    turret = profile["turret"]
    camera_to_body = compose_transforms(camera["bodyToMount"], camera["mountToOptical"])
    turret_pivot = compose_transforms(turret["bodyToYaw"], turret["yawToPitch"])
    x, y, z = camera_point
    # Public camera (+Z forward) -> Three.js convention (-Z forward) before
    # applying the body-frame transform, exactly as the app does.
    body_point = apply_matrix4(camera_to_body, (x, y, -z))
    pivot_origin = matrix_translation(turret_pivot)
    return (
        body_point[0] - pivot_origin[0],
        body_point[1] - pivot_origin[1],
        body_point[2] - pivot_origin[2],
    )


def blaze_xyz_to_camera_point(x_blaze, y_blaze, z_blaze):
    """Converts a raw Coord3D_ABC32f sample (already a direct X, Y, Z
    measurement in the blaze sensor's own frame -- no pinhole unprojection
    involved) into the app's public camera convention (+X right, +Y up, +Z
    forward).

    ASSUMPTION, not yet verified against Basler's blaze documentation for
    your specific unit/firmware: blaze's native frame is +X right, +Y down,
    +Z forward (the common machine-vision/OpenCV camera convention), so only
    Y needs negating. Basler's blaze documentation is authoritative here --
    check it (or dump a known point, e.g. a flat wall dead ahead, and confirm
    sign/axis) before trusting this for real aiming.
    """
    return (x_blaze, -y_blaze, z_blaze)


def blaze_target_to_turret_angles(x_blaze_mm, y_blaze_mm, z_blaze_mm, profile=PROFILE):
    """Entry point for your confirmed pipeline: a target picked directly on
    the blaze depth/intensity image, whose (X, Y, Z) you already have from
    the Coord3D_ABC32f data in millimetres (matching the XML's translation
    unit) -- no pixel/intrinsics math needed for this step, just the axis
    convention fix and the blaze sensor's own mount transform (see the
    'STILL PLACEHOLDER VALUES' note on PROFILE['camera']['bodyToMount']).

    Returns (azimuth_degrees, elevation_degrees, reachable, reason), same
    shape as pixel_to_turret_angles().
    """
    camera_point = blaze_xyz_to_camera_point(
        x_blaze_mm / 1000.0, y_blaze_mm / 1000.0, z_blaze_mm / 1000.0,
    )
    turret_point = camera_point_to_turret_point(camera_point, profile)
    return _turret_angles_with_reachability(turret_point, profile)


# ---------------------------------------------------------------------------
# Step 3: turret-frame point -> (yaw, pitch) degrees.
# Mirrors rgbd-turret-targeting.js:solveTurretAnglesFromTurretPoint.
# ---------------------------------------------------------------------------

NEWTON_MAX_ITERATIONS = 8
NEWTON_STEP_RADIANS = 1e-6
NEWTON_CONVERGENCE_METRES = 1e-9


def rotate_by_yaw_pitch(point, yaw_radians, pitch_radians):
    x, y, z = point
    cos_pitch, sin_pitch = math.cos(pitch_radians), math.sin(pitch_radians)
    after_pitch_y = y * cos_pitch + z * sin_pitch
    after_pitch_z = -y * sin_pitch + z * cos_pitch
    cos_yaw, sin_yaw = math.cos(yaw_radians), math.sin(yaw_radians)
    return (
        x * cos_yaw + after_pitch_z * sin_yaw,
        after_pitch_y,
        -x * sin_yaw + after_pitch_z * cos_yaw,
    )


def solve_arm_parameter(target_length_squared, arm, direction):
    arm_dot_direction = arm[0] * direction[0] + arm[1] * direction[1] + arm[2] * direction[2]
    arm_length_squared = arm[0] ** 2 + arm[1] ** 2 + arm[2] ** 2
    discriminant = arm_dot_direction ** 2 - (arm_length_squared - target_length_squared)
    if discriminant < 0:
        return None
    sqrt_discriminant = math.sqrt(discriminant)
    smaller_root = -arm_dot_direction - sqrt_discriminant
    if smaller_root >= 0:
        return smaller_root
    larger_root = -arm_dot_direction + sqrt_discriminant
    return larger_root if larger_root >= 0 else None


def solve_turret_angles_from_turret_point(turret_point, profile):
    tx, ty, tz = turret_point
    target_length_squared = tx * tx + ty * ty + tz * tz
    horizontal_range = math.hypot(tx, tz)
    if not (horizontal_range > 0) or not math.isfinite(ty) or not (target_length_squared > 0):
        raise ValueError("Target direction is not solvable")

    turret = profile["turret"]
    ax, ay, az = turret["pointerFromPitch"]["translationMetres"]
    dx, dy, dz = turret["pointerFromPitch"]["direction"]
    direction_length = math.sqrt(dx * dx + dy * dy + dz * dz)
    arm = (ax, ay, az)
    direction = (dx / direction_length, dy / direction_length, dz / direction_length)

    t = solve_arm_parameter(target_length_squared, arm, direction)
    if t is None:
        raise ValueError("Target direction is not solvable")
    arm_tip = (arm[0] + t * direction[0], arm[1] + t * direction[1], arm[2] + t * direction[2])

    # Seed from the pivot-only approximation, refined below by Gauss-Newton.
    yaw = math.atan2(tx, tz)
    pitch = math.atan2(ty, horizontal_range)

    for _ in range(NEWTON_MAX_ITERATIONS):
        rotated = rotate_by_yaw_pitch(arm_tip, yaw, pitch)
        residual = (rotated[0] - tx, rotated[1] - ty, rotated[2] - tz)
        if math.sqrt(sum(r * r for r in residual)) < NEWTON_CONVERGENCE_METRES:
            break

        rotated_by_yaw = rotate_by_yaw_pitch(arm_tip, yaw + NEWTON_STEP_RADIANS, pitch)
        rotated_by_pitch = rotate_by_yaw_pitch(arm_tip, yaw, pitch + NEWTON_STEP_RADIANS)
        jacobian = [
            [(rotated_by_yaw[i] - rotated[i]) / NEWTON_STEP_RADIANS,
             (rotated_by_pitch[i] - rotated[i]) / NEWTON_STEP_RADIANS]
            for i in range(3)
        ]
        jtj00 = sum(jacobian[i][0] ** 2 for i in range(3))
        jtj01 = sum(jacobian[i][0] * jacobian[i][1] for i in range(3))
        jtj11 = sum(jacobian[i][1] ** 2 for i in range(3))
        jtr0 = sum(jacobian[i][0] * residual[i] for i in range(3))
        jtr1 = sum(jacobian[i][1] * residual[i] for i in range(3))
        determinant = jtj00 * jtj11 - jtj01 * jtj01
        if not math.isfinite(determinant) or abs(determinant) < 1e-15:
            break
        yaw -= (jtj11 * jtr0 - jtj01 * jtr1) / determinant
        pitch -= (jtj00 * jtr1 - jtj01 * jtr0) / determinant

    return math.degrees(yaw), math.degrees(pitch)


# ---------------------------------------------------------------------------
# Public entry points
# ---------------------------------------------------------------------------

def _turret_angles_with_reachability(turret_point, profile):
    """Shared tail of both public entry points: solve, then check travel
    limits. Mirrors isTurretPointReachable in rgbd-turret-targeting.js."""
    try:
        azimuth_degrees, elevation_degrees = solve_turret_angles_from_turret_point(turret_point, profile)
    except ValueError:
        return None, None, False, "not-solvable"

    yaw_min, yaw_max = profile["turret"]["provisionalTravelDegrees"]["pan"]
    pitch_min, pitch_max = profile["turret"]["provisionalTravelDegrees"]["tiltOffset"]
    if not (yaw_min <= azimuth_degrees <= yaw_max):
        return azimuth_degrees, elevation_degrees, False, "pan-travel"
    if not (pitch_min <= elevation_degrees <= pitch_max):
        return azimuth_degrees, elevation_degrees, False, "tilt-travel"
    return azimuth_degrees, elevation_degrees, True, "ok"


def pixel_to_turret_angles(u, v, depth_metres, profile=PROFILE):
    """Returns (azimuth_degrees, elevation_degrees, reachable, reason).

    azimuth_degrees is yaw/pan, elevation_degrees is pitch/tilt -- the same
    pair the app shows as 'Automatic target: yaw ... pitch ...'. Assumes
    (u, v, depth_metres) are on the COLOR image's pixel grid -- see
    blaze_target_to_turret_angles() for your confirmed raw-blaze-XYZ path.
    """
    camera_point = unproject_pixel_with_depth(u, v, depth_metres, profile["camera"])
    turret_point = camera_point_to_turret_point(camera_point, profile)
    return _turret_angles_with_reachability(turret_point, profile)


def color_pixel_and_depth_to_turret_angles(u, v, depth_mm, distortion=True, profile=PROFILE):
    """Entry point for the live app's PRIMARY aiming path (see server.py's
    `turret_target` and frontend/src/lib/depthPick.ts): the COLOR pixel the
    operator actually clicked, plus the axial-Z depth of the fused ToF cell
    EXPRESSED IN THE COLOR FRAME, in millimetres.

    Why the colour pixel rather than the ToF one the fusion resolves it to:
    the operator points at a 1280x1024 image (0.069 deg/px) but the ToF
    lattice only samples 640x480 (0.112 deg/px, and coarser still when the
    point-cloud density is reduced), so aiming from the cell quantises the
    direction well below what was actually pointed at. The fusion is still
    what supplies the RANGE -- it just no longer decides the direction.

    It also picks up distortion correction, which the blaze path has no use
    for (the blaze reports zero coefficients) but the 4mm colour lens very
    much does: k1 = -0.221 is worth ~2.4 deg at 60% of image radius.

    `u, v` must be RAW (still-distorted) pixels on the calibration's own grid
    -- the frontend maps its video-space pixel back through the projector's
    ROI/scale before sending. `distortion=False` mirrors the operator turning
    distortion correction off in the FUSION panel: the frontend then matched
    without it, so undistorting here would be correcting an error twice.

    Returns the same 6-tuple as blaze_pixel_and_depth_to_turret_angles() so
    server.py and calibrate_camera_turret.py can dispatch between the two
    without special-casing the unpack. Unlike that function, a depth outside
    PROFILE's validRangeMetres is reported as unreachable rather than raised:
    an out-of-range click is an ordinary operator event, not a bug.
    """
    if not distortion:
        profile = copy.deepcopy(profile)
        profile["camera"]["lens"]["distortionModel"] = "NONE"
    try:
        camera_point = unproject_pixel_with_depth(u, v, depth_mm / 1000.0, profile["camera"])
    except ValueError:
        return None, None, False, "depth-out-of-range", None, None
    turret_point = camera_point_to_turret_point(camera_point, profile)
    azimuth_degrees, elevation_degrees, reachable, reason = _turret_angles_with_reachability(
        turret_point, profile)
    return azimuth_degrees, elevation_degrees, reachable, reason, camera_point, turret_point


def blaze_pixel_and_depth_to_turret_angles(u, v, depth_mm, fx, cx, cy, profile=PROFILE):
    """Entry point for the live app's targeting-HUD demo (see
    frontend/src/lib/depthFrame.ts sensorPixelAndDepthAt() +
    TargetingHud.tsx's onManualTarget, and server.py's `turret_target`
    websocket command): a raw blaze SENSOR pixel (u, v, on the FULL-frame
    grid -- see DepthFrame.srcCols/srcRows in depthFrame.ts) plus the
    AXIAL_Z depth measured there, in millimetres.

    Distinct from pixel_to_turret_angles() above in two ways: (1) intrinsics
    (fx, cx, cy; fy == fx, square pixels -- one focal node, see
    depthFrame.ts) are passed in LIVE from the connected camera's own
    reported calibration (depth_hello in server.py) rather than read from
    PROFILE, since the blaze unit actually plugged in may not match
    BLAZE_CAMERA_MATRIX above; (2) no distortion correction -- the blaze
    reports zero distortion coefficients in the XML this profile was built
    from (see BLAZE_DISTORTION_BROWN_CONRADY), matching the pure pinhole
    math already used by unprojectCell()/distanceMmAt() on the frontend.

    Returns (azimuth_degrees, elevation_degrees, reachable, reason,
    camera_point, turret_point) -- the last two (metres, camera-frame and
    turret-frame respectively) are the intermediate steps of the pipeline,
    included for debugging (see server.py's `turret_target` websocket
    command): they're what determines WHY a target is unreachable
    (pan-travel/tilt-travel/not-solvable), which the final angles alone don't
    show. Wider than pixel_to_turret_angles()'s (azimuth, elevation,
    reachable, reason) -- this function has exactly one caller (server.py),
    so widening it here doesn't ripple anywhere else.
    """
    z = depth_mm / 1000.0
    x = (u - cx) * z / fx
    y = -(v - cy) * z / fx
    camera_point = (x, y, z)
    turret_point = camera_point_to_turret_point(camera_point, profile)
    azimuth_degrees, elevation_degrees, reachable, reason = _turret_angles_with_reachability(turret_point, profile)
    return azimuth_degrees, elevation_degrees, reachable, reason, camera_point, turret_point


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Rayops target -> turret azimuth/elevation")
    subparsers = parser.add_subparsers(dest="mode", required=True)

    pixel_parser = subparsers.add_parser("pixel", help="Color-image pixel (u, v) + depth")
    pixel_parser.add_argument("u", type=float, help="Pixel column (0 = left edge)")
    pixel_parser.add_argument("v", type=float, help="Pixel row (0 = top edge)")
    pixel_parser.add_argument("depth_mm", type=float, help="Registered depth in millimetres")

    blaze_parser = subparsers.add_parser("blaze", help="Raw blaze Coord3D_ABC32f (X, Y, Z) in millimetres")
    blaze_parser.add_argument("x_mm", type=float)
    blaze_parser.add_argument("y_mm", type=float)
    blaze_parser.add_argument("z_mm", type=float)

    args = parser.parse_args()
    if args.mode == "pixel":
        azimuth, elevation, reachable, reason = pixel_to_turret_angles(args.u, args.v, args.depth_mm / 1000.0)
    else:
        azimuth, elevation, reachable, reason = blaze_target_to_turret_angles(args.x_mm, args.y_mm, args.z_mm)

    if azimuth is None:
        print(f"Not solvable: {reason}")
    else:
        print(f"azimuth (yaw)   = {azimuth:.4f} deg")
        print(f"elevation (pitch) = {elevation:.4f} deg")
        print(f"reachable = {reachable} ({reason})")

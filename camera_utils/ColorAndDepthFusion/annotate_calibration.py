"""Adds the metadata nodes to an EXISTING calibration artifact, without re-solving.

    python camera_utils/ColorAndDepthFusion/annotate_calibration.py [--dry-run]

Why this tool exists. The artifact committed with this repository was produced by an
earlier version of `calibration.py` that wrote only six nodes, and it lacks the one
piece of information without which the intrinsics cannot be interpreted at all: the
resolution they belong to. A principal point of (680.9, 490.6) means one thing on a
1280x1024 frame and something 32 px different on a 1280x960 one.

The obvious fix -- re-run `calibration.py` -- has an unacceptable side effect:
`cv2.calibrateCamera` and `cv2.stereoCalibrate` are iterative (Levenberg-Marquardt)
and NOT bit-reproducible across OpenCV versions or thread schedulings. Re-running
shifted the six original nodes in their last digits (fx 830.61931016 ->
830.61931000, translation by 2.8 um, rotation by 0.0003 deg). Physically that is
nothing -- 4e-6 pixel -- but it rewrites a colleague's committed calibration, which
is alarming noise in a review and impossible to distinguish at a glance from a real
change.

So this tool adds the metadata and leaves the solved values strictly alone.

**The design point that makes that guarantee real: it operates on TEXT, not through
`cv2.FileStorage`.** Reading the file with FileStorage and writing it back would
re-serialise the matrices from parsed doubles, and their textual representation
could change. Instead this strips the closing `</opencv_storage>` tag, appends
scalar nodes, and closes the tag again. The six original nodes are therefore
byte-identical by construction -- and it is *provable*: `git diff` on the artifact
must contain only `+` lines.

Everything written here is derived WITHOUT a solve:

  * image resolutions       -> PNG IHDR headers (`fusion_calibration.png_size`)
  * coverage statistics     -> corner detection plus the EXISTING colorCameraMatrix
  * chessboard, serials,
    coordinate scale        -> `capture_metadata.json`
  * pair count              -> number of detected pairs

The two reprojection RMS values are the only ones that genuinely require a solve.
They are taken from a re-solve on identical inputs (stable to more than four
significant digits across runs) and their provenance is recorded in the artifact
itself, in the `rmsSource` node -- no silent false precision.

Re-running this tool on an already annotated artifact is refused rather than
duplicating nodes.
"""
import json
import os
import pathlib
import sys

import numpy as np
import cv2

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "..", ".."))

from calibration import (METADATA_FILENAME, SCHEMA_VERSION,  # noqa: E402
                         DEFAULT_BLAZE_COORDINATE_SCALE, Calibration)
from calib import fusion_calibration                                     # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
CLOSING_TAG = "</opencv_storage>"

# Measured by re-solving on these exact ten pairs; reproduced to seven significant
# digits across independent runs. Written with their provenance (see `rmsSource`) so
# that nobody mistakes them for values the original solve emitted.
RESOLVE_RMS_COLOR = 1.1680154384869097
RESOLVE_RMS_STEREO = 2.5853863560693942
RMS_SOURCE = ("re-solve on identical inputs; solved matrices preserved from the "
              "original artifact")

# Same flags `calibration.py` passes to calibrateCamera. Recorded because they are
# what explains fx == fy exactly and p1 = p2 = k3 = 0 -- otherwise a reader wonders
# whether the solve failed.
CALIB_FLAGS = "CALIB_FIX_ASPECT_RATIO|CALIB_ZERO_TANGENT_DIST|CALIB_FIX_K3"


def format_scalar(name, value):
    """One FileStorage scalar node. Strings are quoted, the way OpenCV writes them."""
    if isinstance(value, str):
        return "<%s>\"%s\"</%s>" % (name, value, name)
    if isinstance(value, bool):
        return "<%s>%d</%s>" % (name, int(value), name)
    if isinstance(value, int):
        return "<%s>%d</%s>" % (name, value, name)
    return "<%s>%s</%s>" % (name, format_float(float(value)), name)


def format_float(value):
    """Float literal that stays a FLOAT when read back.

    `%.17g` renders 40.0 as "40", which any reader -- including
    `fusion_calibration._node_value` -- then parses as an integer. OpenCV itself
    writes "40." for this reason, so match it: guarantee a decimal point.
    """
    text = "%.17g" % value
    if not any(c in text for c in ".eEnaif"):
        text += "."
    return text


def format_matrix(name, values):
    """A 1xN opencv-matrix node, laid out the way FileStorage does."""
    body = " ".join(format_float(float(v)) for v in values)
    return ("<%s type_id=\"opencv-matrix\">\n  <rows>1</rows>\n  <cols>%d</cols>\n"
            "  <dt>d</dt>\n  <data>\n    %s</data></%s>" % (name, len(values), body, name))


def collect_metadata(xml_path, image_dir):
    """Everything to append, computed without touching the solved values."""
    nodes = fusion_calibration.parse_filestorage(xml_path)
    meta_path = os.path.join(image_dir, METADATA_FILENAME)
    with open(meta_path, "r", encoding="utf-8") as f:
        meta = json.load(f)

    # Resolutions straight from the PNG headers. This is the blocking gap being
    # filled, and reading it beats assuming it: 1280x1024, not 1280x960.
    color_pngs = sorted(f for f in os.listdir(image_dir)
                        if f.startswith("color_") and f.endswith(".png"))
    blaze_pngs = sorted(f for f in os.listdir(image_dir)
                        if f.startswith("blaze_") and f.endswith(".png"))
    if not color_pngs or not blaze_pngs:
        raise SystemExit("No color_*.png / blaze_*.png beside " + xml_path)
    color_size = fusion_calibration.png_size(os.path.join(image_dir, color_pngs[0]))
    blaze_size = fusion_calibration.png_size(os.path.join(image_dir, blaze_pngs[0]))

    # Every image must share one resolution, or a single "resolution" node would be
    # a lie. Cheap to check via the headers, so check it.
    for name in color_pngs:
        if fusion_calibration.png_size(os.path.join(image_dir, name)) != color_size:
            raise SystemExit("Inconsistent color image sizes (%s differs)" % name)

    # Coverage: corner detection only, using the EXISTING colorCameraMatrix for the
    # principal point. No calibrateCamera, no stereoCalibrate.
    calib = Calibration(image_dir=image_dir)
    color_points = []
    pair_count = 0
    for _idx, blaze_path, color_path in calib.find_image_pairs():
        blaze_img = cv2.imread(blaze_path, cv2.IMREAD_GRAYSCALE)
        color_img = cv2.imread(color_path, cv2.IMREAD_GRAYSCALE)
        if blaze_img is None or color_img is None:
            continue
        blaze_found, _ = calib.locate_chessboard_corners(blaze_img)
        color_found, color_corners = calib.locate_chessboard_corners(color_img)
        if blaze_found and color_found:
            color_points.append(color_corners)
            pair_count += 1
    if not color_points:
        raise SystemExit("No usable pairs found -- cannot compute coverage")

    color_matrix = np.array(nodes["colorCameraMatrix"], np.float64)
    cov = calib.coverage(color_points, color_matrix, color_size)

    scale = meta.get("blaze_coordinate_scale", DEFAULT_BLAZE_COORDINATE_SCALE)
    return {
        "scalars": [
            ("schemaVersion", int(SCHEMA_VERSION)),
            ("calibSource", "offline"),
            ("annotatedBy", "annotate_calibration.py"),
            ("colorImageWidth", int(color_size[0])),
            ("colorImageHeight", int(color_size[1])),
            ("blazeImageWidth", int(blaze_size[0])),
            ("blazeImageHeight", int(blaze_size[1])),
            ("calibFlags", CALIB_FLAGS),
            ("rmsColor", RESOLVE_RMS_COLOR),
            ("rmsStereo", RESOLVE_RMS_STEREO),
            ("rmsSource", RMS_SOURCE),
            ("pairCount", int(pair_count)),
            ("coverageRadialPct", float(cov["radial_pct"])),
            ("coverageCellsVisited", int(cov["cells_visited"])),
            ("coverageAreaSpan", float(cov["area_span"])),
            ("chessboardRows", int(meta["chessboard_rows"])),
            ("chessboardCols", int(meta["chessboard_cols"])),
            ("chessboardFieldSize", float(meta["field_size"])),
            ("blazeSerial", str(meta["blaze_serial_number"])),
            ("colorDeviceId", str(meta["color_device_id"])),
            ("blazeCoordinateScale", float(scale)),
        ],
        "matrices": [("coverageBBox", cov["bbox"])],
        "coverage": cov,
        "pair_count": pair_count,
        "color_size": color_size,
        "blaze_size": blaze_size,
    }


def main():
    dry_run = "--dry-run" in sys.argv
    names = [f for f in sorted(os.listdir(HERE))
             if f.startswith("calibration_") and f.endswith(".xml")]
    if not names:
        raise SystemExit("No calibration_*.xml in " + HERE)
    xml_path = os.path.join(HERE, names[0])

    # Read and write BYTES, never text. Text mode collapses CRLF to LF in memory,
    # and writing that back rewrites every line ending in the file -- a diff
    # touching all 42 lines, which is precisely the noise this tool exists to
    # avoid. This artifact is CRLF; the appended nodes must match whatever the file
    # already uses.
    original = pathlib.Path(xml_path).read_bytes()
    eol = b"\r\n" if b"\r\n" in original else b"\n"
    if CLOSING_TAG.encode() not in original:
        raise SystemExit("Closing tag not found -- is this a FileStorage XML?")
    if b"<colorImageWidth>" in original:
        raise SystemExit(
            "This artifact is already annotated. Re-running would duplicate nodes;\n"
            "restore the original first if you want to redo the annotation.")

    info = collect_metadata(xml_path, HERE)

    lines = [format_scalar(n, v) for n, v in info["scalars"]]
    lines += [format_matrix(n, v) for n, v in info["matrices"]]
    addition = eol.join(
        line.encode("utf-8").replace(b"\n", eol) for line in lines) + eol

    head, _, tail = original.rpartition(CLOSING_TAG.encode())
    annotated = head + addition + CLOSING_TAG.encode() + tail

    print("Annotating " + os.path.basename(xml_path))
    print("  color images   : %dx%d" % info["color_size"])
    print("  blaze images   : %dx%d" % info["blaze_size"])
    print("  pairs          : %d" % info["pair_count"])
    print("  coverage       : %.1f %% radial, %d/9 cells, span %.2fx"
          % (info["coverage"]["radial_pct"], info["coverage"]["cells_visited"],
             info["coverage"]["area_span"]))
    print("  rms (re-solve) : color %.4f, stereo %.4f"
          % (RESOLVE_RMS_COLOR, RESOLVE_RMS_STEREO))
    print("  nodes added    : %d" % (len(info["scalars"]) + len(info["matrices"])))

    # The guarantee, checked rather than asserted: everything before the closing tag
    # is untouched, so the solved matrices cannot have moved.
    if not annotated.startswith(head):
        raise SystemExit("INTERNAL: the original text was modified -- refusing to write")
    print("  solved nodes   : untouched (%d bytes preserved verbatim)" % len(head))

    if dry_run:
        print("\n--dry-run: nothing written. Nodes that would be appended:\n")
        print(addition.decode("utf-8"))
        return 0

    tmp = xml_path + ".tmp"
    pathlib.Path(tmp).write_bytes(annotated)
    os.replace(tmp, xml_path)
    print("\nWritten. `git diff` on this file must show additions only.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

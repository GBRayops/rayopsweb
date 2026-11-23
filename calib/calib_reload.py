"""Relit une session d'étalonnage déjà capturée, pour la rouvrir dans l'assistant.

Le disque ne garde que les PNG (`color_N.png` / `blaze_N.png`) et, si la
session a été résolue, `capture_metadata.json` : les coins des poses n'y sont
pas. On les re-détecte donc, avec `calib_detect` — le même appel que les
publishers, donc le même ordre de coins et la même couverture.

Lancé EN SOUS-PROCESS par `server.py` (`python -m calib.calib_reload DIR`), pour
la même raison que `calib_solver` : `server.py` n'importe jamais cv2, et
détecter 25 paires plein cadre tiendrait le GIL plusieurs secondes.

Sortie : un seul objet JSON sur stdout.
"""
import glob
import json
import os
import re
import sys

import cv2

from calib import calib_detect

DEFAULT_ROWS = 8
DEFAULT_COLS = 5
DEFAULT_FIELD_SIZE_MM = 40.0


def _board(directory):
    """Géométrie de mire : celle des métadonnées si la session en a, sinon celle
    des publishers par défaut (`calib_link.ROWS/COLS`)."""
    board = {"rows": DEFAULT_ROWS, "cols": DEFAULT_COLS,
             "field_size_mm": DEFAULT_FIELD_SIZE_MM}
    try:
        with open(os.path.join(directory, "capture_metadata.json"), encoding="utf-8") as fh:
            meta = json.load(fh)
        board = {"rows": int(meta.get("chessboard_rows", DEFAULT_ROWS)),
                 "cols": int(meta.get("chessboard_cols", DEFAULT_COLS)),
                 "field_size_mm": float(meta.get("field_size", DEFAULT_FIELD_SIZE_MM))}
    except (OSError, ValueError, TypeError):
        pass
    return board


def reload_session(directory):
    board = _board(directory)
    rows, cols = board["rows"], board["cols"]
    poses = []
    width = height = 0
    for color_path in glob.glob(os.path.join(directory, "color_*.png")):
        match = re.search(r"color_(\d+)\.png$", os.path.basename(color_path))
        if not match:
            continue
        pose_id = int(match.group(1))
        blaze_path = os.path.join(directory, "blaze_%d.png" % pose_id)
        color = cv2.imread(color_path, cv2.IMREAD_GRAYSCALE)
        blaze = cv2.imread(blaze_path, cv2.IMREAD_GRAYSCALE)
        if color is None or blaze is None:
            poses.append({"pose_id": pose_id, "ok": False, "reject": "no_reply",
                          "detail": "calib_depth" if blaze is None else "calib_color",
                          "skew_ms": None, "drift_px": None, "corners": None})
            continue
        height, width = color.shape[:2]
        # La paire ne compte que si la mire est vue des DEUX côtés, comme dans
        # `Calibration.collect_points` : le solveur écarterait l'autre.
        color_ok, corners = calib_detect.detect(color, rows, cols, subpix=True)
        blaze_ok, _ = calib_detect.detect(blaze, rows, cols, subpix=False)
        if not (color_ok and blaze_ok):
            missing = [r for r, ok in (("calib_color", color_ok), ("calib_depth", blaze_ok))
                       if not ok]
            poses.append({"pose_id": pose_id, "ok": False, "reject": "not_found",
                          "detail": ", ".join(missing),
                          "skew_ms": None, "drift_px": None, "corners": None})
            continue
        poses.append({"pose_id": pose_id, "ok": True, "reject": None,
                      "skew_ms": None, "drift_px": None,
                      "corners": [[float(x), float(y)] for x, y in corners]})
    poses.sort(key=lambda p: p["pose_id"])
    return {"ok": True, "width": width, "height": height, "board": board,
            "poses": poses}


def main(argv):
    if len(argv) != 1 or not os.path.isdir(argv[0]):
        json.dump({"ok": False, "error": "usage: calib_reload DIR"}, sys.stdout)
        return 1
    json.dump(reload_session(os.path.abspath(argv[0])), sys.stdout)
    sys.stdout.write("\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

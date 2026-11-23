"""
One-off helper to generate capture_metadata.json for image pairs that were already captured
(e.g. with an older version of the acquisition script) before capture_images.py started writing
this file automatically.

This connects briefly to the cameras to read the blaze intrinsics and device identifiers, then
writes capture_metadata.json in this directory. It does not take any new images. After running
this once, calibration.py can be used normally.
"""

import glob
import os
import re
import traceback

from capture_images import ImageAcquisition


def count_image_pairs(image_dir):
    blaze_files = glob.glob(os.path.join(image_dir, "blaze_*.png"))
    count = 0
    for blaze_path in blaze_files:
        match = re.search(r"blaze_(\d+)\.png$", os.path.basename(blaze_path))
        if not match:
            continue
        idx = match.group(1)
        color_path = os.path.join(image_dir, "color_" + idx + ".png")
        if os.path.exists(color_path):
            count += 1
    return count


def main():
    image_dir = os.path.dirname(os.path.abspath(__file__))
    cnt = count_image_pairs(image_dir)
    if cnt == 0:
        print("No blaze_*.png / color_*.png image pairs found in", image_dir)
        return

    print("Found", cnt, "existing image pairs. Connecting to cameras to read metadata...")

    acquisition = ImageAcquisition()
    try:
        acquisition.setup_blaze()
        acquisition.setup_2Dcamera()
        acquisition.save_metadata(cnt)
    finally:
        if hasattr(acquisition, "ia_blaze"):
            acquisition.close_blaze()
        if hasattr(acquisition, "ia_gev"):
            acquisition.close_2DCamera()
        acquisition.close_harvesters()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        traceback.print_exc()

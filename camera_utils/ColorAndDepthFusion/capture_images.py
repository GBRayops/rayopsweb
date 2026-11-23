"""
This sample demonstrates how to capture chessboard image pairs from a system consisting of a
Basler GigE color camera and a Basler blaze camera, for later use by calibration.py.

The project now consists of three files:
 - capture_images.py: connects to the cameras and saves chessboard image pairs to disk.
 - calibration.py: performs the calibration offline, from the saved images.
 - fusion.py: uses the resulting calibration file to fuse color and depth data.

To do this, take several images of a chessboard by pressing the S key, then press Q to
finish. For the calibration, 10 to 15 images of different areas of the chessboard should be
taken, covering the whole field of view. A suitable chessboard is provided with this sample.
This should be printed as DIN A3 (297 x 420 mm), so that the squares have a side length of
40 mm each. If the side length of the squares in your printout is different, adjust the
specified size in the calibration program. Capturing images only needs to be performed once
or whenever the configuration of the system is changed. This is the case when you change,
e.g., the position of a camera.

The application note "Merging Color Data of Basler 2D Cameras with Basler blaze Depth Data"
(AW001665) explains how by combining a 3D camera with a 2D color camera, depth values can be
displayed in true RGB colors. For more information and to download the application note,
visit: https://www.baslerweb.com/blaze-rgbd
"""

import argparse
import glob
import json
import os
import platform
import re
import sys
import traceback

# This is used for reshaping the image buffers.
import numpy as np

# This is used for visualization and debayering.
import cv2

from calibration_paths import default_image_dir, require_writable_directory


# Chessboard size
chessboard_rows = 8
chessboard_cols = 5
field_size = 40  # mm

# Name of the metadata file consumed by calibration.py.
METADATA_FILENAME = "capture_metadata.json"


BAYER_FORMATS = {"BayerGR8": cv2.COLOR_BayerGR2GRAY,
                 "BayerRG8": cv2.COLOR_BayerRG2GRAY,
                 "BayerBG8": cv2.COLOR_BayerBG2GRAY,
                 "BayerGB8": cv2.COLOR_BayerGB2GRAY}


def find_producer(name):
    """ Helper for the GenTL producers from the environment path.
    """
    paths = os.environ['GENICAM_GENTL64_PATH'].split(os.pathsep)

    if platform.system() == "Linux":
        paths.append('/opt/pylon/lib/gentlproducer/gtl/')

    for path in paths:
        path += os.path.sep + name
        if os.path.exists(path):
            return path
    return ""


class ImageAcquisition:
    def __init__(self, image_dir=None, force=False):
        self.image_dir = require_writable_directory(image_dir or default_image_dir(), force)
        os.makedirs(self.image_dir, exist_ok=True)
        # Load the hardware stack only after argument parsing and path protection.
        from harvesters.core import Harvester
        # Create Harvester instances.
        self.h = Harvester()

        # Location of the Basler blaze GenTL producer.
        if platform.system() == "Windows" or platform.system() == "Linux":
            path_to_blaze_cti = find_producer("ProducerBaslerBlazePylon.cti")
            path_to_gev_cti = find_producer("ProducerGEV.cti")
        else:
            print(f"{platform.system()} is not supported")
            assert False

        # Add producer to Harvester.
        assert os.path.exists(path_to_blaze_cti)
        assert os.path.exists(path_to_gev_cti)

        self.h.add_file(path_to_blaze_cti)
        self.h.add_file(path_to_gev_cti)

        # Update device list.
        self.h.update()

        # Print device list.
        print(self.h.device_info_list)

    def setup_blaze(self):
        # Connect to first blaze camera.
        dev_info = next(
            (d for d in self.h.device_info_list if str(d.model).startswith('blaze')), None)
        if dev_info is not None:
            self.ia_blaze = self.h.create({"model":dev_info.model, "serial_number":dev_info.serial_number})
            print("Connected to blaze camera: {}".format(
                self.ia_blaze.remote_device.node_map.DeviceSerialNumber.value))
        else:
            print("No blaze camera found.")
            raise RuntimeError

        # Disable depth data.
        self.ia_blaze.remote_device.node_map.ComponentSelector.value = "Range"
        self.ia_blaze.remote_device.node_map.ComponentEnable.value = False
        self.ia_blaze.remote_device.node_map.PixelFormat.value = "Coord3D_C16"

        # Enable the intensity image.
        self.ia_blaze.remote_device.node_map.ComponentSelector.value = "Intensity"
        self.ia_blaze.remote_device.node_map.ComponentEnable.value = True
        self.ia_blaze.remote_device.node_map.PixelFormat.value = "Mono16"

        # Disable the confidence map.
        self.ia_blaze.remote_device.node_map.ComponentSelector.value = "Confidence"
        self.ia_blaze.remote_device.node_map.ComponentEnable.value = False
        self.ia_blaze.remote_device.node_map.PixelFormat.value = "Confidence16"

        # Reduce exposure time to avoid overexposure at close range.
        self.ia_blaze.remote_device.node_map.ExposureTime.value = 250

        # Switch off gamma correction for accurate corner detection.
        self.ia_blaze.remote_device.node_map.GammaCorrection.value = False

        # Configure the camera for software triggering.
        self.ia_blaze.remote_device.node_map.TriggerMode.value = "On"
        self.ia_blaze.remote_device.node_map.TriggerSource.value = "Software"

        # Disable GenDC. This mode is currently not supported by the python GenICam module.
        self.ia_blaze.remote_device.node_map.GenDCStreamingMode.value = "Off"

        # Start image acquisition.
        self.ia_blaze.start()

    def setup_2Dcamera(self):
        # Connect to the first available 2D camera. Ignore blaze cameras, which will
        # be enumerated as well.
        dev_info = next(
            (d for d in self.h.device_info_list if 'blaze' not in d.model), None)
        if dev_info is not None:
            self.ia_gev = self.h.create({"serial_number":dev_info.serial_number})
            print("Connected to ace camera: {}".format(
                dev_info.serial_number))
        else:
            print("No 2D camera found.")
            raise RuntimeError

        # Figure out which 8-bit Bayer pixel format the camera supports.
        # If the camera supports an 8-bit Bayer format, enable the format.
        # Otherwise, exit the program.
        bayer_pattern = next((pf for pf in self.ia_gev.remote_device.node_map.PixelFormat.symbolics
                              if pf in BAYER_FORMATS), None)
        if bayer_pattern is not None:
            self.ia_gev.remote_device.node_map.PixelFormat.value = bayer_pattern
        else:
            print("The camera does not provide Bayer pattern-encoded 8-bit color images.")
            raise RuntimeError

        # Configure the camera for software triggering.
        # Each software trigger will start the acquisition of one single frame.
        self.ia_gev.remote_device.node_map.AcquisitionMode.value = "Continuous"
        self.ia_gev.remote_device.node_map.TriggerSelector.value = "FrameStart"
        self.ia_gev.remote_device.node_map.TriggerMode.value = "On"
        self.ia_gev.remote_device.node_map.TriggerSource.value = "Software"

        # Start image acquisition.
        self.ia_gev.start()

    def close_blaze(self):
        # Stop image acquisition.
        self.ia_blaze.stop()
        self.ia_blaze.remote_device.node_map.TriggerMode.value = "Off"

        # Disconnect from camera.
        self.ia_blaze.destroy()

    def close_2DCamera(self):
        # Stop image acquisition.
        self.ia_gev.stop()
        self.ia_gev.remote_device.node_map.TriggerMode.value = "Off"

        # Disconnect from camera.
        self.ia_gev.destroy()

    def close_harvesters(self):
        # Remove the CTI file and reset Harvester.
        self.h.reset()

    def get_image_blaze(self):
        with self.ia_blaze.fetch() as buffer:
            # Warning: The buffer is only valid in the with statement and will be destroyed
            # when you leave the scope.
            # If you want to use the buffers outside of the with scope, you have to use np.copy()
            # to make a deep copy of the image.

            # Create an alias of the image components:
            intensity = buffer.payload.components[0]

            # Reshape the intensity image into a 2D array:
            _2d_intensity = intensity.data.reshape(
                intensity.height, intensity.width)
            gray = _2d_intensity/256.0
            gray = np.uint8(gray)

            return gray

    def get_image_2DCamera(self):
        with self.ia_gev.fetch() as buffer:
            # Warning: The buffer is only valid in the with statement and will be destroyed
            # when you leave the scope.
            # If you want to use the buffers outside of the with scope, you have to use np.copy()
            # to make a deep copy of the image.

            # Create an alias of the image component:
            image = buffer.payload.components[0]

            # Reshape the image into a 2D array:
            _2d = image.data.reshape(image.height, image.width)

            # Debayer the image to a grayscale image.
            gray = cv2.cvtColor(_2d, BAYER_FORMATS[image.data_format])

            return gray

    def locate_chessboard_corners(self, gray):
        # Find the chess board corners. This is only used here to give live feedback to the
        # user about whether the chessboard is currently detected in both images; the actual
        # corner points used for calibration are recomputed by calibration.py.
        ret, corners = cv2.findChessboardCorners(
            gray, (chessboard_rows, chessboard_cols))
        return ret

    def save_metadata(self, cnt):
        # Save the blaze intrinsics and device identifiers so that calibration.py can run
        # entirely offline, without needing to reconnect to the cameras.
        dirname = self.image_dir

        def node(name, default=None):
            # Some of these nodes are absent on older blaze firmware; a missing one
            # must degrade the metadata, not abort a capture session the operator
            # has just spent ten minutes on.
            try:
                return self.ia_blaze.remote_device.node_map.get_node(name).value
            except Exception:
                return default

        metadata = {
            "chessboard_rows": chessboard_rows,
            "chessboard_cols": chessboard_cols,
            "field_size": field_size,
            "num_images": cnt,
            "blaze_serial_number": str(self.ia_blaze.remote_device.node_map.DeviceSerialNumber.value),
            "color_device_id": str(self.ia_gev.remote_device.node_map.DeviceID.value),
            "blaze_focal_length": float(self.ia_blaze.remote_device.node_map.Scan3dFocalLength.value),
            "blaze_principal_point_u": float(self.ia_blaze.remote_device.node_map.Scan3dPrincipalPointU.value),
            "blaze_principal_point_v": float(self.ia_blaze.remote_device.node_map.Scan3dPrincipalPointV.value),
            # Raw-unit to millimetre factor. Range values are NOT millimetres, and
            # anything replaying or reconstructing depth from these captures needs
            # this number; it used to be knowable only by reading blaze_camera.py.
            "blaze_coordinate_scale": float(node("Scan3dCoordinateScale", 0.15259)),
            "blaze_invalid_data_value": int(node("Scan3dInvalidDataValue", 0) or 0),
            "blaze_width": int(node("Width", 640)),
            "blaze_height": int(node("Height", 480)),
        }
        path = os.path.join(dirname, METADATA_FILENAME)
        with open(path, "w") as f:
            json.dump(metadata, f, indent=2)
        print("Wrote capture metadata to", path)

    def run(self):
        # Set up the cameras.
        self.setup_blaze()
        self.setup_2Dcamera()

        print('')
        print('Image acquisition for camera system calibration')
        print('  - Press "s" in one of the image windows to capture images of the chessboard')
        print('  - Press "q" in one of the image windows to finish and save capture metadata')
        print('')
        print('About 10 to 15 images should be taken from different positions covering the entire field of view.')
        print('Capture directory: ' + self.image_dir)
        print('Once finished, run calibration.py --check --image-dir with this directory.')
        print('')

        # Resume a session without replacing existing pairs (including orphans).
        indices = [int(re.search(r"_(\d+)\.png$", path).group(1))
                   for pattern in ("blaze_*.png", "color_*.png")
                   for path in glob.glob(os.path.join(self.image_dir, pattern))
                   if re.search(r"_(\d+)\.png$", path)]
        cnt = max(indices, default=-1) + 1
        start_count = cnt
        while True:
            # To optimize bandwidth usage, the color camera is triggered first to
            # allow it to already transfer image data while the blaze camera is still internally
            # processing the acquired raw data.
            self.ia_gev.remote_device.node_map.TriggerSoftware.execute()
            self.ia_blaze.remote_device.node_map.TriggerSoftware.execute()

            blaze_img = self.get_image_blaze()
            color_img = self.get_image_2DCamera()

            # Show the captured images.
            cv2.imshow('blaze image', blaze_img)
            cv2.imshow('color image', color_img)

            k = cv2.waitKey(5) & 0xFF
            if k == 27 or k == ord('q'):

                # Finish and close program.
                break

            elif k == ord('s'):

                # Detect chessboard corner points, just to give immediate feedback. The actual
                # corner points used for calibration are computed later by calibration.py.
                blaze_found = self.locate_chessboard_corners(blaze_img)
                color_found = self.locate_chessboard_corners(color_img)

                if blaze_found and color_found:
                    print('Saved images from position', cnt + 1)
                    # Keep images beside this session's metadata.
                    dirname = self.image_dir
                    cv2.imwrite(os.path.join(dirname, "blaze_" + str(cnt) + ".png"), blaze_img)
                    cv2.imwrite(os.path.join(dirname, "color_" + str(cnt) + ".png"), color_img)
                    cnt = cnt + 1
                else:
                    print(
                        'Chessboard was not found. Please make sure that the chessboard is completely visible in both camera images.')

        if cnt > start_count:
            self.save_metadata(cnt)
        else:
            print('No images were captured, metadata was not written.')

        # Close the camera and release the producers.
        self.close_blaze()
        self.close_2DCamera()
        self.close_harvesters()


def main(argv=None):
    parser = argparse.ArgumentParser(description="Capture calibration chessboard pairs.")
    parser.add_argument("--image-dir", help="output directory (default: calibration/<timestamp>/)")
    parser.add_argument("--force", action="store_true",
                        help="allow writing into the versioned sample directory")
    args = parser.parse_args(argv)
    sample = None
    try:
        sample = ImageAcquisition(args.image_dir, force=args.force)
        sample.run()
        return 0
    except ValueError as exc:
        print(str(exc), file=sys.stderr)
        return 1
    except Exception:
        traceback.print_exc()
        if sample is not None:
            sample.close_harvesters()
        return 1


if __name__ == "__main__":
    sys.exit(main())

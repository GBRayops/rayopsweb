"""Coverage acceptance and write protection, without camera hardware."""
import contextlib
import io
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

import calibration as cal
import capture_images
import verify_fusion
from calibration_paths import SAMPLE_DIR, RUNTIME_DIR, default_image_dir, require_writable_directory


ROWS, COLS = 8, 5


def corners(cx, cy, half=30, tilt=1.0):
    """A ROWS x COLS corner grid in findChessboardCorners order, centred on (cx, cy).

    Four points were enough while the guard only looked at centroids, radii and
    bounding boxes. The tilt threshold reads the four OUTER corners of a full
    grid, so a four-point stand-in now silently rates every pose as flat --
    which is why the helper builds the real thing.

    `tilt` foreshortens one edge relative to its opposite, i.e. it fakes exactly
    the perspective that `calibration.tilt_ratio` measures. tilt=1.0 is a board
    parallel to the sensor.
    """
    pts = []
    for j in range(COLS):                       # index = i + j*ROWS
        v = j / (COLS - 1.0)
        width = 2.0 * half * (1.0 - (1.0 - 1.0 / tilt) * v)
        for i in range(ROWS):
            u = i / (ROWS - 1.0)
            pts.append([cx + (u - 0.5) * width, cy + (v - 0.5) * 2.0 * half])
    return np.array(pts, np.float32).reshape(-1, 1, 2)


def poses():
    """Eight poses that meet every threshold: spread over the frame, one much
    larger than the rest, and two clearly tilted."""
    places = [(100, 100), (450, 100), (800, 100),
              (100, 450), (450, 450), (800, 450),
              (100, 800), (800, 800)]
    return [corners(x, y, 60 if i == 0 else 30, tilt=1.4 if i in (2, 5) else 1.0)
            for i, (x, y) in enumerate(places)]


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.session = cal.Calibration(str(SAMPLE_DIR))
        self.k = np.array([[1., 0., 450.], [0., 1., 450.], [0., 0., 1.]])
        self.points = poses()

    def verdict(self, points, rms=None):
        """The failing slugs, as a set.

        Asserting on slugs rather than on substrings of the sentences is the
        point of the (slug, text) pairs: the wizard renders its own French from
        the slug, so the slug is the contract and the sentence is free to be
        reworded without touching a single test.
        """
        cov = self.session.coverage(points, self.k, (900, 900))
        return {slug for slug, _text in cal.coverage_verdict(cov, len(points), rms)}

    def test_good_coverage(self):
        self.assertEqual(self.verdict(self.points, 1.5), set())

    def test_pair_floor(self):
        self.assertIn('few_pairs', self.verdict(self.points[:7]))

    def test_radial_floor(self):
        points = [(p - 450) * .2 + 450 for p in self.points]
        self.assertIn('low_coverage', self.verdict(points))

    def test_cell_floor(self):
        points = [self.points[i % 4] for i in range(8)]
        self.assertIn('few_cells', self.verdict(points))

    def test_edge_floor(self):
        # Edge occupancy is necessarily coupled to the total occupied cells.
        self.assertIn('few_edge_cells', self.verdict([corners(450, 450)] * 8))

    def test_area_span_floor(self):
        points = [corners(*p.reshape(-1, 2).mean(axis=0)) for p in self.points]
        self.assertIn('low_area_span', self.verdict(points))

    def test_stereo_rms_ceiling(self):
        self.assertIn('high_rms', self.verdict(self.points, 1.51))

    def test_nonfinite_metrics_rejected(self):
        for value in (float('nan'), float('inf')):
            self.assertTrue(self.verdict(self.points, value))
            for key in ('radial_pct', 'area_span'):
                cov = self.session.coverage(self.points, self.k, (900, 900))
                cov[key] = value
                self.assertTrue(cal.coverage_verdict(cov, 8))

    def test_exact_thresholds(self):
        cov = dict(radial_pct=60., cells_visited=5,
                   cells=[True]*5 + [False]*4, area_span=2.5,
                   tilt_poses=cal.MIN_TILT_POSES)
        self.assertEqual(cal.coverage_verdict(cov, 8, 1.5), [])

    def test_tilt_floor(self):
        flat = [corners(x, y, 60 if i == 0 else 30)
                for i, (x, y) in enumerate([(100, 100), (450, 100), (800, 100),
                                            (100, 450), (450, 450), (800, 450),
                                            (100, 800), (800, 800)])]
        self.assertIn('few_tilted', self.verdict(flat))
        self.assertNotIn('few_tilted', self.verdict(self.points))

    def test_tilt_ratio_reads_edges_not_diagonals(self):
        """A board tilted about one of its own axes keeps both diagonals equal.

        This is why the threshold is an edge ratio: measured on the ten shipped
        reference pairs, the diagonal ratio rates pose 4 at 1.04 (flat) where
        the edge ratio rates it 1.27 (clearly tilted).
        """
        pts = corners(450, 450, 100, tilt=1.4).reshape(-1, 2)
        p0, p1 = pts[0], pts[ROWS - 1]
        p2, p3 = pts[(COLS - 1) * ROWS], pts[-1]
        diagonals = sorted([np.hypot(*(p0 - p3)), np.hypot(*(p1 - p2))])
        self.assertAlmostEqual(diagonals[1] / diagonals[0], 1.0, places=6)
        self.assertAlmostEqual(cal.tilt_ratio(pts, ROWS, COLS), 1.4, places=4)

    def test_tilt_missing_from_older_coverage_dict_is_not_a_failure(self):
        """A caller that predates the threshold must degrade, not crash."""
        cov = dict(radial_pct=60., cells_visited=5,
                   cells=[True]*5 + [False]*4, area_span=2.5)
        self.assertEqual(cal.coverage_verdict(cov, 8, 1.5), [])

    def test_check_never_solves_or_writes_even_with_force(self):
        self.session.force = True
        with patch.object(self.session, 'collect_points', return_value=(
                [None]*8, self.points, self.points, (900, 900), (640, 480))), \
                patch.object(self.session, 'color_calibration') as solve, \
                patch.object(self.session, 'write_calibration') as write, \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertTrue(self.session.check()["ok"])
            solve.assert_not_called()
            write.assert_not_called()

    def test_refusal_preserves_artifact_and_force_writes(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.session.image_dir = tmp
            artifact = Path(tmp) / ('calibration_' + self.session.metadata['blaze_serial_number']
                                   + '_' + self.session.metadata['color_device_id'] + '.xml')
            artifact.write_text('existing artifact')
            with patch.object(self.session, 'collect_points', return_value=(
                    [None]*8, self.points, self.points, (900, 900), (640, 480))), \
                    patch.object(self.session, 'color_calibration', return_value=(self.k, np.zeros(5), 1.)), \
                    patch.object(self.session, 'stereo_calibration', return_value=(np.eye(3), np.zeros((3, 1)), 2.)), \
                    contextlib.redirect_stdout(io.StringIO()):
                refused = self.session.solve()
                self.assertFalse(refused["ok"])
                self.assertFalse(refused["solved"])
                self.assertEqual(artifact.read_text(), 'existing artifact')
                self.session.force = True
                forced = self.session.solve()
                self.assertTrue(forced["solved"])
                # --force WRITES without declaring the result sound: the
                # defects stay listed, which is what the wizard displays.
                self.assertFalse(forced["ok"])
                self.assertTrue(forced["forced"])
                self.assertEqual(forced["xml"], str(artifact))
                self.assertIn('rmsStereo', artifact.read_text())

    def test_sample_and_alias_protected(self):
        with tempfile.TemporaryDirectory() as tmp:
            alias = Path(tmp) / 'alias'
            alias.symlink_to(SAMPLE_DIR, target_is_directory=True)
            for path in (SAMPLE_DIR, alias, SAMPLE_DIR / 'nested'):
                with self.assertRaisesRegex(ValueError, 'reference pairs'):
                    require_writable_directory(path)
                self.assertEqual(require_writable_directory(path, force=True), str(path.resolve()))
            with patch.object(self.session, 'collect_points') as collect:
                with self.assertRaises(ValueError):
                    self.session.solve()
                collect.assert_not_called()

    def test_capture_refuses_before_camera_access(self):
        with self.assertRaises(ValueError):
            capture_images.ImageAcquisition(str(SAMPLE_DIR))
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(capture_images.main(['--image-dir', str(SAMPLE_DIR)]), 1)
            self.assertEqual(cal.main(['--image-dir', str(SAMPLE_DIR)]), 1)

    def test_capture_resume_preserves_existing_pairs(self):
        from unittest.mock import MagicMock
        with tempfile.TemporaryDirectory() as tmp:
            existing = Path(tmp) / 'blaze_7.png'
            existing.write_bytes(b'existing image')
            acquisition = capture_images.ImageAcquisition.__new__(capture_images.ImageAcquisition)
            acquisition.image_dir = tmp
            acquisition.ia_gev = MagicMock()
            acquisition.ia_blaze = MagicMock()
            for name in ('setup_blaze', 'setup_2Dcamera', 'close_blaze',
                         'close_2DCamera', 'close_harvesters', 'save_metadata'):
                setattr(acquisition, name, MagicMock())
            acquisition.get_image_blaze = lambda: np.zeros((10, 10), np.uint8)
            acquisition.get_image_2DCamera = acquisition.get_image_blaze
            acquisition.locate_chessboard_corners = lambda image: True
            with patch.object(capture_images.cv2, 'imshow'), \
                    patch.object(capture_images.cv2, 'waitKey', side_effect=[ord('s'), ord('q')]), \
                    contextlib.redirect_stdout(io.StringIO()):
                acquisition.run()
            self.assertEqual(existing.read_bytes(), b'existing image')
            self.assertTrue((Path(tmp) / 'blaze_8.png').exists())
            self.assertTrue((Path(tmp) / 'color_8.png').exists())
            acquisition.save_metadata.assert_called_once_with(9)

    def test_old_half_square_quad_is_rejected(self):
        old_quad = verify_fusion.plane_depth.board_quad_object(8, 5, 40, margin_ratio=.5)
        with patch.object(verify_fusion.plane_depth, 'board_quad_object', return_value=old_quad), \
                contextlib.redirect_stdout(io.StringIO()):
            self.assertFalse(verify_fusion.check_quad_extent(8, 5, 40))

    def test_verifier_reads_selected_directory_and_rejects_ambiguity(self):
        with tempfile.TemporaryDirectory() as tmp:
            (Path(tmp) / 'capture_metadata.json').write_text('{"session": "selected"}')
            self.assertEqual(verify_fusion.load_metadata(tmp), {'session': 'selected'})
            for name in ('calibration_a.xml', 'calibration_b.xml'):
                (Path(tmp) / name).touch()
            with self.assertRaisesRegex(SystemExit, 'Un seul'):
                verify_fusion.load_calibration(tmp)

    def test_defaults_do_not_use_sample(self):
        self.assertEqual(Path(default_image_dir()).parent, RUNTIME_DIR)
        self.assertNotEqual(RUNTIME_DIR, SAMPLE_DIR)
        with contextlib.redirect_stderr(io.StringIO()) as output:
            self.assertEqual(cal.main([]), 1)
        self.assertIn('Capture metadata not found', output.getvalue())


if __name__ == '__main__':
    unittest.main()

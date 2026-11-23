"""Assistant d'étalonnage : détection, guidage de couverture, résolution.

Ce fichier porte le contrôle qui rend acceptable la duplication assumée entre
`calib_coverage.py` (bibliothèque standard, dans `server.py`) et
`camera_utils/ColorAndDepthFusion/calibration.py` (numpy + cv2, hors ligne) :
les deux sont exécutées sur LES DIX PAIRES VERSIONNÉES et doivent tomber sur les
mêmes nombres et les mêmes slugs. Sans lui, la duplication serait un pari.

Les dix paires sont aussi la vérité terrain de tout le reste : si
`findChessboardCorners` cessait de les trouver, rien de l'assistant ne serait
démontrable sans matériel.
"""
import asyncio
import io
import math
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2

import numpy as np

from calib import calib_coverage
from calib import calib_detect
from links import calib_link
from calib import calib_replay
from calib import calib_solver
from calib import fusion_calibration

SAMPLE_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          "camera_utils", "ColorAndDepthFusion")
sys.path.insert(0, SAMPLE_DIR)
import calibration as cal          # noqa: E402  (après l'ajout au sys.path)

ROWS, COLS = 8, 5
PAIR_COUNT = 10


def fixture_gray(kind, index):
    path = os.path.join(SAMPLE_DIR, "%s_%d.png" % (kind, index))
    image = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise AssertionError("Fixture illisible : " + path)
    return image


def detect_all(kind):
    """Coins des dix fixtures d'un type, en tableaux (40, 2)."""
    out = []
    for index in range(PAIR_COUNT):
        found, corners = calib_detect.detect(fixture_gray(kind, index), ROWS, COLS)
        if not found:
            raise AssertionError("Mire introuvable dans %s_%d.png" % (kind, index))
        out.append(corners)
    return out


class DetectionTests(unittest.TestCase):
    """La vérité terrain : les vingt images versionnées restent détectables."""

    def test_every_fixture_yields_a_full_board(self):
        for kind in ("color", "blaze"):
            for index in range(PAIR_COUNT):
                found, corners = calib_detect.detect(fixture_gray(kind, index),
                                                     ROWS, COLS)
                with self.subTest(kind=kind, index=index):
                    self.assertTrue(found)
                    self.assertEqual(corners.shape, (ROWS * COLS, 2))

    def test_detection_fails_cleanly_on_a_blank_frame(self):
        import numpy as np
        found, corners = calib_detect.detect(np.zeros((480, 640), np.uint8),
                                             ROWS, COLS)
        self.assertFalse(found)
        self.assertIsNone(corners)

    def test_subpix_refines_the_same_corners(self):
        """`cornerSubPix` doit AFFINER, pas re-choisir.

        La borne n'est pas « moins d'un pixel » — sur `color_0.png` le plus
        grand ajustement vaut 1,46 px, ce qui est normal pour une fenêtre de
        recherche de 7 px de demi-côté. Ce qu'il faut vérifier est qu'aucun coin
        n'a glissé jusqu'à son VOISIN, d'où une borne exprimée en fraction du
        pas du damier, qui se dimensionne toute seule avec l'image.
        """
        gray = fixture_gray("color", 0)
        _ok, raw = calib_detect.detect(gray, ROWS, COLS, subpix=False)
        _ok, fine = calib_detect.detect(gray, ROWS, COLS, subpix=True)
        spacing = min(math.hypot(*(raw[i + 1] - raw[i]))
                      for j in range(COLS) for i in range(j * ROWS, (j + 1) * ROWS - 1))
        moved = calib_detect.drift_px(raw, fine)
        self.assertGreater(moved, 0.0)          # sinon cornerSubPix ne sert à rien
        self.assertLess(moved, spacing / 2.0)


class DriftTests(unittest.TestCase):
    """La quasi-simultanéité de CALIBRATION.md §6.2."""

    def setUp(self):
        self.corners = detect_all("color")[0]

    def test_repeated_frame_has_zero_drift(self):
        self.assertEqual(calib_detect.drift_px(self.corners, self.corners), 0.0)

    def test_one_pixel_translation_exceeds_the_threshold(self):
        moved = self.corners + 1.0
        self.assertAlmostEqual(calib_detect.drift_px(self.corners, moved),
                               math.sqrt(2.0), places=4)
        self.assertGreater(calib_detect.drift_px(self.corners, moved), 0.3)

    def test_subpixel_wobble_stays_under_the_threshold(self):
        moved = self.corners.copy()
        moved[0, 0] += 0.2
        self.assertLess(calib_detect.drift_px(self.corners, moved), 0.3)

    def test_mismatched_shapes_reject_rather_than_accept(self):
        """Un appelant qui compare des détections de tailles différentes a un
        bug ; le seuil doit alors REFUSER la pose, jamais la laisser passer."""
        self.assertEqual(calib_detect.drift_px(self.corners, self.corners[:10]),
                         float("inf"))

    def test_mean_of_three_sits_between_them(self):
        a = self.corners
        b = self.corners + 0.2
        c = self.corners - 0.1
        mean = calib_detect.mean_corners([a, b, c])
        self.assertLess(calib_detect.drift_px(mean, a + 0.1 / 3.0), 1e-4)


class PreviewTests(unittest.TestCase):
    def test_preview_is_downscaled_and_reports_its_scale(self):
        gray = fixture_gray("color", 0)                      # 1280 x 1024
        blob, scale = calib_detect.encode_preview(gray)
        self.assertAlmostEqual(scale, calib_detect.PREVIEW_MAX_WIDTH / 1280.0)
        decoded = cv2.imdecode(
            __import__("numpy").frombuffer(blob, dtype="uint8"),
            cv2.IMREAD_GRAYSCALE)
        self.assertEqual(decoded.shape[1], calib_detect.PREVIEW_MAX_WIDTH)

    def test_preview_is_far_smaller_than_the_full_frame_png(self):
        """Le chiffre qui motive le JPEG réduit plutôt que le PNG plein cadre
        de ~500 ko évoqué au §6 de CALIBRATION.md."""
        gray = fixture_gray("color", 0)
        blob, _scale = calib_detect.encode_preview(gray)
        self.assertLess(len(blob), 120_000)

    def test_small_frame_is_not_upscaled(self):
        blob, scale = calib_detect.encode_preview(fixture_gray("blaze", 0))
        self.assertEqual(scale, 1.0)
        self.assertTrue(blob)


class CoverageTwinTests(unittest.TestCase):
    """`calib_coverage` (stdlib) doit dire EXACTEMENT ce que dit `calibration`
    (numpy) — c'est ce qui rend la duplication tenable."""

    @classmethod
    def setUpClass(cls):
        cls.session = cal.Calibration(SAMPLE_DIR)
        cls.color = detect_all("color")
        cls.width, cls.height = 1280, 1024

    def both(self, poses, cx=None, cy=None):
        import numpy as np
        px = self.width / 2.0 if cx is None else cx
        py = self.height / 2.0 if cy is None else cy
        matrix = np.array([[1.0, 0.0, px], [0.0, 1.0, py], [0.0, 0.0, 1.0]],
                          np.float64)
        reference = self.session.coverage([p.reshape(-1, 1, 2) for p in poses],
                                          matrix, (self.width, self.height))
        twin = calib_coverage.coverage(poses, self.width, self.height,
                                       ROWS, COLS, cx=px, cy=py)
        return reference, twin

    def test_agree_on_the_ten_reference_pairs(self):
        reference, twin = self.both(self.color)
        self.assertEqual(twin["cells"], reference["cells"])
        self.assertEqual(twin["cells_visited"], reference["cells_visited"])
        self.assertEqual(twin["tilt_poses"], reference["tilt_poses"])
        self.assertEqual(twin["edge_cells"], cal.edge_cells_visited(reference))
        for key in ("radial_pct", "area_span"):
            self.assertAlmostEqual(twin[key], reference[key], places=4, msg=key)
        for got, want in zip(twin["bbox"], reference["bbox"]):
            self.assertAlmostEqual(got, want, places=3)
        for got, want in zip(twin["tilt_ratios"], reference["tilt_ratios"]):
            self.assertAlmostEqual(got, want, places=6)

    def test_agree_on_the_resolved_principal_point(self):
        """Le point principal résolu de l'artefact livré, et non le centre :
        c'est lui qui donne les 55,9 % cités dans CALIBRATION.md."""
        reference, twin = self.both(self.color, cx=680.945, cy=490.614)
        self.assertAlmostEqual(twin["radial_pct"], reference["radial_pct"], places=4)
        self.assertAlmostEqual(twin["radial_pct"], 55.9, places=0)

    def test_agree_on_synthetic_poses_crossing_each_threshold(self):
        import numpy as np

        def board(cx, cy, half, tilt=1.0):
            pts = []
            for j in range(COLS):
                v = j / (COLS - 1.0)
                span = 2.0 * half * (1.0 - (1.0 - 1.0 / tilt) * v)
                for i in range(ROWS):
                    u = i / (ROWS - 1.0)
                    pts.append([cx + (u - 0.5) * span, cy + (v - 0.5) * 2.0 * half])
            return np.array(pts, np.float32)

        cases = {
            "tout au centre": [board(640, 512, 60)] * 8,
            "étalé, incliné": [board(x, y, 120 if i == 0 else 50,
                                     tilt=1.4 if i in (2, 5) else 1.0)
                               for i, (x, y) in enumerate(
                                   [(150, 150), (640, 150), (1100, 150),
                                    (150, 512), (640, 512), (1100, 512),
                                    (150, 880), (1100, 880)])],
            "une seule pose": [board(300, 300, 80, tilt=1.3)],
        }
        for name, poses in cases.items():
            with self.subTest(case=name):
                reference, twin = self.both(poses)
                self.assertEqual(twin["cells"], reference["cells"])
                self.assertEqual(twin["tilt_poses"], reference["tilt_poses"])
                self.assertAlmostEqual(twin["area_span"], reference["area_span"],
                                       places=4)
                self.assertAlmostEqual(twin["radial_pct"], reference["radial_pct"],
                                       places=4)
                self.assertEqual(
                    calib_coverage.verdict(twin, len(poses)),
                    [slug for slug, _text in
                     cal.coverage_verdict(reference, len(poses))])

    def test_verdict_slugs_match_on_the_sample(self):
        reference, twin = self.both(self.color)
        self.assertEqual(
            calib_coverage.verdict(twin, PAIR_COUNT),
            [slug for slug, _text in cal.coverage_verdict(reference, PAIR_COUNT)])

    def test_thresholds_are_identical_in_both_modules(self):
        """Le vrai risque de la duplication n'est pas l'arithmétique, c'est
        qu'un seuil bouge d'un seul côté."""
        for name in ("MIN_PAIRS", "RECOMMENDED_PAIRS", "MIN_COVERAGE_RADIAL_PCT",
                     "MIN_CELLS_VISITED", "MIN_EDGE_CELLS", "MIN_AREA_SPAN",
                     "MIN_TILT_POSES", "MIN_TILT_RATIO", "MAX_RMS_STEREO_PX"):
            with self.subTest(threshold=name):
                self.assertEqual(getattr(calib_coverage, name),
                                 getattr(cal, name))
        self.assertEqual(calib_coverage.EDGE_CELLS, cal.EDGE_CELLS)


class CoverageGuidanceTests(unittest.TestCase):
    """Ce que le jumeau ajoute pour l'interface, et que l'hors-ligne n'a pas."""

    def test_no_pose_is_not_the_same_as_everything_at_zero(self):
        self.assertIsNone(calib_coverage.coverage([], 1280, 1024, ROWS, COLS))
        self.assertIn("no_pairs", calib_coverage.verdict(None, 0))

    def test_hint_points_at_an_edge_cell_before_the_centre(self):
        cov = {"cells": [False] * 9}
        self.assertIn(calib_coverage.next_cell_hint(cov), calib_coverage.EDGE_CELLS)
        cov = {"cells": [True] * 9}
        self.assertIsNone(calib_coverage.next_cell_hint(cov))
        cov = {"cells": [True] * 4 + [False] + [True] * 4}   # seul le centre manque
        self.assertEqual(calib_coverage.next_cell_hint(cov), 4)

    def test_targets_expose_every_threshold_the_ui_displays(self):
        targets = calib_coverage.targets()
        self.assertEqual(targets["min_cells"], calib_coverage.MIN_CELLS_VISITED)
        self.assertEqual(targets["min_tilt_ratio"], calib_coverage.MIN_TILT_RATIO)

    def test_rms_only_judged_once_known(self):
        cov = calib_coverage.coverage(
            [[(x, y) for x, y in zip(range(40), range(40))]],
            1280, 1024, ROWS, COLS)
        self.assertNotIn("high_rms", calib_coverage.verdict(cov, 10))
        self.assertIn("high_rms", calib_coverage.verdict(cov, 10, rms_stereo=1.6))
        self.assertNotIn("high_rms", calib_coverage.verdict(cov, 10, rms_stereo=1.5))


class SolverSubprocessTests(unittest.IsolatedAsyncioTestCase):
    """Le contrat du sous-process, exercé pour de vrai — pas simulé.

    Ce qui est vérifié ici n'est pas l'arithmétique de l'étalonnage (elle l'est
    ailleurs) mais la FRONTIÈRE : un exécutable séparé, du JSON sur stdout, un
    journal sur stderr, et aucune manière de faire tomber l'appelant.
    """

    async def test_check_on_the_sample_returns_the_documented_refusal(self):
        result = await calib_solver.solve(SAMPLE_DIR, check_only=True)
        self.assertFalse(result["ok"])
        self.assertFalse(result["solved"])
        self.assertIsNone(result["xml"])
        self.assertEqual(result["pair_count"], PAIR_COUNT)
        self.assertEqual([f["slug"] for f in result["failures"]],
                         ["low_coverage", "few_cells", "few_edge_cells",
                          "low_area_span"])
        # Le journal humain a bien traversé, sur stderr et pas sur stdout.
        self.assertIn("Coverage pre-flight", result["log"])

    async def test_missing_metadata_becomes_an_error_not_a_crash(self):
        with tempfile.TemporaryDirectory() as tmp:
            result = await calib_solver.solve(tmp)
            self.assertFalse(result["ok"])
            self.assertIsNotNone(result["error"])
            self.assertEqual(result["failures"], [])

    async def _with_stub(self, body, **kwargs):
        """Remplace calibration.py par un script jetable, pour exercer les
        chemins que le vrai solveur ne produit pas à la demande."""
        with tempfile.TemporaryDirectory() as tmp:
            stub = os.path.join(tmp, "stub.py")
            with io.open(stub, "w", encoding="utf-8") as fh:
                fh.write(body)
            with patch.object(calib_solver, "CALIBRATION_PY", stub):
                return await calib_solver.solve(tmp, **kwargs)

    async def test_a_hung_solver_is_killed_and_reported(self):
        result = await self._with_stub("import time\ntime.sleep(30)\n", timeout=1.0)
        self.assertEqual(result["error"], "solve_timeout")
        self.assertFalse(result["ok"])

    async def test_garbage_on_stdout_is_reported_with_the_log_tail(self):
        with self.assertLogs("calib_solver", level="ERROR"):
            result = await self._with_stub(
                "import sys\n"
                "print('pas du json')\n"
                "sys.stderr.write('la cause reelle\\n')\n")
        self.assertTrue(result["error"].startswith("solve_failed"))
        self.assertIn("la cause reelle", result["log"])

    async def test_valid_json_that_is_not_a_result_is_refused(self):
        """Un JSON bien formé mais du mauvais type ne doit pas être pris pour un
        résultat : l'assistant lirait alors des clés absentes."""
        result = await self._with_stub("print('[1, 2, 3]')\n")
        self.assertTrue(result["error"].startswith("solve_failed"))

    async def test_a_missing_interpreter_does_not_raise(self):
        # La trace journalisée ici est voulue ; on la capture pour ne pas faire
        # passer un test qui réussit pour un test qui casse.
        with self.assertLogs("calib_solver", level="ERROR"):
            result = await calib_solver.solve(
                SAMPLE_DIR, check_only=True,
                python=os.path.join(SAMPLE_DIR, "pas_un_exe"))
        self.assertTrue(result["error"].startswith("solve_spawn_failed"))


class DeployTests(unittest.TestCase):
    """Mettre en service sans jamais perdre l'étalonnage qui marchait."""

    def setUp(self):
        # `ignore_cleanup_errors` : la course de suppression Windows décrite
        # dans EndToEndFixtureSessionTests. `deploy` enchaîne fsync + replace
        # sur plusieurs fichiers, ce qui est précisément ce qui réveille
        # l'antivirus ; environ un lancement sur douze échouait AU MÉNAGE,
        # assertions déjà passées.
        self.tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(self.tmp.cleanup)
        self.session = os.path.join(self.tmp.name, "session")
        self.runtime = os.path.join(self.tmp.name, "calibration")
        os.makedirs(self.session)
        self.xml = os.path.join(self.session, "calibration_25579706_22474043.xml")
        self._write(self.xml, "<opencv_storage>neuf</opencv_storage>")
        self._write(os.path.join(self.session, "capture_metadata.json"), '{"n": 1}')

    @staticmethod
    def _write(path, text):
        with io.open(path, "w", encoding="utf-8") as fh:
            fh.write(text)

    @staticmethod
    def _read(path):
        with io.open(path, encoding="utf-8") as fh:
            return fh.read()

    def test_deploys_xml_and_metadata_together(self):
        out = calib_solver.deploy(self.xml, self.runtime)
        self.assertEqual(self._read(out["xml"]), "<opencv_storage>neuf</opencv_storage>")
        self.assertEqual(self._read(out["metadata"]), '{"n": 1}')
        self.assertEqual(out["backups"], [])
        self.assertEqual(os.path.dirname(out["xml"]), os.path.abspath(self.runtime))

    def test_previous_artifact_is_kept_under_a_timestamped_name(self):
        os.makedirs(self.runtime)
        live = os.path.join(self.runtime, os.path.basename(self.xml))
        self._write(live, "ancien")
        out = calib_solver.deploy(self.xml, self.runtime)
        # Une seule sauvegarde : seul l'XML existait déjà à destination. Les
        # métadonnées, absentes là-bas, sont simplement déposées.
        self.assertEqual(len(out["backups"]), 1)
        self.assertEqual(self._read(out["xml"]), "<opencv_storage>neuf</opencv_storage>")
        self.assertEqual(self._read(out["backups"][0]), "ancien")
        self.assertRegex(out["backups"][0], r"\.bak\.\d{8}_\d{6}$")

    def test_two_deployments_do_not_destroy_the_first_backup(self):
        """Le `.bak` unique serait écrasé par le deuxième ré-étalonnage de la
        journée, c'est-à-dire le jour où l'on en a besoin."""
        os.makedirs(self.runtime)
        self._write(os.path.join(self.runtime, os.path.basename(self.xml)), "v1")
        first = calib_solver.deploy(self.xml, self.runtime, now=1_700_000_000)
        self._write(self.xml, "v3")
        second = calib_solver.deploy(self.xml, self.runtime, now=1_700_003_600)
        names = {os.path.basename(b) for b in first["backups"] + second["backups"]}
        self.assertEqual(len(names), len(first["backups"]) + len(second["backups"]))
        self.assertTrue(any(self._read(b) == "v1" for b in first["backups"]))

    def test_backups_are_not_mistaken_for_artifacts_by_the_loader(self):
        """Le chargeur cherche `calibration_<serie>_*.xml` ; un `.bak.<date>`
        ne doit pas revenir dans ses candidats."""
        os.makedirs(self.runtime)
        self._write(os.path.join(self.runtime, os.path.basename(self.xml)), "ancien")
        calib_solver.deploy(self.xml, self.runtime)
        found = fusion_calibration.discover_path(
            env_file=None, env_dir=self.runtime, blaze_serial="25579706")
        self.assertEqual(os.path.basename(found[0]), os.path.basename(self.xml))

    def test_deploying_in_place_is_a_no_op_rather_than_self_destruction(self):
        out = calib_solver.deploy(self.xml, self.session)
        self.assertEqual(out["backups"], [])
        self.assertEqual(self._read(self.xml), "<opencv_storage>neuf</opencv_storage>")

    def test_missing_metadata_still_deploys_the_xml(self):
        os.remove(os.path.join(self.session, "capture_metadata.json"))
        out = calib_solver.deploy(self.xml, self.runtime)
        self.assertIsNotNone(out["xml"])
        self.assertIsNone(out["metadata"])

    def test_no_temporary_file_is_left_behind(self):
        calib_solver.deploy(self.xml, self.runtime)
        self.assertEqual([n for n in os.listdir(self.runtime) if n.endswith(".tmp")], [])


class CaptureTests(unittest.TestCase):
    """La capture d'une pose : les trois frames de §6.2, la moyenne, le PNG."""

    def link(self, role):
        """Un `CalibLink` sans réseau — on exerce sa capture, pas son socket."""
        link = calib_link.CalibLink.__new__(calib_link.CalibLink)
        link._role = role
        link._source = calib_replay.FixtureCalibSource(role)
        link._session_id = "test"
        return link

    def test_capture_writes_the_png_the_solver_expects(self):
        with tempfile.TemporaryDirectory() as tmp:
            pose = self.link("calib_depth")._capture_pose(3, tmp)
            self.assertTrue(pose["ok"])
            self.assertEqual(len(pose["corners"]), ROWS * COLS)
            self.assertEqual(pose["drift_px"], 0.0)
            # Le NOM est un contrat : `calibration.find_image_pairs` cherche
            # exactement `blaze_N.png` / `color_N.png`.
            self.assertEqual(os.path.basename(pose["path"]), "blaze_3.png")
            self.assertIsNotNone(cv2.imread(pose["path"], cv2.IMREAD_GRAYSCALE))

    def test_pose_id_selects_the_pair_rather_than_an_internal_counter(self):
        """Deux compteurs indépendants se désynchroniseraient au premier rejet,
        et le solveur apparierait alors `color_N` à `blaze_N±1` — une
        extrinsèque plausible et fausse."""
        with tempfile.TemporaryDirectory() as tmp:
            link = self.link("calib_color")
            for pose_id in (7, 2, 7):
                pose = link._capture_pose(pose_id, tmp)
                self.assertTrue(pose["ok"])
                self.assertEqual(os.path.basename(pose["path"]),
                                 "color_%d.png" % pose_id)
            # Rejouer la même pose doit redonner les mêmes coins, au pixel près.
            again = link._capture_pose(2, tmp)
            first = self.link("calib_color")._capture_pose(2, tmp)
            self.assertLess(calib_detect.drift_px(again["corners"],
                                                  first["corners"]), 1e-6)

    def test_exhausted_fixtures_refuse_rather_than_loop(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(
                self.link("calib_color")._capture_pose(calib_replay.FIXTURE_PAIRS,
                                                       tmp)["reject"],
                "exhausted")

    def test_capture_without_a_directory_detects_but_writes_nothing(self):
        """Le chemin d'écriture est facultatif : le serveur peut demander une
        détection d'essai sans encore avoir de répertoire de session."""
        pose = self.link("calib_color")._capture_pose(0, "")
        self.assertTrue(pose["ok"])
        self.assertIsNone(pose["path"])
        self.assertEqual(len(pose["corners"]), ROWS * COLS)

    def test_a_moving_board_is_rejected_on_drift(self):
        """La source bouge d'un pixel entre les frames : au-delà de 0,3 px, la
        pose part au rejet plutôt que dans le solveur."""
        class Wobbling:
            def __init__(self):
                self.inner = calib_replay.FixtureCalibSource("calib_color")
                self.n = 0

            def select_pose(self, pose_id):
                return self.inner.select_pose(pose_id)

            def read_gray_stamped(self):
                seq, gray, ts = self.inner.read_gray_stamped()
                self.n += 1
                # Translation d'un pixel : bien au-delà du seuil de 0,3 px.
                return seq, np.roll(gray, self.n % 2, axis=1), ts

        link = self.link("calib_color")
        link._source = Wobbling()
        with tempfile.TemporaryDirectory() as tmp:
            pose = link._capture_pose(0, tmp)
        self.assertFalse(pose["ok"])
        self.assertEqual(pose["reject"], "drift")
        self.assertGreater(pose["drift_px"], calib_link.MAX_DRIFT_PX)

    def test_three_frames_are_grabbed_before_any_detection(self):
        """Détecter ENTRE les saisies étirerait la fenêtre de capture de trois
        périodes de trame à trois fois « période + détection », et de façon
        asymétrique entre les deux rôles — mesuré à ~90 ms d'écart, au-delà du
        seuil de 60 ms, pour une raison entièrement fabriquée par le code."""
        events = []

        class Traced:
            def __init__(self):
                self.inner = calib_replay.FixtureCalibSource("calib_color")

            def select_pose(self, pose_id):
                return self.inner.select_pose(pose_id)

            def read_gray_stamped(self):
                events.append("read")
                return self.inner.read_gray_stamped()

        link = self.link("calib_color")
        link._source = Traced()
        real_detect = calib_detect.detect

        def traced_detect(*args, **kwargs):
            events.append("detect")
            return real_detect(*args, **kwargs)

        with patch.object(calib_link.calib_detect, "detect", traced_detect), \
                tempfile.TemporaryDirectory() as tmp:
            self.assertTrue(link._capture_pose(0, tmp)["ok"])
        self.assertEqual(events[:calib_link.CAPTURE_FRAMES],
                         ["read"] * calib_link.CAPTURE_FRAMES)


class PreviewProtocolTests(unittest.TestCase):
    def test_header_round_trips(self):
        blob = calib_link.pack_preview("calib_depth", 7, 0.5, True, b"jpegjpeg")
        got = calib_link.unpack_preview(blob)
        self.assertEqual(got["role"], "calib_depth")
        self.assertEqual(got["seq"], 7)
        self.assertTrue(got["found"])
        self.assertAlmostEqual(got["scale"], 0.5, places=6)
        self.assertEqual(got["jpeg"], b"jpegjpeg")

    def test_foreign_or_truncated_payloads_are_refused(self):
        self.assertIsNone(calib_link.unpack_preview(b"RDP1" + b"\0" * 52))
        self.assertIsNone(calib_link.unpack_preview(b"CAL"))

    def test_scale_travels_in_the_header(self):
        """Sans lui, un frontend supposant l'échelle 1 dessinerait les coins
        hors de l'image, sans qu'aucune erreur ne le signale."""
        self.assertIn("scale", calib_link.unpack_preview(
            calib_link.pack_preview("calib_color", 1, 0.5, False, b"")))


class EndToEndFixtureSessionTests(unittest.TestCase):
    """La démonstration sans matériel, en entier.

    Dix poses capturées par le code qui tournera sur la Jetson, le refus de
    couverture documenté, puis un VRAI XML résolu par `cv2.stereoCalibrate`,
    déployé et relu par le chargeur de production.

    Les chiffres attendus sont ceux du tableau de CALIBRATION.md §2. Qu'ils
    retombent exactement dessus est la preuve que ce chemin de capture
    reproduit l'artefact livré, et non une approximation qui lui ressemble.
    """

    def test_ten_fixture_poses_produce_the_documented_artifact(self):
        import asyncio
        from concurrent.futures import ThreadPoolExecutor

        # `ignore_cleanup_errors` : sous Windows, la suppression d'un fichier
        # est asynchrone quand un autre processus le tient encore ouvert avec
        # FILE_SHARE_DELETE (antivirus, indexeur). `rmtree` délie alors les
        # fichiers puis échoue sur `rmdir` avec « le répertoire n'est pas
        # vide ». Ça n'arrive que quand la suite complète tourne, ça ne
        # concerne que le ménage — toutes les assertions sont déjà passées — et
        # ce test écrit ~25 fichiers via un sous-process, ce qui en fait le
        # candidat naturel. Masquer un vrai verrou du code testé serait un
        # problème ; ici il n'y en a aucun, `deploy` ferme tout ce qu'il ouvre.
        with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as tmp:
            session = os.path.join(tmp, "session")
            os.makedirs(session)
            links = {}
            for role in ("calib_color", "calib_depth"):
                link = calib_link.CalibLink.__new__(calib_link.CalibLink)
                link._role = role
                link._source = calib_replay.FixtureCalibSource(role)
                link._session_id = "e2e"
                links[role] = link

            # Les deux rôles capturent EN PARALLÈLE sur la même diffusion,
            # comme les deux publishers le feront.
            pool = ThreadPoolExecutor(2)
            poses = []
            for pose_id in range(PAIR_COUNT):
                out = {role: f.result() for role, f in
                       {r: pool.submit(l._capture_pose, pose_id, session)
                        for r, l in links.items()}.items()}
                for role, pose in out.items():
                    self.assertTrue(pose["ok"], (role, pose))
                skew = abs(out["calib_color"]["ts_ms"] - out["calib_depth"]["ts_ms"])
                self.assertLess(skew, 60.0, "écart %.1f ms" % skew)
                poses.append(out["calib_color"]["corners"])

            # Le guidage EN DIRECT converge sur les chiffres du document.
            cov = calib_coverage.coverage(poses, 1280, 1024, ROWS, COLS)
            self.assertEqual(cov["cells_visited"], 1)
            self.assertAlmostEqual(cov["radial_pct"], 54.2, places=1)
            self.assertAlmostEqual(cov["area_span"], 1.97, places=2)
            self.assertEqual(calib_coverage.verdict(cov, PAIR_COUNT),
                             ["low_coverage", "few_cells", "few_edge_cells",
                              "low_area_span"])

            import shutil
            shutil.copy(os.path.join(SAMPLE_DIR, "capture_metadata.json"), session)

            refused = asyncio.run(calib_solver.solve(session))
            self.assertFalse(refused["solved"])
            self.assertIsNone(refused["xml"])

            forced = asyncio.run(calib_solver.solve(session, force=True))
            self.assertTrue(forced["solved"])
            self.assertFalse(forced["ok"])          # écrit, mais toujours défectueux
            self.assertAlmostEqual(forced["rms_color"], 1.168, places=2)
            self.assertAlmostEqual(forced["rms_stereo"], 2.585, places=2)

            runtime = os.path.join(tmp, "calibration")
            calib_solver.deploy(forced["xml"], runtime)
            block = fusion_calibration.load(
                env_file=None, env_dir=runtime, blaze_serial="25579706",
                enabled=True, rev=2).to_json(None, None)
            self.assertEqual(block["status"], "ok")
            self.assertEqual(block["source"], "runtime")
            self.assertEqual((block["color"]["width"], block["color"]["height"]),
                             (1280, 1024))
            self.assertAlmostEqual(block["color"]["fx"], 830.619, places=2)
            self.assertAlmostEqual(block["baseline_mm"], 49.99, places=1)
            self.assertIn("high_rms", block["warnings"])
            # `sample_calibration` doit AVOIR DISPARU : c'est le signe visible,
            # dans le HUD, qu'on ne regarde plus l'échantillon versionné.
            self.assertNotIn("sample_calibration", block["warnings"])


class CalibProtocolTests(unittest.IsolatedAsyncioTestCase):
    """Le protocole `/ws/calib`, contre un vrai serveur aiohttp.

    Ce qui est exercé ici est l'ARBITRAGE, pas l'étalonnage : qui devient
    source, qui reçoit quoi, quel `pose_id` part aux deux rôles, et ce qui
    survit à la perte d'un publisher. La géométrie est vérifiée ailleurs.
    """

    async def asyncSetUp(self):
        from aiohttp import web
        from aiohttp.test_utils import TestClient, TestServer
        import server

        self.server_mod = server
        self._reset()
        app = web.Application()
        app.router.add_get("/ws/calib", server.ws_calib)
        self.client = TestClient(TestServer(app))
        await self.client.start_server()
        self.addAsyncCleanup(self.client.close)

    def _reset(self):
        """Les globales de session sont un état de module ; deux tests qui se
        les partageraient se contamineraient."""
        server = self.server_mod
        server.calib_viewers.clear()
        server.calib_watchers.clear()
        server.calib_sources.clear()
        server.calib_devices.clear()
        server.calib_boards.clear()
        server.calib_status.clear()
        server.calib_session = None
        server.calib_error = None
        server.calib_result = None
        server.calib_solving = False
        server._calib_pending = None
        server.FUSION_CALIB_FILE = None
        self._tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(self._tmp.cleanup)
        server.CALIB_SESSION_DIR = self._tmp.name

    # --- outils ---------------------------------------------------------------

    async def tab(self):
        ws = await self.client.ws_connect("/ws/calib")
        self.addAsyncCleanup(ws.close)
        await ws.receive_json()                  # instantané de connexion
        return ws

    async def publisher(self, role, board=None, serial=None, size=(1280, 1024)):
        ws = await self.client.ws_connect("/ws/calib")
        self.addAsyncCleanup(ws.close)
        await ws.receive_json()
        await ws.send_json({
            "cmd": "hello", "role": role,
            "device": {"role": role, "source": "fixture",
                       "serial": serial or ("22474043" if role == "calib_color"
                                            else "25579706"),
                       "width": size[0], "height": size[1]},
            "board": board or {"rows": ROWS, "cols": COLS, "field_size_mm": 40.0},
        })
        return ws

    @staticmethod
    async def next_cmd(ws, cmd, predicate=None, limit=12):
        """Le prochain message portant `cmd`.

        Les publishers reçoivent `calib_mode`, `calib_preview_subscribers` et
        `calib_capture` dans un ordre qui dépend de ce que fait l'opérateur ;
        un test qui lirait « le prochain message » verrouillerait cet ordre,
        c'est-à-dire un détail d'implémentation plutôt que le protocole.
        """
        for _ in range(limit):
            msg = await asyncio.wait_for(ws.receive_json(), 5.0)
            if msg.get("cmd") != cmd:
                continue
            if predicate is None or predicate(msg):
                return msg
        raise AssertionError("Aucun %s attendu n'est arrivé" % cmd)

    @staticmethod
    async def next_state(ws, predicate=None, limit=12):
        """Le prochain `calib_state` satisfaisant `predicate`.

        Les états sont rediffusés à chaque changement ; attendre le PREMIER
        rendrait les tests dépendants du nombre exact de rediffusions, ce qui
        est un détail d'implémentation.
        """
        for _ in range(limit):
            msg = await asyncio.wait_for(ws.receive_json(), 5.0)
            if msg.get("cmd") != "calib_state":
                continue
            if predicate is None or predicate(msg):
                return msg
        raise AssertionError("Aucun calib_state attendu n'est arrivé")

    async def open_session(self):
        color = await self.publisher("calib_color")
        depth = await self.publisher("calib_depth", size=(640, 480))
        tab = await self.tab()
        await tab.send_json({"cmd": "calib_start"})
        state = await self.next_state(tab, lambda m: m["session"] is not None)
        return color, depth, tab, state

    async def answer_capture(self, ws, role, pose_id, ok=True, ts_ms=None,
                             reject=None):
        corners = [[float(i), float(i)] for i in range(ROWS * COLS)]
        await ws.send_json({"cmd": "calib_pose", "role": role, "pose_id": pose_id,
                            "ok": ok, "reject": reject, "drift_px": 0.0,
                            "ts_ms": 1000.0 if ts_ms is None else ts_ms,
                            "corners": corners if ok else None})

    # --- arbitrage ------------------------------------------------------------

    async def test_snapshot_on_connect_reports_both_publishers_missing(self):
        state = await (await self.client.ws_connect("/ws/calib")).receive_json()
        self.assertEqual(state["cmd"], "calib_state")
        self.assertFalse(state["publishers"]["calib_color"]["connected"])
        self.assertFalse(state["publishers"]["calib_depth"]["connected"])
        self.assertIsNone(state["session"])

    async def test_a_session_needs_both_publishers(self):
        await self.publisher("calib_color")
        tab = await self.tab()
        await tab.send_json({"cmd": "calib_start"})
        state = await self.next_state(tab, lambda m: m["error"] is not None)
        self.assertEqual(state["error"]["code"], "no_publisher")
        self.assertIn("calib_depth", state["error"]["detail"])
        self.assertIsNone(state["session"])

    async def test_pinned_calibration_file_refuses_the_session(self):
        """Sans ce refus, l'adoption serait un no-op silencieux : un opérateur
        convaincu d'avoir ré-étalonné, et rien qui ait changé."""
        self.server_mod.FUSION_CALIB_FILE = "/un/chemin/impose.xml"
        await self.publisher("calib_color")
        await self.publisher("calib_depth", size=(640, 480))
        tab = await self.tab()
        await tab.send_json({"cmd": "calib_start"})
        state = await self.next_state(tab, lambda m: m["error"] is not None)
        self.assertEqual(state["error"]["code"], "calib_file_pinned")

    async def test_two_publishers_describing_different_boards_are_refused(self):
        await self.publisher("calib_color")
        await self.publisher("calib_depth", size=(640, 480),
                             board={"rows": 9, "cols": 6, "field_size_mm": 30.0})
        tab = await self.tab()
        await tab.send_json({"cmd": "calib_start"})
        state = await self.next_state(tab, lambda m: m["error"] is not None)
        self.assertEqual(state["error"]["code"], "board_mismatch")

    # --- capture --------------------------------------------------------------

    async def test_capture_reaches_both_roles_with_the_same_pose_id(self):
        color, depth, tab, _state = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        got = [await self.next_cmd(ws, "calib_capture") for ws in (color, depth)]
        self.assertEqual({m["pose_id"] for m in got}, {0})
        self.assertEqual(len({m["dir"] for m in got}), 1)

    async def test_a_pair_agreeing_within_the_skew_budget_is_accepted(self):
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        await self.next_cmd(color, "calib_capture")
        await self.next_cmd(depth, "calib_capture")
        await self.answer_capture(color, "calib_color", 0, ts_ms=1000.0)
        await self.answer_capture(depth, "calib_depth", 0, ts_ms=1030.0)
        state = await self.next_state(tab, lambda m: m["poses"])
        self.assertTrue(state["poses"][0]["ok"])
        self.assertAlmostEqual(state["poses"][0]["skew_ms"], 30.0, places=3)
        self.assertIsNotNone(state["coverage"])

    async def test_a_pair_beyond_the_skew_budget_is_rejected(self):
        """70 ms : au-delà du budget de 60 ms de §6.2."""
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        await self.next_cmd(color, "calib_capture")
        await self.next_cmd(depth, "calib_capture")
        await self.answer_capture(color, "calib_color", 0, ts_ms=1000.0)
        await self.answer_capture(depth, "calib_depth", 0, ts_ms=1070.0)
        state = await self.next_state(tab, lambda m: m["poses"])
        self.assertFalse(state["poses"][0]["ok"])
        self.assertEqual(state["poses"][0]["reject"], "skew")
        # Rejetée pour l'opérateur, mais ABSENTE de la couverture.
        self.assertIsNone(state["coverage"])

    async def test_one_role_failing_rejects_the_whole_pair(self):
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        await self.next_cmd(color, "calib_capture")
        await self.next_cmd(depth, "calib_capture")
        await self.answer_capture(color, "calib_color", 0)
        await self.answer_capture(depth, "calib_depth", 0, ok=False,
                                  reject="not_found")
        state = await self.next_state(tab, lambda m: m["poses"])
        self.assertEqual(state["poses"][0]["reject"], "not_found")

    async def test_pose_ids_keep_advancing_after_a_rejection(self):
        """Le `pose_id` ne se réutilise pas : réutiliser celui d'une pose
        rejetée écraserait ses PNG pendant que le solveur pourrait les lire."""
        color, depth, tab, _ = await self.open_session()
        for expected in (0, 1):
            await tab.send_json({"cmd": "calib_capture"})
            got = [await self.next_cmd(ws, "calib_capture") for ws in (color, depth)]
            self.assertEqual({m["pose_id"] for m in got}, {expected})
            await self.answer_capture(color, "calib_color", expected, ok=False,
                                      reject="not_found")
            await self.answer_capture(depth, "calib_depth", expected, ok=False,
                                      reject="not_found")
            await self.next_state(tab, lambda m: len(m["poses"]) == expected + 1)

    async def test_dropping_a_pose_removes_it_from_the_coverage(self):
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        await self.next_cmd(color, "calib_capture")
        await self.next_cmd(depth, "calib_capture")
        await self.answer_capture(color, "calib_color", 0)
        await self.answer_capture(depth, "calib_depth", 0)
        await self.next_state(tab, lambda m: m["poses"])
        await tab.send_json({"cmd": "calib_drop", "pose_id": 0})
        state = await self.next_state(tab, lambda m: not m["poses"])
        self.assertIsNone(state["coverage"])

    # --- aperçus --------------------------------------------------------------

    async def test_previews_reach_subscribed_tabs_and_not_the_publishers(self):
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_preview", "on": True})
        # Le publisher est prévenu du nombre d'abonnés : à zéro il n'encode rien.
        await self.next_cmd(color, "calib_preview_subscribers",
                            lambda m: m["n"] == 1)

        blob = calib_link.pack_preview("calib_color", 1, 0.5, True, b"vignette")
        await color.send_bytes(blob)
        got = await asyncio.wait_for(tab.receive(), 5.0)
        self.assertEqual(got.data, blob)
        self.assertEqual(calib_link.unpack_preview(got.data)["jpeg"], b"vignette")

    async def test_binary_from_a_tab_is_ignored(self):
        """Sans ce garde, un onglet pourrait injecter de fausses vignettes à
        tous les autres."""
        color, depth, tab, _ = await self.open_session()
        other = await self.tab()
        await other.send_json({"cmd": "calib_preview", "on": True})
        await self.next_cmd(color, "calib_preview_subscribers",
                            lambda m: m["n"] == 1)
        await tab.send_bytes(b"CALP" + b"\0" * 20)
        with self.assertRaises(asyncio.TimeoutError):
            await asyncio.wait_for(other.receive(), 0.5)

    # --- pertes ---------------------------------------------------------------

    async def test_losing_a_publisher_freezes_the_session_and_keeps_the_poses(self):
        """Les poses déjà capturées valent leur pesant de gestes d'opérateur :
        on gèle et on dit ce qui manque, on n'efface pas."""
        color, depth, tab, _ = await self.open_session()
        await tab.send_json({"cmd": "calib_capture"})
        await self.next_cmd(color, "calib_capture")
        await self.next_cmd(depth, "calib_capture")
        await self.answer_capture(color, "calib_color", 0)
        await self.answer_capture(depth, "calib_depth", 0)
        await self.next_state(tab, lambda m: m["poses"])

        await depth.close()
        state = await self.next_state(
            tab, lambda m: not m["publishers"]["calib_depth"]["connected"])
        self.assertEqual(state["error"]["code"], "publisher_lost")
        self.assertIsNotNone(state["session"])
        self.assertEqual(len(state["poses"]), 1)
        self.assertTrue(state["poses"][0]["ok"])

    async def test_a_reconnecting_publisher_is_put_back_into_the_session(self):
        color, depth, tab, state = await self.open_session()
        session_id = state["session"]["id"]
        await depth.close()
        await self.next_state(tab,
                              lambda m: not m["publishers"]["calib_depth"]["connected"])
        again = await self.publisher("calib_depth", size=(640, 480))
        mode = await self.next_cmd(again, "calib_mode")
        self.assertTrue(mode["on"])
        self.assertEqual(mode["session_id"], session_id)

    async def test_stopping_without_keeping_erases_the_session_directory(self):
        color, depth, tab, state = await self.open_session()
        directory = state["session"]["dir"]
        self.assertTrue(os.path.isdir(directory))
        await tab.send_json({"cmd": "calib_stop", "keep": False})
        await self.next_state(tab, lambda m: m["session"] is None)
        self.assertFalse(os.path.isdir(directory))


class FakeNode:
    def __init__(self, value=None, symbolics=()):
        self.value = value
        self.Symbolics = list(symbolics)
        self.writes = []

    def GetValue(self):
        return self.value

    def SetValue(self, value):
        self.writes.append(value)
        self.value = value


class FakeBlaze:
    """Assez de nodemap pour exercer `configure_components`.

    `components` retient l'état final de chaque `ComponentEnable`, et `order`
    la séquence exacte des sélections — c'est elle qui prouve que le sélecteur
    revient sur Range.
    """

    def __init__(self, symbolics=("Range", "Intensity", "Confidence"),
                 pixel_formats=("Mono16", "Coord3D_C16"), fail_on=None):
        self.ComponentSelector = FakeNode("Range", symbolics)
        self.ComponentEnable = FakeNode(False)
        self.PixelFormat = FakeNode("Coord3D_C16", pixel_formats)
        self.components = {}
        self.order = []
        self._fail_on = fail_on
        self._selected = "Range"

        outer = self

        class Selector(FakeNode):
            def SetValue(self, value):
                outer._selected = value
                outer.order.append(value)
                super().SetValue(value)

        class Enable(FakeNode):
            def SetValue(self, value):
                if outer._fail_on == outer._selected:
                    raise RuntimeError("ComponentEnable non inscriptible en vol")
                outer.components[outer._selected] = value
                super().SetValue(value)

        self.ComponentSelector = Selector("Range", symbolics)
        self.ComponentEnable = Enable(False)


class ComponentSwitchTests(unittest.TestCase):
    """Étape H — la seule partie du mode étalonnage testable sans matériel.

    Ce qui ne l'est pas, et qu'aucun test ne doit laisser croire vérifié
    (CALIBRATION.md §1.4) : que `ComponentType_Intensity` existe sur ce
    firmware, que ces nœuds soient inscriptibles pendant l'acquisition, la durée
    réelle de la coupure du flux de profondeur, et la bande passante que
    Mono16 640×480 à 20 Hz ajoute (+98 Mbit/s).
    """

    def blaze_module(self):
        """Importe `blaze_camera` avec un pypylon bouchonné si besoin.

        Le module importe `pypylon` au niveau fichier ; sur un poste de
        développement il est absent, et c'est justement là qu'on veut tester
        cette fonction.

        Le bouchon est PORTÉ, et c'est indispensable : `test_sensor_recording`
        vérifie que le chemin de rejeu n'importe pas pypylon, et sa garde est
        `had_pypylon = "pypylon" in sys.modules`. Un bouchon laissé en place
        ferait passer la machine pour équipée du SDK et désarmerait
        silencieusement ce contrôle — exactement la régression qu'il existe
        pour attraper. Même chose pour `blaze_camera` lui-même, retiré aussi,
        pour que la suite suivante le réimporte pour de vrai si elle le peut.
        """
        import sys
        import types
        if "pypylon" not in sys.modules:
            stub = types.ModuleType("pypylon")
            stub.pylon = types.SimpleNamespace(
                ComponentType_Range=1, ComponentType_Intensity=2,
                GrabStrategy_LatestImageOnly=0, TimeoutHandling_ThrowException=0,
                TlFactory=None, InstantCamera=None)
            sys.modules["pypylon"] = stub
            sys.modules["pypylon.pylon"] = stub.pylon
            had_blaze = sys.modules.get("cameras.blaze_camera")

            def restore():
                sys.modules.pop("pypylon", None)
                sys.modules.pop("pypylon.pylon", None)
                if had_blaze is None:
                    sys.modules.pop("cameras.blaze_camera", None)
                else:
                    sys.modules["cameras.blaze_camera"] = had_blaze

            self.addCleanup(restore)
        from cameras import blaze_camera
        return blaze_camera

    def setUp(self):
        self.blaze = self.blaze_module()

    def test_only_the_requested_components_are_enabled(self):
        camera = FakeBlaze()
        self.blaze.configure_components(camera, ("Range",))
        self.assertEqual(camera.components,
                         {"Range": True, "Intensity": False, "Confidence": False})

    def test_calibration_mode_enables_intensity_alone(self):
        camera = FakeBlaze()
        self.blaze.configure_components(camera, ("Intensity",))
        self.assertEqual(camera.components,
                         {"Range": False, "Intensity": True, "Confidence": False})

    def test_selector_always_ends_on_range(self):
        """Le piège du §6 : les nœuds Scan3d* sont INDEXÉS par le composant
        sélectionné. Un sélecteur laissé sur Intensity rendrait les
        intrinsèques diffusées silencieusement fausses — le nuage se
        déformerait sans qu'aucune erreur n'apparaisse."""
        for components in (("Range",), ("Intensity",), ("Range", "Intensity"), ()):
            with self.subTest(components=components):
                camera = FakeBlaze()
                self.blaze.configure_components(camera, components)
                self.assertEqual(camera.order[-1], "Range")
                self.assertEqual(camera.ComponentSelector.GetValue(), "Range")

    def test_selector_returns_to_range_even_when_a_write_fails(self):
        """Sur TOUS les chemins, y compris l'échec : c'est exactement le cas où
        l'on risquerait de laisser le capteur dans un état incohérent."""
        camera = FakeBlaze(fail_on="Intensity")
        with self.assertRaises(RuntimeError):
            self.blaze.configure_components(camera, ("Intensity",))
        self.assertEqual(camera.ComponentSelector.GetValue(), "Range")

    def test_pixel_format_is_set_after_selection_not_before(self):
        """Le PixelFormat est lui aussi indexé par le composant : le poser
        avant la sélection l'écrirait sur le mauvais."""
        camera = FakeBlaze()
        self.blaze.configure_components(camera, ("Intensity",))
        self.assertEqual(camera.PixelFormat.GetValue(), "Mono16")

    def test_a_camera_without_mono16_is_left_alone(self):
        camera = FakeBlaze(pixel_formats=("Coord3D_C16",))
        self.blaze.configure_components(camera, ("Range",))
        self.assertEqual(camera.PixelFormat.writes, [])

    def test_intensity_absent_raises_a_typed_error(self):
        """Le wizard en fait « intensity_unsupported » et le dit, au lieu de
        laisser l'opérateur attendre des aperçus qui ne viendront jamais."""
        capture = self.blaze.BlazeCameraCapture.__new__(self.blaze.BlazeCameraCapture)
        capture._camera = FakeBlaze(symbolics=("Range", "Confidence"))
        with self.assertRaisesRegex(RuntimeError, "intensity_unsupported"):
            capture.enter_calibration_mode()


if __name__ == "__main__":
    unittest.main()

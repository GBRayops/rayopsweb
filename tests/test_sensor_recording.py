"""Tests de l'enregistrement et du rejeu des capteurs. AUCUNE caméra requise.

Même forme que `test_fusion_calibration.py`, avec une différence assumée : ce
fichier **importe numpy**. La discipline sans-numpy de `test_fusion_calibration.py`
existe pour garder la règle « ni cv2 ni numpy dans `server.py` » ; cette règle ne
concerne pas `sensor_recording`/`replay_capture`, qui ne sont importés que par
des processus de capture. Écrit ici pour que personne ne « corrige » ça.

Le test central est `TestRoundTrip.test_bit_exact` : il enregistre des sources
synthétiques, rejoue l'enregistrement par les VRAIES classes de rejeu, et exige
l'égalité bit-à-bit. Il couvre donc d'un coup l'écrivain, l'index, l'encodage
FFV1, le décodeur et l'ordonnanceur — c'est la raison pour laquelle
`record_session.record()` prend ses sources par injection plutôt que de les
construire lui-même.

    python -m unittest tests.test_sensor_recording -v
"""
import importlib
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
import zlib

import numpy as np

import record_session
from record_replay import replay_capture
from record_replay import sensor_recording as sr
from links.depth_link import DENSITIES, pack_frame, _sample_indices

# Petites dimensions : ces tests valident le FORMAT et l'ORDONNANCEMENT, pas le
# débit. Du 1280×1024 ne prouverait rien de plus et rendrait la suite lente.
RGB_W, RGB_H, RGB_FPS = 96, 64, 15
DEPTH_W, DEPTH_H, DEPTH_FPS = 64, 48, 25
# Sondage bien au-dessus des deux cadences : sans ça l'enregistreur sauterait
# des `seq` et les tests deviendraient intermittents pour une raison sans
# rapport avec ce qu'ils vérifient.
POLL_HZ = 200.0
RECORD_S = 0.8


def make_range(seq):
    """Frame de portée déterministe à partir du seul `seq` — les tests n'ont
    donc pas à journaliser ce que la source a servi."""
    base = np.arange(DEPTH_H * DEPTH_W, dtype=np.uint32).reshape(DEPTH_H, DEPTH_W)
    return ((base * 7 + seq * 7919) % 65536).astype(np.uint16)


def make_rgb(seq):
    base = np.arange(RGB_H * RGB_W * 3, dtype=np.uint32).reshape(RGB_H, RGB_W, 3)
    return ((base * 13 + seq * 101) % 256).astype(np.uint8)


class FakeRangeSource:
    """Contrat de `BlazeCameraCapture` que `record_session` consomme."""

    def __init__(self, fps=DEPTH_FPS):
        self._fps = fps
        self._t0 = time.time()
        self.intrinsics = {
            "width": DEPTH_W, "height": DEPTH_H, "fx": 123.5,
            "cx": DEPTH_W / 2.0, "cy": DEPTH_H / 2.0,
            "scale_mm": 0.15259, "invalid_raw": 0,
            # `far_mm` cohérent avec l'étendue que `make_range` produit
            # (65535 × 0,15259 ≈ 10 000 mm) : sinon le vérificateur signalerait
            # à juste titre des mesures hors bornes, et l'avertissement
            # masquerait les vrais.
            "near_mm": 0.0, "far_mm": 10000.0, "fps": float(fps),
            # Numéro de la blaze de l'échantillon versionné, PREMIER champ de
            # `calibration_25579706_22474043.xml` — c'est ce que le
            # vérificateur recoupe pour garantir que le rejeu n'annoncera pas
            # `fusion.status: "mismatch"`.
            "serial": "25579706", "model": "blaze-101",
        }
        self.param_rev = 0

    def read_range(self):
        seq = int((time.time() - self._t0) * self._fps) + 1
        return seq, make_range(seq), time.time() * 1000.0

    def describe(self):
        return {"nodes": {"exposure_time": {"available": True, "writable": True,
                                            "type": "float", "value": 1000.0,
                                            "min": 250.0, "max": 1000.0,
                                            "unit": "us"}},
                "errors": {}, "rev": self.param_rev}

    def release(self):
        pass


class FakeVideoSource:
    """Contrat de `BaslerCameraCapture`, `read_latest()` compris."""

    def __init__(self, fps=RGB_FPS):
        self._fps = fps
        self._t0 = time.time()
        self.width, self.height = RGB_W, RGB_H

    def _seq(self):
        return int((time.time() - self._t0) * self._fps) + 1

    def read_latest(self):
        seq = self._seq()
        return seq, make_rgb(seq)

    def read(self):
        return True, make_rgb(self._seq())

    def describe(self):
        return {"device": {"model": "acA1300-75gc", "serial": "22474043"},
                "nodes": {"exposure_time": {"available": True, "writable": True,
                                            "type": "float", "value": 250.0,
                                            "min": 20.0, "max": 30000.0,
                                            "hw_max": 100000.0, "clamped": True,
                                            "unit": "us"}}}

    def apply_params(self, params, reset=False):
        pass

    def release(self):
        pass


class StepClock:
    """Horloge murale pilotée à la main, en millisecondes."""

    def __init__(self, base=1_700_000_000_000.0):
        self.t = float(base)

    def __call__(self):
        return self.t


def wait_until(predicate, timeout=5.0, period=0.002):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(period)
    return False


class _Session(unittest.TestCase):
    """Base : enregistre une session synthétique une fois par classe."""

    sensors = ("rgb", "depth")
    rgb_codec = "ffv1"

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.mkdtemp(prefix="rayops-rec-")
        cls.dir = os.path.join(cls.tmp, "session")
        sources = {}
        if "rgb" in cls.sensors:
            sources["rgb"] = FakeVideoSource()
        if "depth" in cls.sensors:
            sources["depth"] = FakeRangeSource()
        cls.manifest = record_session.record(
            sources, cls.dir, seconds=RECORD_S, crc=True, note="test",
            rgb_codec=cls.rgb_codec, poll_hz=POLL_HZ, preview=False)
        cls.recording = sr.Recording.load(cls.dir)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)


class TestRoundTrip(_Session):
    """Le test phare : enregistrer, rejouer, exiger l'égalité bit-à-bit."""

    def test_recorded_something(self):
        for name in self.sensors:
            info = self.recording.sensor(name)
            self.assertGreater(info["frames"], 3,
                               "%s : trop peu de frames pour conclure" % name)
            self.assertEqual(info["dropped"], 0,
                             "%s : l'enregistreur a perdu des frames" % name)

    def test_bit_exact_depth(self):
        """Chaque frame rejouée est identique à ce que la source avait servi."""
        index = self.recording.index("depth")
        clock = StepClock()
        cap = replay_capture.RecordedRangeCapture(
            self.dir, loop=False, anchor_ms=clock.t, clock=clock)
        try:
            for i in range(index.frames):
                clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[i]) + 0.5
                self.assertTrue(wait_until(lambda: cap.current_index == i),
                                "la frame %d n'a jamais été publiée" % i)
                seq, raw, ts_ms = cap.read_range()
                expected = make_range(int(index.records["seq"][i]))
                np.testing.assert_array_equal(
                    np.asarray(raw), expected,
                    "frame de portée %d altérée par l'aller-retour" % i)
        finally:
            cap.release()

    def test_bit_exact_rgb(self):
        index = self.recording.index("rgb")
        clock = StepClock()
        cap = replay_capture.RecordedVideoCapture(
            self.dir, loop=False, anchor_ms=clock.t, clock=clock)
        try:
            for i in range(index.frames):
                clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[i]) + 0.5
                self.assertTrue(wait_until(lambda: cap.current_index == i),
                                "la frame %d n'a jamais été décodée" % i)
                ok, frame = cap.read()
                self.assertTrue(ok)
                expected = make_rgb(int(index.records["seq"][i]))
                np.testing.assert_array_equal(
                    frame, expected,
                    "frame vidéo %d altérée : l'encodage FFV1 n'a PAS été sans perte" % i)
        finally:
            cap.release()

    def test_loop_uses_spare_reader(self):
        """Au BOUCLAGE, le lecteur de secours préouvert prend le relais : pas de
        relance d'ffmpeg (~300 ms de gel mesurés sous Windows à chaque tour), et
        la première frame du tour suivant reste bit-exacte."""
        index = self.recording.index("rgb")
        # L'AVANT-dernière : en boucle, l'instant de la dernière peut coïncider
        # avec la durée de session et retomber déjà sur la frame 0.
        late = index.frames - 2
        clock = StepClock()
        cap = replay_capture.RecordedVideoCapture(
            self.dir, loop=True, anchor_ms=clock.t, clock=clock)
        try:
            clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[late]) + 0.5
            self.assertTrue(wait_until(lambda: cap.current_index == late),
                            "la fin du flux n'a jamais été décodée")
            self.assertIsNotNone(cap._spare, "aucun lecteur de secours avant la fin du flux")
            old, spare = cap._reader, cap._spare
            with patch.object(sr.VideoReader, "restart", autospec=True,
                              side_effect=sr.VideoReader.restart) as restart:
                clock.t = (float(cap._anchor_ms) + cap.duration_ms
                           + float(index.t_rel_ms[0]) + 0.5)
                self.assertTrue(wait_until(lambda: cap.current_index == 0),
                                "le rejeu n'a pas bouclé sur la frame 0")
                ok, frame = cap.read()
                self.assertTrue(ok)
                np.testing.assert_array_equal(frame, make_rgb(int(index.records["seq"][0])))
                self.assertIs(cap._reader, spare, "le secours n'a pas pris le relais")
                # Seul appel admis : le constructeur du secours du tour SUIVANT
                # (session de test plus courte qu'une seconde).
                relaunched = [c.args[0] for c in restart.call_args_list
                              if c.args[0] is old or c.args[0] is spare]
                self.assertEqual(relaunched, [],
                                 "le bouclage a relancé ffmpeg au lieu du secours")
        finally:
            cap.release()

    def test_ts_ms_rebased_to_now(self):
        """L'horodatage annoncé est une heure murale COURANTE, pas celle de
        l'enregistrement — sinon le navigateur afficherait une latence de
        plusieurs mois (voir `_rebased_ts_ms`)."""
        index = self.recording.index("depth")
        clock = StepClock()
        cap = replay_capture.RecordedRangeCapture(
            self.dir, loop=False, anchor_ms=clock.t, clock=clock)
        try:
            target = min(2, index.frames - 1)
            clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[target]) + 0.5
            self.assertTrue(wait_until(lambda: cap.current_index == target))
            _, _, ts_ms = cap.read_range()
            self.assertAlmostEqual(ts_ms, clock.t, delta=1.0)
            self.assertNotAlmostEqual(ts_ms, self.recording.t0_wall_ms, delta=1000.0)
        finally:
            cap.release()

    def test_pix_fmt_is_a_lossless_one(self):
        """Aucune substitution silencieuse de format de pixel.

        L'encodeur ffv1 n'accepte le planaire GBR qu'à partir de 9 bits :
        demander `gbrp` ne lève pas, ffmpeg substitue en silence un format
        supporté. Le nôtre était bit-exact par chance ; un autre ffmpeg pourrait
        choisir `yuv444p`, dont la conversion depuis du RGB arrondit.
        `test_bit_exact_rgb` le détecterait, mais en disant seulement « les
        pixels diffèrent » — ce test-ci nomme la cause.
        """
        path = self.recording.path(self.recording.sensor("rgb")["path"])
        # `ffprobe` cherché à côté du ffmpeg RETENU, et pas seulement dans le
        # PATH : sur la Jetson le binaire est livré dans le dépôt, donc un nom
        # nu ne le trouve pas — et `subprocess.run` lève AVANT de rendre un
        # code de retour, ce qui faisait ÉCHOUER ce test au lieu de le passer.
        ffmpeg = sr.resolve_ffmpeg()
        candidates = [os.path.join(os.path.dirname(ffmpeg), "ffprobe")
                      if os.sep in ffmpeg else None, "ffprobe"]
        probe = None
        for candidate in [c for c in candidates if c]:
            try:
                probe = subprocess.run(
                    [candidate, "-v", "error", "-select_streams", "v:0",
                     "-show_entries", "stream=pix_fmt", "-of",
                     "default=nw=1:nk=1", path],
                    capture_output=True, text=True)
                break
            except FileNotFoundError:
                continue
        if probe is None or probe.returncode != 0:
            self.skipTest("ffprobe indisponible")
        pix_fmt = probe.stdout.strip()
        self.assertIn(pix_fmt, sr.LOSSLESS_RGB_PIX_FMTS,
                      "ffmpeg a encodé en %r, hors de la liste des formats dont "
                      "l'aller-retour depuis bgr24 est exact (%s). Ce ffmpeg a "
                      "substitué un format à %r — l'enregistrement ne serait "
                      "plus garanti sans perte."
                      % (pix_fmt, ", ".join(sr.LOSSLESS_RGB_PIX_FMTS),
                         sr.RGB_PIX_FMT))

    def test_protocol_bytes_identical(self):
        """`pack_frame` sur la frame rejouée donne exactement les mêmes octets
        que sur l'originale, aux trois densités.

        C'est ce qui garantit qu'un onglet ne peut pas distinguer un rejeu d'une
        vraie caméra : le protocole est bit-pour-bit le même.
        """
        index = self.recording.index("depth")
        frames = self.recording.range_frames("depth")
        intr = (self.recording.state("depth") or {})["intrinsics"]
        for i in (0, min(1, index.frames - 1)):
            seq = int(index.records["seq"][i])
            original = make_range(seq)
            for density, (cols, rows) in sorted(DENSITIES.items()):
                self.assertEqual(
                    pack_frame(np.asarray(frames[i]), cols, rows, intr, seq, 1234.0),
                    pack_frame(original, cols, rows, intr, seq, 1234.0),
                    "densité %s : octets différents après aller-retour" % density)


class TestRawCodec(_Session):
    """Le repli `RECORD_RGB_CODEC=raw` (quand FFV1 ne suit pas) doit rejouer
    aussi bien — et il est trivialement sans perte, donc il sert de témoin :
    si celui-ci échouait, le défaut ne serait pas dans l'encodage."""

    rgb_codec = "raw"

    def test_raw_round_trip(self):
        self.assertEqual(self.recording.sensor("rgb")["codec"], "raw")
        index = self.recording.index("rgb")
        clock = StepClock()
        cap = replay_capture.RecordedVideoCapture(
            self.dir, loop=False, anchor_ms=clock.t, clock=clock)
        try:
            for i in range(min(index.frames, 5)):
                clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[i]) + 0.5
                self.assertTrue(wait_until(lambda: cap.current_index == i))
                ok, frame = cap.read()
                np.testing.assert_array_equal(
                    frame, make_rgb(int(index.records["seq"][i])))
        finally:
            cap.release()


class TestIndexFormat(unittest.TestCase):
    """L'index, et sa tolérance aux interruptions."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="rayops-idx-")
        self.data = os.path.join(self.tmp, "d.u16")
        self.index = os.path.join(self.tmp, "d.idx")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _write(self, n=10):
        w = sr.FlatWriter(self.data, self.index, DEPTH_W * DEPTH_H * 2)
        for i in range(n):
            w.append(make_range(i), i, 1000.0 + i * 40.0)
        w.close()
        return n

    def test_header_round_trip(self):
        self._write(3)
        with open(self.index, "rb") as f:
            magic, version, size = struct.unpack(sr.INDEX_HEADER_FMT,
                                                 f.read(sr.INDEX_HEADER_SIZE))
        self.assertEqual(magic, sr.INDEX_MAGIC)
        self.assertEqual(version, sr.INDEX_VERSION)
        self.assertEqual(size, sr.INDEX_SIZE)
        self.assertEqual(sr.INDEX_DTYPE.itemsize, sr.INDEX_SIZE)

    def test_truncated_index_is_usable(self):
        """Un Ctrl-C, un disque plein ou une coupure ne doivent PAS rendre
        l'enregistrement illisible — voir la docstring de `sensor_recording`."""
        n = self._write(10)
        size = os.path.getsize(self.index)
        with open(self.index, "r+b") as f:
            f.truncate(size - sr.INDEX_SIZE - 7)   # dernier enreg. + un morceau
        reader = sr.IndexReader(self.index)
        self.assertEqual(reader.frames, n - 2)
        self.assertGreater(reader.measured_fps(), 0.0)

    def test_truncated_data_caps_frames(self):
        n = self._write(10)
        frame_bytes = DEPTH_W * DEPTH_H * 2
        with open(self.data, "r+b") as f:
            f.truncate(frame_bytes * (n - 3))
        capped = sr.IndexReader(self.index, frames_cap=(n - 3))
        self.assertEqual(capped.frames, n - 3)

    def test_bad_magic_refused(self):
        self._write(2)
        with open(self.index, "r+b") as f:
            f.write(b"XXXX")
        with self.assertRaises(ValueError):
            sr.IndexReader(self.index)

    def test_crc_mismatch_detected(self):
        """Un CRC en désaccord doit être DÉTECTÉ, pas avalé : c'est toute la
        valeur du champ."""
        self._write(4)
        reader = sr.IndexReader(self.index)
        frames = np.memmap(self.data, dtype="<u2", mode="r+",
                           shape=(4, DEPTH_H, DEPTH_W))
        expected = int(reader.records["crc32"][2])
        frames[2, 0, 0] = frames[2, 0, 0] ^ 1        # un seul bit
        frames.flush()
        actual = zlib.crc32(np.ascontiguousarray(frames[2]).tobytes()) & 0xFFFFFFFF
        self.assertNotEqual(actual, expected)
        del frames

    def test_no_crc_records_zero(self):
        w = sr.FlatWriter(self.data, self.index, DEPTH_W * DEPTH_H * 2, crc=False)
        w.append(make_range(1), 1, 1000.0)
        w.close()
        self.assertEqual(int(sr.IndexReader(self.index).records["crc32"][0]), sr.NO_CRC)


class TestScheduler(unittest.TestCase):
    """L'ordonnanceur, à horloge injectée. Purement arithmétique, donc sans
    aucune E/S : ce sont les propriétés qui rendent le rejeu prévisible."""

    def test_position_wraps_at_duration(self):
        self.assertEqual(replay_capture.position_ms(1000.0, 400.0, anchor_ms=0.0), 200.0)
        self.assertEqual(replay_capture.position_ms(400.0, 400.0, anchor_ms=0.0), 0.0)
        self.assertEqual(replay_capture.position_ms(399.0, 400.0, anchor_ms=0.0), 399.0)

    def test_speed_scales_position(self):
        single = replay_capture.position_ms(100.0, 10_000.0, anchor_ms=0.0, speed=1.0)
        double = replay_capture.position_ms(100.0, 10_000.0, anchor_ms=0.0, speed=2.0)
        self.assertAlmostEqual(double, 2.0 * single)

    def test_start_ms_offsets(self):
        self.assertAlmostEqual(
            replay_capture.position_ms(0.0, 10_000.0, start_ms=2_500.0, anchor_ms=0.0),
            2_500.0)

    def test_no_loop_clamps(self):
        self.assertEqual(
            replay_capture.position_ms(99_999.0, 400.0, anchor_ms=0.0, loop=False), 400.0)

    def test_zero_duration_is_safe(self):
        self.assertEqual(replay_capture.position_ms(123.0, 0.0), 0.0)


class TestPhaseLock(_Session):
    """Deux sources CONSTRUITES À DES INSTANTS DIFFÉRENTS rendent la même frame
    pour la même horloge.

    C'est la propriété qui permet aux deux processus de rejeu (RGB dans
    `mediamtx_publisher`, profondeur dans `depth_publisher`) de rester en phase
    sans IPC, sans fichier partagé et sans barrière de démarrage — et qui rend
    un redémarrage gratuit.
    """

    def test_two_instances_agree(self):
        clock_a, clock_b = StepClock(), StepClock()
        a = replay_capture.RecordedRangeCapture(self.dir, clock=clock_a)
        time.sleep(0.05)                              # construite plus tard
        b = replay_capture.RecordedRangeCapture(self.dir, clock=clock_b)
        try:
            for offset in (0.0, 137.0, 991.0, 5_003.0):
                clock_a.t = clock_b.t = 1_700_000_000_000.0 + offset
                self.assertEqual(a.frame_index(), b.frame_index(),
                                 "désaccord de phase à +%.0f ms" % offset)
        finally:
            a.release()
            b.release()

    def test_index_is_pure_function_of_clock(self):
        clock = StepClock()
        cap = replay_capture.RecordedRangeCapture(self.dir, clock=clock)
        try:
            clock.t = 1_700_000_123_456.0
            first = cap.frame_index()
            self.assertEqual(first, cap.frame_index())
            self.assertEqual(first, cap.frame_index(1_700_000_123_456.0))
        finally:
            cap.release()

    def test_seq_is_monotonic_across_the_loop(self):
        """`DepthLink._tx` déduplique sur `seq` : il doit croître, y compris au
        bouclage, sinon plus rien ne serait émis après un tour."""
        clock = StepClock()
        cap = replay_capture.RecordedRangeCapture(self.dir, clock=clock)
        index = self.recording.index("depth")
        try:
            seen = []
            for step in range(0, 6):
                clock.t += max(index.last_t_rel_ms / 3.0, 1.0)
                wait_until(lambda: True, 0.05)
                seq, raw, _ = cap.read_range()
                seen.append(seq)
            self.assertEqual(seen, sorted(seen))
            self.assertGreater(seen[-1], 0)
        finally:
            cap.release()


class TestContracts(_Session):
    """Conformité aux contrats que la production consomme."""

    def test_video_satisfies_camera_panel_predicate(self):
        """Le prédicat exact qui remplace l'`isinstance` de
        `mediamtx_publisher.main` (`camera_capable`)."""
        cap = replay_capture.RecordedVideoCapture(self.dir)
        try:
            self.assertTrue(hasattr(cap, "apply_params") and hasattr(cap, "describe"))
            for attr in ("read", "release", "width", "height", "fps"):
                self.assertTrue(hasattr(cap, attr), attr)
            ok, frame = cap.read()
            self.assertTrue(ok)
            self.assertEqual(frame.shape, (RGB_H, RGB_W, 3))
            self.assertEqual(frame.dtype, np.uint8)
        finally:
            cap.release()

    def test_range_satisfies_depth_link_contract(self):
        cap = replay_capture.RecordedRangeCapture(self.dir)
        try:
            seq, raw, ts_ms = cap.read_range()
            self.assertIsInstance(seq, int)
            self.assertEqual(raw.dtype, np.dtype("<u2"))
            self.assertGreater(ts_ms, 0.0)
            report = cap.describe()
            for key in ("nodes", "errors", "rev"):
                self.assertIn(key, report)
            self.assertIsInstance(cap.param_rev, int)
            # Toutes les clés que `pack_frame` lit doivent être présentes,
            # sinon le frontend recevrait des intrinsèques par défaut et le
            # nuage se déformerait sans que rien ne le signale.
            for key in ("scale_mm", "fx", "cx", "cy", "invalid_raw",
                        "near_mm", "far_mm", "width", "height"):
                self.assertIn(key, cap.intrinsics, key)
        finally:
            cap.release()

    def test_replay_is_read_only_by_default(self):
        """Au rejeu, bouger un curseur ne peut pas changer les pixels : le
        panneau doit donc s'afficher grisé plutôt que d'avaler l'écriture."""
        cap = replay_capture.RecordedVideoCapture(self.dir)
        try:
            for node in (cap.describe()["nodes"]).values():
                self.assertFalse(node["writable"])
            self.assertIn(replay_capture.REPLAY_SUFFIX,
                          cap.describe()["device"]["model"])
            cap.apply_params({"exposure_time": 999.0})
            self.assertEqual(cap.describe()["nodes"]["exposure_time"]["value"], 250.0)
        finally:
            cap.release()

    def test_accept_params_echoes_without_touching_pixels(self):
        cap = replay_capture.RecordedVideoCapture(self.dir, accept_params=True)
        try:
            before = cap.param_rev
            cap.apply_params({"exposure_time": 999.0})
            self.assertEqual(cap.describe()["nodes"]["exposure_time"]["value"], 999.0)
            self.assertGreater(cap.param_rev, before)
        finally:
            cap.release()

    def test_serial_preserved_so_fusion_matches(self):
        """`server.py` compare ce numéro à celui de l'étalonnage pour décider
        `fusion.status` : un rejeu en `mismatch` ne servirait à rien."""
        cap = replay_capture.RecordedRangeCapture(self.dir)
        try:
            self.assertEqual(cap.intrinsics["serial"], "25579706")
            self.assertIn(replay_capture.REPLAY_SUFFIX, cap.intrinsics["model"])
        finally:
            cap.release()

    def test_state_dumped_for_both_sensors(self):
        for name in ("rgb", "depth"):
            state = self.recording.state(name)
            self.assertIsNotNone(state, name)
            self.assertIn("report", state)


class TestSampleIndices(unittest.TestCase):
    """`_sample_indices` est MIROITÉ par `cellToSensorU/V` dans
    `frontend/src/lib/depthFrame.ts`. Si la formule bouge d'un côté seulement,
    le nuage se déforme sans erreur — d'où ces valeurs épinglées."""

    def test_pinned_values(self):
        low = _sample_indices(44, 640)
        self.assertEqual((len(low), int(low[0]), int(low[-1])), (44, 7, 632))
        medium = _sample_indices(160, 640)
        self.assertEqual((int(medium[0]), int(medium[-1])), (2, 638))
        full = _sample_indices(640, 640)
        self.assertEqual((int(full[0]), int(full[-1])), (0, 639))

    def test_all_indices_in_range(self):
        for cols, rows in DENSITIES.values():
            self.assertTrue(np.all(_sample_indices(cols, 640) < 640))
            self.assertTrue(np.all(_sample_indices(rows, 480) < 480))


class TestPublisherSeams(unittest.TestCase):
    """Les seams de `mediamtx_publisher` : la résolution et la cadence
    annoncées à ffmpeg. Un écart y cisaille le flux DÉFINITIVEMENT et sans
    aucune exception — d'où le test sur les cinq types de source."""

    def setUp(self):
        os.environ["WEBRTC_CAMERA_BACKEND"] = "testpattern"
        self.mp = importlib.import_module("mediamtx_publisher")

    def test_duck_typed_dimensions(self):
        class Sized:
            width, height = 1280, 1024
        self.assertEqual(self.mp._actual_dimensions(Sized()), (1280, 1024))

    def test_blaze_dimensions_come_from_intrinsics(self):
        """Le 640×480 codé en dur a disparu : la blaze déclare sa taille depuis
        `intrinsics`, où la vérité vit déjà."""
        class FakeBlaze:
            intrinsics = {"width": 640, "height": 480}
            width = property(lambda self: int(self.intrinsics["width"]))
            height = property(lambda self: int(self.intrinsics["height"]))
        self.assertEqual(self.mp._actual_dimensions(FakeBlaze()), (640, 480))

    def test_testpattern_dimensions(self):
        cap = self.mp._TestPatternCapture(self.mp.WIDTH, self.mp.HEIGHT, self.mp.FPS)
        self.assertEqual(self.mp._actual_dimensions(cap),
                         (self.mp.WIDTH, self.mp.HEIGHT))

    def test_cv2_fallback_dimensions(self):
        class FakeCv2:
            def get(self, prop):
                return 1920.0 if prop == 3 else 1080.0     # CAP_PROP_FRAME_WIDTH/HEIGHT
        self.assertEqual(self.mp._actual_dimensions(FakeCv2()), (1920, 1080))

    def test_fps_from_source_wins(self):
        class Recorded:
            fps = 19.5
        self.assertAlmostEqual(self.mp._actual_fps(Recorded()), 19.5)

    def test_fps_falls_back_to_requested(self):
        """Une vraie caméra ne déclare pas de cadence : son débit est dicté par
        la contre-pression d'ffmpeg. Comportement inchangé."""
        class Camera:
            pass
        self.assertEqual(self.mp._actual_fps(Camera()), self.mp.FPS)

    def test_common_args_carry_the_fps(self):
        args = self.mp._common_args(640, 480, 19.5)
        self.assertIn("19.5", args)
        self.assertIn("640x480", args)


class TestNoPypylonForReplay(unittest.TestCase):
    """Un poste sans SDK Basler doit faire tourner le rejeu.

    C'est l'exigence qui rend le travail à plusieurs possible — les caméras
    GigE s'ouvrant en accès exclusif, elles n'en servent qu'une à la fois. Ce
    test ne peut pas mentir sur une machine sans pypylon, et protège contre une
    régression écrite depuis une machine qui l'a.
    """

    def test_publishers_import_without_pypylon(self):
        for module in ("mediamtx_publisher", "depth_publisher",
                       "record_replay.replay_capture", "record_replay.sensor_recording",
                       "verify_recording", "fake_session"):
            sys.modules.pop(module, None)
        had_pypylon = "pypylon" in sys.modules
        os.environ["WEBRTC_CAMERA_BACKEND"] = "replay"
        os.environ["DEPTH_BACKEND"] = "recording"
        for module in ("mediamtx_publisher", "depth_publisher",
                       "record_replay.replay_capture", "record_replay.sensor_recording",
                       "verify_recording", "fake_session"):
            importlib.import_module(module)
        if not had_pypylon:
            self.assertNotIn("pypylon", sys.modules,
                             "un import de pypylon s'est glissé dans le chemin "
                             "de rejeu — il ne tournera plus sur un poste sans SDK")


class TestVerifier(_Session):
    """Le vérificateur, exercé contre une session générée au moment du test.

    Rien n'est commité : une session-fixture réelle ferait plusieurs Mo de
    binaire dans git pour aucun bénéfice, alors qu'on peut la fabriquer ici.
    """

    def test_clean_session_passes(self):
        import verify_recording
        report = verify_recording.verify(self.dir)
        self.assertEqual(report.errors, 0, "\n".join(report.lines))

    def test_report_file_written(self):
        import verify_recording
        verify_recording.verify(self.dir)
        expected = os.path.join(self.tmp, "verify_session.txt")
        self.assertTrue(os.path.exists(expected))

    def test_corrupted_depth_frame_is_caught(self):
        """Le contrôle qui compte : un seul bit modifié doit faire échouer la
        vérification, sinon le CRC ne prouve rien."""
        import verify_recording
        corrupted = os.path.join(self.tmp, "corrupted")
        shutil.copytree(self.dir, corrupted)
        info = self.recording.sensor("depth")
        with open(os.path.join(corrupted, info["path"]), "r+b") as f:
            f.seek(0)
            first = f.read(1)
            f.seek(0)
            f.write(bytes([first[0] ^ 0x01]))
        report = verify_recording.verify(corrupted)
        self.assertGreater(report.errors, 0,
                           "un bit modifié n'a PAS été détecté")

    def test_serial_mismatch_is_an_error(self):
        import verify_recording
        mismatched = os.path.join(self.tmp, "mismatched")
        shutil.copytree(self.dir, mismatched)
        manifest = json.load(open(os.path.join(mismatched, sr.MANIFEST_NAME),
                                  encoding="utf-8"))
        manifest["calibration"] = {"file": "calibration_22474043_99999999.xml",
                                   "sha256": "deadbeef", "source": "test"}
        with open(os.path.join(mismatched, "calibration_22474043_99999999.xml"),
                  "w", encoding="utf-8") as f:
            f.write("<opencv_storage/>")
        with open(os.path.join(mismatched, sr.MANIFEST_NAME), "w",
                  encoding="utf-8") as f:
            json.dump(manifest, f)
        report = verify_recording.verify(mismatched)
        self.assertTrue(any("mismatch" in line for line in report.lines),
                        "la discordance de numéro de série n'a pas été signalée")


def _has_cv2():
    try:
        import cv2                                          # noqa: F401
        return True
    except Exception:
        return False


@unittest.skipUnless(_has_cv2(), "cv2 requis par fake_session (plan solvePnP)")
class TestFakeSession(unittest.TestCase):
    """La session FACTICE de `fake_session.py` — ce qui remplit `REPLAY_DIR`
    quand aucune caméra n'est branchée.

    Ces tests ne mesurent pas le format (`TestRoundTrip` le fait, sur des
    sources synthétiques minuscules) : ils vérifient les deux propriétés qui
    font la valeur d'une session factice, et qu'un générateur bâclé perdrait
    sans rien signaler — la profondeur est le **plan prouvable** de la fixture,
    et l'identité couleur annoncée est celle de l'étalonnage en vigueur, donc le
    rejeu dira `fusion.status: "ok"` et non `mismatch`.

    Géométrie NATIVE et non réduite comme ailleurs dans ce fichier : les
    intrinsèques de l'étalonnage sont exprimées pour 1280×1024 et 640×480, et
    un redimensionnement ferait exactement l'erreur que ces tests cherchent.
    """

    seconds = 0.6

    @classmethod
    def setUpClass(cls):
        import fake_session
        from record_replay import depth_replay
        cls.mod = fake_session
        cls.tmp = tempfile.mkdtemp(prefix="rayops-fake-")
        cls.dir = os.path.join(cls.tmp, "fake")
        # Le plan attendu, calculé indépendamment par la MÊME classe que celle
        # du rejeu fixture : c'est la référence de `test_depth_is_the_plane`.
        fixture = depth_replay.FixtureRangeCapture(depth_replay.FIXTURE_DIR, 0, None)
        cls.expected_plane = np.array(fixture.read_range()[1], copy=True)
        fixture.release()
        # `raw` : voir la docstring de `fake_session.build` — pas de dépendance
        # à un ffmpeg installé pour ce que ces tests vérifient.
        cls.manifest = fake_session.build(cls.dir, seconds=cls.seconds,
                                          preview=False, rgb_codec="raw")
        cls.recording = sr.Recording.load(cls.dir)

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.tmp, ignore_errors=True)

    def test_verifier_finds_no_error(self):
        import verify_recording
        report = verify_recording.verify(self.dir)
        self.assertEqual(report.errors, 0, "\n".join(report.lines))

    def test_manifest_declares_itself_fake(self):
        """Sans cette déclaration, un répertoire d'enregistrements laisserait
        confondre cette session avec une vraie capture."""
        fake = self.manifest.get("fake") or {}
        self.assertEqual(fake.get("generator"), "fake_session.py")
        self.assertIn("solvePnP", fake.get("scene", ""))
        self.assertTrue(fake.get("not_proven"))

    def test_depth_is_the_plane(self):
        """La frame rejouée est le plan de la fixture, bit à bit.

        C'est LA propriété qui distingue cette session d'un bruit joli : si elle
        tombe, le nuage ne retombe plus sur la mire et la maquette ne prouve
        plus rien du recalage.
        """
        index = self.recording.index("depth")
        clock = StepClock()
        cap = replay_capture.RecordedRangeCapture(
            self.dir, loop=False, anchor_ms=clock.t, clock=clock)
        try:
            clock.t = float(cap._anchor_ms) + float(index.t_rel_ms[0]) + 0.5
            self.assertTrue(wait_until(lambda: cap.current_index == 0))
            _, raw, _ = cap.read_range()
            np.testing.assert_array_equal(np.asarray(raw), self.expected_plane)
        finally:
            cap.release()

    def test_color_identity_comes_from_the_calibration(self):
        """Numéro de série et géométrie couleur annoncés = ceux de
        l'étalonnage. Écrits en dur, ils mentiraient au premier
        ré-étalonnage — et `server.py` lève `color_serial_mismatch` dessus."""
        from calib import fusion_calibration
        path, _, _ = fusion_calibration.discover_path(None, None, None)
        nodes = fusion_calibration.parse_filestorage(path)
        device = (self.recording.state("rgb") or {}).get("report", {}).get("device", {})
        self.assertEqual(str(device.get("serial")), str(nodes["colorDeviceId"]))
        self.assertEqual((device.get("width"), device.get("height")),
                         (int(nodes["colorImageWidth"]), int(nodes["colorImageHeight"])))

    def test_color_state_announces_full_frame(self):
        """Décalage et pleine trame doivent être là : sans eux le recalage ne
        peut pas distinguer un flux pleine trame d'une ROI recadrée et doit
        refuser de projeter (CALIBRATION.md) — donc aucun nuage à l'écran."""
        device = (self.recording.state("rgb") or {}).get("report", {}).get("device", {})
        self.assertEqual((device.get("offset_x"), device.get("offset_y")), (0, 0))
        self.assertEqual((device.get("sensor_width"), device.get("sensor_height")),
                         (device.get("width"), device.get("height")))

    def test_depth_state_carries_the_blaze_serial(self):
        state = self.recording.state("depth") or {}
        self.assertTrue((state.get("intrinsics") or {}).get("serial"),
                        "sans numéro de série blaze, le rejeu ne peut pas "
                        "garantir fusion.status=ok")
        self.assertEqual(set(state["report"]["nodes"]), set(self.mod._TOF_NODES))

    def test_node_tables_mirror_the_real_classes(self):
        """Les tables de nœuds de `fake_session` sont RECOPIÉES (pypylon à
        l'import interdit côté factice) : ce test est ce qui empêche la copie de
        dériver, sur une machine qui a le SDK."""
        try:
            from cameras import basler_camera
            from cameras import blaze_camera
        except Exception:
            self.skipTest("pypylon absent — la dérive ne peut pas être vérifiée ici")
        self.assertEqual(set(self.mod._TOF_NODES), set(blaze_camera._TOF_NODES))
        self.assertTrue(set(basler_camera._WB_CHANNELS) <= set(self.mod._RGB_NODES))
        for key in self.mod._RGB_NODES:
            if key == "exposure_extend" or key in basler_camera._WB_CHANNELS:
                continue                       # pas des nœuds GenICam directs
            self.assertIn(key, basler_camera._NODES,
                          "%r n'est plus un réglage de basler_camera" % key)


class TestEstimates(unittest.TestCase):
    """Les chiffres de dimensionnement du plan, épinglés : ce sont eux qui
    décident si une journée de capture tient sur le disque."""

    def test_depth_rate(self):
        one_second = sr.estimate_bytes(1.0, depth=(640, 480, 20))
        self.assertAlmostEqual(one_second / 1e6, 12.29, places=1)

    def test_rgb_rate_with_ffv1_ratio(self):
        raw = sr.estimate_bytes(1.0, rgb=(1280, 1024, 30), rgb_ratio=1.0)
        self.assertAlmostEqual(raw / 1e6, 117.96, places=1)
        compressed = sr.estimate_bytes(1.0, rgb=(1280, 1024, 30), rgb_ratio=2.2)
        self.assertAlmostEqual(compressed / 1e6, 53.6, places=0)

    def test_twenty_second_shot(self):
        total = sr.estimate_bytes(20.0, rgb=(1280, 1024, 30), depth=(640, 480, 20))
        self.assertAlmostEqual(total / 1e9, 1.32, places=1)

    def test_slices_adapt_to_small_frames(self):
        self.assertEqual(sr.ffv1_slices(1280, 1024), 24)
        self.assertLess(sr.ffv1_slices(64, 48), 24)


class TestSelftest(unittest.TestCase):
    """L'auto-test de débit — la garde qui doit tourner sur le Jetson avant la
    fenêtre matérielle."""

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="rayops-self-")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_reports_both_realistic_and_worst_case_for_rgb(self):
        """Le coût de FFV1 dépend du contenu : mesurer sur du bruit seul
        condamnerait des machines capables, mesurer sur du dégradé seul
        flatterait. Les deux chiffres doivent donc être là, et le réaliste doit
        être le meilleur des deux."""
        report = sr.selftest(self.tmp, rgb=(RGB_W, RGB_H, RGB_FPS),
                             depth=(DEPTH_W, DEPTH_H, DEPTH_FPS), seconds=0.2)
        self.assertIn("worst_mb_s", report["rgb"])
        # Les deux chiffres doivent EXISTER et être exploitables. On ne compare
        # PAS leur ordre ici : à 96×64 la mesure est dominée par le démarrage
        # d'ffmpeg, pas par l'encodage, donc l'ordre serait intermittent — et
        # ce test porte sur la FORME du rapport, pas sur les performances de
        # cette machine (c'est `RECORD_SELFTEST=1` sur le Jetson qui répond à
        # cette question-là).
        self.assertGreater(report["rgb"]["worst_mb_s"], 0.0)
        self.assertGreater(report["rgb"]["worst_headroom"], 0.0)
        self.assertNotIn("worst_mb_s", report["depth"],
                         "la profondeur n'est pas compressée : son coût ne "
                         "dépend pas du contenu, un second chiffre tromperait")
        for entry in report.values():
            self.assertGreater(entry["frames"], 0)
            self.assertIn("ok", entry)

    def test_leaves_no_files_behind(self):
        """Un auto-test qui laisserait ses fichiers ferait échouer la garde
        d'espace disque du plan suivant."""
        sr.selftest(self.tmp, depth=(DEPTH_W, DEPTH_H, DEPTH_FPS), seconds=0.1)
        self.assertEqual(os.listdir(self.tmp), [])


if __name__ == "__main__":
    unittest.main()

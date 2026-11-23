import time
import unittest

from motor_drives import turret_send


class FreezeHoldTest(unittest.TestCase):
    """freeze_hold() (interrupteur moteurs OFF) : aucune E/S, la tourelle reste
    là où elle est commandée à cet instant."""

    def setUp(self):
        self._saved = (turret_send._hold_target, turret_send._hold_path)

    def tearDown(self):
        turret_send._hold_target, turret_send._hold_path = self._saved

    def test_nothing_commanded(self):
        turret_send._hold_target, turret_send._hold_path = None, None
        self.assertIsNone(turret_send.freeze_hold())
        self.assertIsNone(turret_send._hold_target)

    def test_keeps_held_target(self):
        turret_send._hold_target, turret_send._hold_path = (100, -50), None
        self.assertEqual(turret_send.freeze_hold(), (100, -50))
        self.assertEqual(turret_send._hold_target, (100, -50))

    def test_stops_path_on_current_point(self):
        # Trajet de 0 à 1000 counts en 10 s, démarré il y a 5 s : figé à mi-chemin,
        # pas sur son arrivée.
        turret_send._hold_target = (1000, 2000)
        turret_send._hold_path = (time.monotonic() - 5.0, [0.0, 10.0], [(0, 0), (1000, 2000)])
        pan, tilt = turret_send.freeze_hold()
        self.assertAlmostEqual(pan, 500, delta=20)
        self.assertAlmostEqual(tilt, 1000, delta=40)
        self.assertIsNone(turret_send._hold_path)
        self.assertEqual(turret_send._hold_target, (pan, tilt))
        self.assertFalse(turret_send.path_active())


if __name__ == "__main__":
    unittest.main()

"""Règles de sûreté du contrôleur de tir, contre le vrai driver + émulateur.

Horloge injectée : le chien de garde est piloté pas à pas (`guard_step`,
`poll_step`) sans attendre de délai réel.
"""
import unittest

from laser_drive import laser_control
from laser_drive.fake_sf6100 import FakeSf6100Port
from laser_drive.laser_control import LaserController, check_trace_path
from laser_drive.sf6100_driver import Sf6100Driver


def solve_tilt_limit(u, v, depth):
    """Débattement factice : « élévation » = v / 10, limitée à ±15°."""
    el = v / 10
    ok = -15 <= el <= 15
    return 0.0, el, ok, None if ok else f"élévation {el:+.1f}° hors -15..15°"


class TracePathTest(unittest.TestCase):
    def test_path_inside_limits(self):
        self.assertEqual(check_trace_path(solve_tilt_limit, (0, -100), (0, 100), 2000, 3000), (True, None, None))

    def test_end_outside(self):
        ok, t, why = check_trace_path(solve_tilt_limit, (0, 0), (0, 200), 2000, 3000)
        self.assertFalse(ok)
        self.assertAlmostEqual(t, 0.8)       # v = 160 -> 16° : premier échantillon hors limites
        self.assertIn("+16.0°", why)

    def test_start_outside(self):
        ok, t, _ = check_trace_path(solve_tilt_limit, (0, -300), (0, 0), 2000, 3000)
        self.assertFalse(ok)
        self.assertEqual(t, 0.0)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class LaserControlTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.clock = Clock()
        self.port = FakeSf6100Port()
        self.aimed = []
        self.reachable = True
        self.focus = []

        def aim(u, v, depth):
            self.aimed.append((u, v, depth))
            return self.reachable, None if self.reachable else "pan-travel"

        self.ctl = LaserController(lambda: Sf6100Driver(self.port, settle_s=0), "mock",
                                   aim=aim, solve=lambda u, v, d: (0.0, 0.0, True, None),
                                   focus=self.focus.append,
                                   clock=self.clock)
        await self.ctl.poll_step()          # première connexion
        self.assertTrue(self.ctl.connected)
        self.owner = object()

    async def asyncTearDown(self):
        await self.ctl.shutdown()

    async def _armed_firing(self):
        self.assertIsNone(self.ctl.set_fire_depth(2500))
        self.assertIsNone(await self.ctl.arm(True))
        self.assertIsNone(await self.ctl.fire(True, self.owner))
        self.assertTrue(self.port.started)

    async def test_fire_refused_when_disarmed_or_without_depth(self):
        self.assertEqual(await self.ctl.fire(True, self.owner), "laser désarmé")
        await self.ctl.arm(True)
        self.assertEqual(await self.ctl.fire(True, self.owner), "aucune profondeur de tir désignée")
        self.assertFalse(self.port.started)

    async def test_fire_and_release(self):
        await self._armed_firing()
        await self.ctl.fire(False, self.owner)
        self.assertFalse(self.port.started)
        self.assertIsNone(self.ctl.fault)

    async def test_keepalive_timeout_cuts(self):
        await self._armed_firing()
        self.clock.now += laser_control.KEEPALIVE_S * 0.8
        self.ctl.keepalive(self.owner)
        self.clock.now += laser_control.KEEPALIVE_S * 0.8
        await self.ctl.guard_step()
        self.assertTrue(self.port.started, "un keepalive régulier maintient le tir")
        self.clock.now += laser_control.KEEPALIVE_S + 0.01
        await self.ctl.guard_step()
        self.assertFalse(self.port.started)
        self.assertEqual(self.ctl.fault, "keepalive")
        self.assertFalse(self.ctl.armed)
        self.assertIsNotNone(await self.ctl.fire(True, self.owner), "faute = tir bloqué")

    async def test_keepalive_from_other_tab_ignored(self):
        await self._armed_firing()
        self.clock.now += laser_control.KEEPALIVE_S + 0.01
        self.ctl.keepalive(object())
        await self.ctl.guard_step()
        self.assertFalse(self.port.started)

    async def test_owner_disconnect_cuts_and_disarms(self):
        await self._armed_firing()
        await self.ctl.owner_gone(object())
        self.assertTrue(self.port.started, "un autre onglet qui part ne coupe pas")
        await self.ctl.owner_gone(self.owner)
        self.assertFalse(self.port.started)
        self.assertFalse(self.ctl.armed)
        self.assertEqual(self.ctl.fault, "onglet_deconnecte")

    async def test_depth_and_params_locked_while_firing(self):
        await self._armed_firing()
        self.assertIsNotNone(self.ctl.set_fire_depth(3000))
        self.assertEqual(self.ctl.fire_depth_mm, 2500)
        self.assertIsNotNone(await self.ctl.set_params(2.0, 20.0, 10.0))
        await self.ctl.fire(False, self.owner)
        self.assertIsNone(self.ctl.set_fire_depth(3000))
        self.assertEqual(self.focus[-1], 3000)
        self.assertIsNone(await self.ctl.set_params(2.0, 20.0, 10.0))

    async def test_hardware_lock_cuts(self):
        await self._armed_firing()
        self.port.inject_fault("interlock")
        await self.ctl.poll_step()
        self.assertFalse(self.ctl.firing)
        self.assertEqual(self.ctl.fault, "verrou:interlock")
        self.assertIsNotNone(await self.ctl.clear_fault(), "verrou encore actif")
        self.port.clear_faults()
        self.assertIsNone(await self.ctl.clear_fault())

    async def test_unexpected_emission_cuts(self):
        self.port.force_started()
        await self.ctl.poll_step()
        self.assertFalse(self.port.started)
        self.assertEqual(self.ctl.fault, "emission_inattendue")

    async def test_serial_loss_cuts(self):
        await self._armed_firing()
        self.port.inject_fault("link")
        await self.ctl.poll_step()
        self.assertFalse(self.ctl.connected)
        self.assertFalse(self.ctl.firing)
        self.assertEqual(self.ctl.fault, "driver")

    async def test_trace_interpolates_depth_and_stops(self):
        await self.ctl.arm(True)
        a, b = (100, 200), (300, 400)
        self.assertIsNone(await self.ctl.run_trace(self.owner, a, b, 2000, 3000, 2.0))
        self.assertFalse(self.port.started)
        await self.ctl.guard_step()         # 1er point visé -> émission
        self.assertEqual(self.aimed[-1], (100, 200, 2000))
        self.assertTrue(self.port.started)
        self.assertIsNotNone(self.ctl.set_fire_depth(1000), "profondeur verrouillée en tracé")
        self.clock.now += 1.0
        self.ctl.keepalive(self.owner)
        await self.ctl.guard_step()
        u, v, depth = self.aimed[-1]
        self.assertAlmostEqual(u, 200)
        self.assertAlmostEqual(v, 300)
        self.assertAlmostEqual(depth, 2500)
        self.clock.now += 1.01
        self.ctl.keepalive(self.owner)
        await self.ctl.guard_step()
        self.assertIsNone(self.ctl.trace)
        self.assertFalse(self.port.started)
        self.assertEqual(self.ctl.fire_depth_mm, 3000)
        self.assertIsNone(self.ctl.fault)

    async def test_trace_out_of_travel_refused_before_start(self):
        self.ctl._solve = solve_tilt_limit
        await self.ctl.arm(True)
        reason = await self.ctl.run_trace(self.owner, (0, 0), (0, 200), 2000, 3000, 1.0)
        self.assertIn("hors débattement à 80 %", reason)
        self.assertIsNone(self.ctl.trace)
        self.assertIsNone(self.ctl.fault, "une erreur de désignation n'est pas une faute")
        self.assertTrue(self.ctl.armed)
        await self.ctl.guard_step()
        self.assertEqual(self.aimed, [])
        self.assertFalse(self.port.started)

    async def test_trace_unreachable_cuts(self):
        await self.ctl.arm(True)
        await self.ctl.run_trace(self.owner, (0, 0), (1, 1), 2000, 2000, 1.0)
        await self.ctl.guard_step()
        self.reachable = False
        self.clock.now += 0.1
        self.ctl.keepalive(self.owner)
        await self.ctl.guard_step()
        self.assertFalse(self.port.started)
        self.assertTrue(self.ctl.fault.startswith("inatteignable"))


if __name__ == "__main__":
    unittest.main()

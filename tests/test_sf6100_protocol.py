"""Protocole SF6100 et driver, exercés contre l'émulateur au niveau octets.

Le driver réel et l'émulateur partagent `sf6100_protocol` : si ces tests
passent, le seul inconnu restant avec le matériel est le transport lui-même.
"""
import unittest

from laser_drive import sf6100_protocol as p
from laser_drive.fake_sf6100 import DEVICE_ID, FakeSf6100Port
from laser_drive.sf6100_driver import LaserLinkError, Sf6100Driver


class ProtocolTest(unittest.TestCase):
    def test_encode(self):
        self.assertEqual(p.encode_set(p.CMD_CURRENT, 1000), b"P0300 03E8\r")
        self.assertEqual(p.encode_get(p.CMD_STATE), b"J0700\r")
        self.assertEqual(p.encode_set_raw(p.CMD_STATE, p.STATE_START), b"P0700 0008\r")
        with self.assertRaises(ValueError):
            p.encode_set(p.CMD_CURRENT, 0x10000)

    def test_parse(self):
        self.assertEqual(p.parse_reply("K0300 03E8", p.CMD_CURRENT), 1000)
        for bad in ("", "E0001", "K0000 0000", "K0100 0010", "K0300", "K0300 ZZZZ"):
            with self.subTest(bad=bad), self.assertRaises(p.ProtocolError):
                p.parse_reply(bad, p.CMD_CURRENT)

    def test_reply_matching_skips_stale_echo(self):
        self.assertTrue(p.is_reply_for("K0300 03E8", "0300"))
        self.assertTrue(p.is_reply_for("E0002", "0300"))
        self.assertFalse(p.is_reply_for("K0100 0064", "0300"))

    def test_units(self):
        self.assertEqual(p.amps_to_reg(10.5), 1050)
        self.assertEqual(p.hz_to_reg(50), 500)
        self.assertEqual(p.ms_to_reg(100), 1000)
        self.assertEqual(p.reg_to_tenths(253), 25.3)

    def test_bits(self):
        st = p.decode_state(p.BIT_POWERED | p.BIT_STARTED | p.BIT_ENABLE_INT)
        self.assertTrue(st.powered and st.started and st.enable_internal)
        self.assertFalse(st.current_internal)
        lock = p.decode_lock(p.LOCK_INTERLOCK | p.LOCK_OVERHEAT)
        self.assertEqual(lock.active(), ["interlock", "overheat"])
        self.assertEqual(p.decode_lock(0).active(), [])


class DriverTest(unittest.TestCase):
    def setUp(self):
        self.port = FakeSf6100Port(current_max_a=12.0)
        self.driver = Sf6100Driver(self.port, settle_s=0)

    def test_open_sets_internal_control_and_stops(self):
        self.port.started = True
        self.assertEqual(self.driver.open(), DEVICE_ID)
        self.assertFalse(self.port.started)
        self.assertTrue(self.port.enable_internal and self.port.current_internal)
        self.assertEqual(self.port.regs[p.CMD_PROTOCOL_EXT], int(p.PROTOCOL_EXT_SILENT, 16))

    def test_configure_writes_and_verifies(self):
        self.driver.open()
        self.driver.configure(2.5, 20.0, 15.0)
        self.assertEqual(self.port.regs[p.CMD_CURRENT], 250)
        self.assertEqual(self.port.regs[p.CMD_FREQUENCY], 200)
        self.assertEqual(self.port.regs[p.CMD_DURATION], 150)
        with self.assertRaises(ValueError):
            self.driver.configure(30.0, 20.0, 15.0)
        # Au-delà du potentiomètre : le driver ignore l'écriture, la relecture
        # le révèle.
        with self.assertRaises(LaserLinkError):
            self.driver.configure(13.0, 20.0, 15.0)

    def test_emit_and_status(self):
        self.driver.open()
        self.driver.emit_on()
        self.assertTrue(self.driver.read_status().state.started)
        self.driver.emit_off()
        self.assertFalse(self.driver.read_status().state.started)
        self.assertEqual(self.driver.current_limit_a(), 12.0)

    def test_lock_blocks_emission(self):
        self.driver.open()
        self.port.inject_fault("interlock")
        self.driver.emit_on()
        status = self.driver.read_status()
        self.assertFalse(status.state.started)
        self.assertEqual(status.lock.active(), ["interlock"])

    def test_link_loss_raises(self):
        self.driver.open()
        self.port.inject_fault("link")
        with self.assertRaises(LaserLinkError):
            self.driver.read_status()
        with self.assertRaises(LaserLinkError):
            self.driver.emit_on()

    def test_close_stops_emission(self):
        self.driver.open()
        self.driver.emit_on()
        self.driver.close()
        self.assertFalse(self.port.started)
        self.assertFalse(self.port.is_open)


if __name__ == "__main__":
    unittest.main()

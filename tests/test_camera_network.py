"""Choix de l'adaptateur des caméras : lecture/écriture du fichier partagé.

camera_utils/camera_network.conf est lu par setup_camera_network.sh ET par la
console : la réécriture ne doit toucher QUE l'interface, jamais l'adresse fixe
d'une caméra, ni les commentaires.
"""
import os
import shutil
import tempfile
import unittest

from cameras import camera_network


class CameraNetworkConfTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, "camera_network.conf")
        shutil.copy(camera_network.CONF_PATH, self.path)

    def tearDown(self):
        shutil.rmtree(self.dir)

    def test_versioned_file_parses(self):
        entries = camera_network.read_conf(self.path)
        self.assertEqual(set(entries), {"rgb", "tof"})
        self.assertEqual(entries["rgb"]["address"], "192.168.0.100/24")
        self.assertEqual(entries["tof"]["address"], "169.254.224.10/24")

    def test_write_keeps_addresses_and_comments(self):
        with open(self.path, encoding="utf-8") as f:
            before = f.read()
        camera_network.write_conf({"rgb": "enxNEW"}, self.path)
        entries = camera_network.read_conf(self.path)
        self.assertEqual(entries["rgb"]["iface"], "enxNEW")
        self.assertEqual(entries["rgb"]["address"], "192.168.0.100/24")
        self.assertEqual(entries["rgb"]["mtu"], 9000)
        with open(self.path, encoding="utf-8") as f:
            after = f.read()
        comments = lambda text: [l for l in text.splitlines() if l.startswith("#")]
        self.assertEqual(comments(before), comments(after))

    def test_assign_swaps_when_taken_by_other_camera(self):
        entries = camera_network.read_conf(self.path)
        new = camera_network.assign(entries, "rgb", entries["tof"]["iface"])
        self.assertEqual(new, {"rgb": entries["tof"]["iface"], "tof": entries["rgb"]["iface"]})

    def test_assign_free_interface_leaves_other(self):
        entries = camera_network.read_conf(self.path)
        new = camera_network.assign(entries, "tof", "enxFREE")
        self.assertEqual(new, {"rgb": entries["rgb"]["iface"], "tof": "enxFREE"})

    def test_unknown_camera_refused(self):
        with self.assertRaises(camera_network.NetworkError):
            camera_network.assign(camera_network.read_conf(self.path), "lan", "enP8p1s0")


if __name__ == "__main__":
    unittest.main()

import json
import os
import stat
import tempfile
import threading
import time
import unittest
import zipfile

import numpy as np

import record_session
from record_replay import sensor_recording as sr
from record_replay import recording_library
from record_replay.recording_library import LibraryError, RecordingLibrary
from record_replay.publisher_recording_control import PublisherRecordingControl


class _RGB:
    width, height, fps = 8, 6, 20
    def __init__(self): self.seq = 0
    def read(self):
        self.seq += 1
        return True, np.full((self.height, self.width, 3), self.seq % 255, np.uint8)
    def describe(self): return {"device": {"model": "test-rgb", "serial": "rgb-1"}, "nodes": {}}


class _Depth:
    intrinsics = {"width": 4, "height": 3, "scale_mm": 1.0, "invalid_raw": 0,
                  "fx": 4.0, "cx": 1.5, "cy": 1.0, "model": "test-tof", "serial": "tof-1"}
    def __init__(self): self.seq = 0
    def read_range(self):
        self.seq += 1
        return self.seq, np.full((3, 4), 1000 + self.seq, np.uint16), time.time() * 1000.0
    def describe(self): return {"device": {"model": "test-tof", "serial": "tof-1"}, "nodes": {}}


def _make_session(root, name="session-a"):
    path = os.path.join(root, name)
    record_session.record({"rgb": _RGB(), "depth": _Depth()}, path,
                          seconds=0.12, poll_hz=40, rgb_codec="raw", preview=False)
    manifest_path = os.path.join(path, sr.MANIFEST_NAME)
    with open(manifest_path, encoding="utf-8") as handle:
        manifest = json.load(handle)
    for key in ("calibration", "fusion_metadata"):
        item = manifest.pop(key, None)
        if item and item.get("file"):
            try: os.unlink(os.path.join(path, item["file"]))
            except FileNotFoundError: pass
    with open(manifest_path, "w", encoding="utf-8") as handle:
        json.dump(manifest, handle)
    return path


class RecordingLibraryTests(unittest.TestCase):
    def test_stop_event_finalizes_without_interrupted_flag(self):
        with tempfile.TemporaryDirectory() as root:
            stop = threading.Event(); stop.set()
            manifest = record_session.record(
                {"rgb": _RGB(), "depth": _Depth()}, os.path.join(root, "stopped"),
                seconds=30, poll_hz=40, rgb_codec="raw", stop_event=stop)
            self.assertFalse(manifest["interrupted"])
            self.assertTrue(os.path.isfile(os.path.join(root, "stopped", sr.MANIFEST_NAME)))

    def test_list_rename_export_and_delete(self):
        with tempfile.TemporaryDirectory() as root:
            _make_session(root)
            library = RecordingLibrary(root)
            self.assertEqual(["session-a"], [row["id"] for row in library.list()])
            self.assertEqual("nouvelle note", library.rename("session-a", "nouvelle note")["note"])
            archive = library.export("session-a")
            self.assertTrue(archive.is_file())
            with zipfile.ZipFile(archive) as zf:
                self.assertIn("session-a/session.json", zf.namelist())
            library.delete("session-a")
            self.assertEqual([], library.list())

    def test_import_rejects_path_traversal(self):
        with tempfile.TemporaryDirectory() as root:
            archive = os.path.join(root, "bad.zip")
            with zipfile.ZipFile(archive, "w") as zf:
                zf.writestr("../session.json", json.dumps({"format": sr.FORMAT_ID}))
            library = RecordingLibrary(os.path.join(root, "library"))
            with self.assertRaises(LibraryError):
                library.import_zip(archive)
            self.assertFalse(os.path.exists(os.path.join(root, "session.json")))

    def test_export_import_round_trip(self):
        with tempfile.TemporaryDirectory() as root:
            source_root = os.path.join(root, "source")
            target_root = os.path.join(root, "target")
            os.makedirs(source_root)
            _make_session(source_root)
            source = RecordingLibrary(source_root)
            archive = source.export("session-a")
            imported = RecordingLibrary(target_root).import_zip(archive)
            self.assertEqual(["depth", "rgb"], imported["sensors"])
            self.assertTrue(imported["replayable"])
            with open(os.path.join(source_root, "session-a", "depth.u16"), "rb") as left:
                with open(os.path.join(target_root, imported["id"], "depth.u16"), "rb") as right:
                    self.assertEqual(left.read(), right.read())

    def test_identifier_cannot_escape_root(self):
        with tempfile.TemporaryDirectory() as root:
            library = RecordingLibrary(root)
            with self.assertRaises(LibraryError):
                library.get("../outside")

    def test_missing_storage_is_reported_not_raised(self):
        """Un montage injoignable est un ÉTAT : le serveur doit rester debout."""
        with tempfile.TemporaryDirectory() as root:
            # Un FICHIER en guise de racine : `mkdir` échoue comme le ferait un
            # partage réseau absent, sans dépendre d'un montage réel.
            blocker = os.path.join(root, "pas-un-repertoire")
            with open(blocker, "w", encoding="utf-8") as handle:
                handle.write("x")
            library = RecordingLibrary(os.path.join(blocker, "recordings"))
            self.assertEqual("unavailable", library.storage()["kind"])
            self.assertEqual([], library.list())


class ImportGuardTests(unittest.TestCase):
    """Les branches de `_safe_members` : chacune est une attaque distincte."""

    def _library(self, root):
        return RecordingLibrary(os.path.join(root, "library"))

    def _reject(self, build, root):
        archive = os.path.join(root, "bad.zip")
        with zipfile.ZipFile(archive, "w") as zf:
            build(zf)
        with self.assertRaises(LibraryError):
            self._library(root).import_zip(archive)

    def test_absolute_paths_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            self._reject(lambda zf: zf.writestr("/etc/passwd", "x"), root)

    def test_symlink_members_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            def build(zf):
                info = zipfile.ZipInfo("session/lien")
                info.external_attr = (stat.S_IFLNK | 0o777) << 16
                zf.writestr(info, "/etc/passwd")
                zf.writestr("session/session.json", "{}")
            self._reject(build, root)

    def test_duplicate_names_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            def build(zf):
                zf.writestr("session/session.json", "{}")
                zf.writestr("session/session.json", "{}")
            self._reject(build, root)

    def test_several_roots_are_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            def build(zf):
                zf.writestr("session-a/session.json", "{}")
                zf.writestr("session-b/session.json", "{}")
            self._reject(build, root)

    def test_declared_size_is_capped(self):
        with tempfile.TemporaryDirectory() as root:
            original = recording_library.MAX_IMPORT_BYTES
            recording_library.MAX_IMPORT_BYTES = 16
            self.addCleanup(setattr, recording_library, "MAX_IMPORT_BYTES", original)
            self._reject(lambda zf: zf.writestr("session/big.bin", b"x" * 4096), root)

    def test_a_foreign_format_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            def build(zf):
                zf.writestr("session/session.json", json.dumps({"format": "autre-chose/9"}))
            self._reject(build, root)


class ExportCacheTests(unittest.TestCase):
    def test_cache_is_bounded_and_reuses_the_archive(self):
        """Sans éviction, le cache doublait l'empreinte disque de tout ce qui
        avait été téléchargé une fois, sans plafond ni TTL."""
        with tempfile.TemporaryDirectory() as root:
            for name in ("session-a", "session-b", "session-c"):
                _make_session(root, name)
            library = RecordingLibrary(root)
            original = recording_library.EXPORT_CACHE_KEEP
            recording_library.EXPORT_CACHE_KEEP = 2
            self.addCleanup(setattr, recording_library, "EXPORT_CACHE_KEEP", original)

            first = library.export("session-a")
            self.assertEqual(first, library.export("session-a"), "archive réutilisée")
            time.sleep(0.01)
            library.export("session-b")
            time.sleep(0.01)
            library.export("session-c")
            archives = list(library.exports.glob("*.zip"))
            self.assertEqual(2, len(archives), "la plus ancienne doit être évincée")
            self.assertFalse(first.exists())

    def test_invalidation_handles_glob_metacharacters(self):
        with tempfile.TemporaryDirectory() as root:
            library = RecordingLibrary(root)
            library._ensure()
            (library.exports / "sess[a]-deadbeef.zip").write_bytes(b"x")
            library._invalidate_export("sess[a]")
            self.assertEqual([], list(library.exports.glob("*.zip")))


class PublisherModeTests(unittest.TestCase):
    """L'arbitrage `(backend, session)` des deux publishers.

    Régression gardée : `direct` signifie « reviens à ton backend de
    DÉMARRAGE », pas « ouvre une caméra ». Quand ce backend de démarrage est
    lui-même un rejeu — toute la pile `start_replay.ps1` sur un poste sans
    matériel — l'ancien test sur la seule action prenait ce rejeu pour un rejeu
    commandé : le pipeline se démontait et se remontait en boucle, sans jamais
    émettre une frame.
    """

    def test_boot_replay_is_stable_under_the_standing_direct_command(self):
        import depth_publisher
        import mediamtx_publisher
        direct = {"seq": 0, "action": "direct", "session": None}
        for module, backend_name, boot in ((depth_publisher, "DEPTH_BACKEND", "recording"),
                                           (mediamtx_publisher, "CAMERA_BACKEND", "replay")):
            with self.subTest(module=module.__name__):
                original = getattr(module, backend_name)
                setattr(module, backend_name, boot)
                self.addCleanup(setattr, module, backend_name, original)
                current = module._desired(direct)
                self.assertEqual((boot, None), current)
                # Le pipeline ne doit PAS être considéré comme périmé.
                self.assertEqual(current, module._desired(direct))

    def test_commanded_replay_differs_from_boot_replay(self):
        import depth_publisher
        replay = {"seq": 1, "action": "replay", "session": "session-a"}
        original = depth_publisher.DEPTH_BACKEND
        depth_publisher.DEPTH_BACKEND = "recording"
        self.addCleanup(setattr, depth_publisher, "DEPTH_BACKEND", original)
        self.assertEqual(("recording", "session-a"), depth_publisher._desired(replay))
        self.assertNotEqual(depth_publisher._desired(replay),
                            depth_publisher._desired({"action": "direct"}))

    def test_returning_to_direct_restores_the_boot_backend(self):
        import mediamtx_publisher
        original = mediamtx_publisher.CAMERA_BACKEND
        mediamtx_publisher.CAMERA_BACKEND = "basler"
        self.addCleanup(setattr, mediamtx_publisher, "CAMERA_BACKEND", original)
        self.assertEqual(("replay", "session-a"),
                         mediamtx_publisher._desired({"action": "replay", "session": "session-a"}))
        self.assertEqual(("basler", None),
                         mediamtx_publisher._desired({"action": "direct"}))


class _Slot:
    def __init__(self): self.messages = []
    def publish(self, message): self.messages.append(message)


class PublisherControlTests(unittest.TestCase):
    def test_command_is_versioned_and_ack_carries_role(self):
        slot = _Slot()
        control = PublisherRecordingControl(slot, "recording_depth", "blaze")
        control.on_message({"recording_command": {
            "seq": 4, "action": "replay", "session": "/recordings/a", "anchorMs": 123,
        }})
        self.assertEqual("replay", control.command()["action"])
        control.ack("replay", mode="recording", session="/recordings/a")
        self.assertEqual(4, slot.messages[-1]["seq"])
        self.assertEqual("recording_depth", slot.messages[-1]["role"])


if __name__ == "__main__":
    unittest.main()

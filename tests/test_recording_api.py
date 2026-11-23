"""L'API HTTP des enregistrements, contre un vrai serveur aiohttp.

Ce qui est exercé ici est le CONTRÔLE D'ACCÈS et l'EXCLUSION MUTUELLE, pas le
format des enregistrements (vérifié dans `test_sensor_recording.py`) ni la
bibliothèque elle-même (`test_recording_library.py`) :

  * aucun point d'entrée mutant, ni l'export, ne doit répondre sans le jeton
    administrateur — l'export sort des sessions complètes de la machine ;
  * deux opérations concurrentes doivent se solder par un 409, jamais par une
    requête qui attend la fin de la première puis lance une seconde capture ;
  * un spectateur non authentifié ne doit pas apprendre le chemin disque du
    serveur.

Le même motif que `CalibProtocolTests` : les globales de `server.py` sont un
état de module, donc chaque test les remet à zéro.
"""
import asyncio
import json
import os
import tempfile
import unittest

from record_replay import recording_library


TOKEN = "jeton-de-test-tres-long"
AUTH = {"Authorization": "Bearer " + TOKEN}


class RecordingApiTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from aiohttp import web
        from aiohttp.test_utils import TestClient, TestServer
        import server

        self.server = server
        self._tmp = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.addCleanup(self._tmp.cleanup)

        server.RECORDING_ADMIN_TOKEN = TOKEN
        server.recording_library = recording_library.RecordingLibrary(self._tmp.name)
        server.recording_viewers.clear()
        server.recording_publishers.clear()
        server.recording_export_tickets.clear()
        server.recording_operation_lock = server._OperationGuard()
        server.recording_state.update({
            "operation": "idle", "progress": None, "error": None,
            "activeReplay": None, "source": "direct",
        })
        server.calib_session = None

        app = web.Application()
        app.router.add_get("/api/recordings", server.api_recordings)
        app.router.add_post("/api/recordings/start", server.api_recording_start)
        app.router.add_post("/api/recordings/stop", server.api_recording_stop)
        app.router.add_post("/api/recordings/direct", server.api_recording_direct)
        app.router.add_post("/api/recordings/import", server.api_recording_import)
        app.router.add_get("/api/recordings/download/{ticket}", server.api_recording_download)
        app.router.add_get("/api/recordings/{session_id}", server.api_recording_detail)
        app.router.add_patch("/api/recordings/{session_id}", server.api_recording_rename)
        app.router.add_post("/api/recordings/{session_id}/verify", server.api_recording_verify)
        app.router.add_post("/api/recordings/{session_id}/replay", server.api_recording_replay)
        app.router.add_post("/api/recordings/{session_id}/export", server.api_recording_export)
        app.router.add_delete("/api/recordings/{session_id}", server.api_recording_delete)
        self.client = TestClient(TestServer(app))
        await self.client.start_server()
        self.addAsyncCleanup(self.client.close)

    # --- contrôle d'accès ----------------------------------------------------

    async def test_every_mutating_route_requires_the_admin_token(self):
        """L'export est dans la liste À DESSEIN : il sort les données brutes."""
        routes = [
            ("post", "/api/recordings/start"),
            ("post", "/api/recordings/stop"),
            ("post", "/api/recordings/direct"),
            ("post", "/api/recordings/import"),
            ("patch", "/api/recordings/whatever"),
            ("post", "/api/recordings/whatever/verify"),
            ("post", "/api/recordings/whatever/replay"),
            ("post", "/api/recordings/whatever/export"),
            ("delete", "/api/recordings/whatever"),
        ]
        for method, url in routes:
            with self.subTest(route=url, method=method):
                response = await getattr(self.client, method)(url, data="{}")
                self.assertEqual(401, response.status)
                self.assertEqual("invalid_recording_admin_token",
                                 (await response.json())["error"])

    async def test_wrong_token_is_rejected(self):
        response = await self.client.post(
            "/api/recordings/start", data="{}",
            headers={"Authorization": "Bearer mauvais-jeton"})
        self.assertEqual(401, response.status)

    async def test_service_unavailable_when_no_token_is_configured(self):
        self.server.RECORDING_ADMIN_TOKEN = ""
        response = await self.client.post("/api/recordings/start", data="{}")
        self.assertEqual(503, response.status)
        self.assertEqual("recording_admin_not_configured", (await response.json())["error"])

    async def test_storage_path_is_hidden_from_unauthenticated_viewers(self):
        anonymous = await (await self.client.get("/api/recordings")).json()
        self.assertNotIn("path", anonymous["storage"])
        admin = await (await self.client.get("/api/recordings", headers=AUTH)).json()
        self.assertIn("path", admin["storage"])

    async def test_download_ticket_must_exist(self):
        response = await self.client.get("/api/recordings/download/inconnu")
        self.assertEqual(404, response.status)

    # --- exclusion mutuelle ---------------------------------------------------

    async def test_concurrent_start_returns_conflict_instead_of_queueing(self):
        """Le piège corrigé : lire le corps AVANT de prendre le verrou.

        Avec un `await` entre le test de disponibilité et la prise, les deux
        requêtes passaient, la seconde attendait la fin de la première puis
        lançait une DEUXIÈME capture.
        """
        self.server.recording_publishers.update({
            "recording_color": {"bootMode": "basler", "state": "direct"},
            "recording_depth": {"bootMode": "blaze", "state": "direct"},
        })
        captured = []

        async def fake_capture(seconds, note):
            captured.append(seconds)
            try:
                await asyncio.sleep(0.5)
            finally:
                self.server.recording_operation_lock.release()

        self.server._capture_job = fake_capture
        body = json.dumps({"durationSeconds": 15})
        first, second = await asyncio.gather(
            self.client.post("/api/recordings/start", data=body, headers=AUTH),
            self.client.post("/api/recordings/start", data=body, headers=AUTH))
        statuses = sorted([first.status, second.status])
        self.assertEqual([202, 409], statuses)
        self.assertEqual(1, len(captured), "une seule capture doit démarrer")
        busy = second if second.status == 409 else first
        self.assertEqual("recording_operation_busy", (await busy.json())["error"])

    async def test_capture_refused_without_real_publishers(self):
        response = await self.client.post(
            "/api/recordings/start", data=json.dumps({"durationSeconds": 15}), headers=AUTH)
        self.assertEqual(409, response.status)
        self.assertEqual("real_publishers_unavailable", (await response.json())["error"])

    async def test_capture_refused_while_replaying(self):
        self.server.recording_publishers.update({
            "recording_color": {"bootMode": "basler", "state": "replay"},
            "recording_depth": {"bootMode": "blaze", "state": "replay"},
        })
        self.server.recording_state["source"] = "replay"
        response = await self.client.post(
            "/api/recordings/start", data=json.dumps({"durationSeconds": 15}), headers=AUTH)
        self.assertEqual(409, response.status)
        self.assertEqual("replay_active", (await response.json())["error"])

    # --- validation des entrées -----------------------------------------------

    async def test_duration_is_bounded(self):
        for value in (0, -5, 31, 3600):
            with self.subTest(seconds=value):
                response = await self.client.post(
                    "/api/recordings/start",
                    data=json.dumps({"durationSeconds": value}), headers=AUTH)
                self.assertEqual(400, response.status)
                self.assertEqual("duration_out_of_range", (await response.json())["error"])

    async def test_delete_requires_matching_confirmation(self):
        response = await self.client.delete(
            "/api/recordings/session-a", data=json.dumps({"confirm": "autre-chose"}),
            headers=AUTH)
        self.assertEqual(400, response.status)
        self.assertEqual("confirmation_mismatch", (await response.json())["error"])

    async def test_delete_refuses_the_session_being_replayed(self):
        self.server.recording_state["activeReplay"] = "session-a"
        response = await self.client.delete(
            "/api/recordings/session-a", data=json.dumps({"confirm": "session-a"}),
            headers=AUTH)
        self.assertEqual(409, response.status)
        self.assertEqual("session_is_active", (await response.json())["error"])

    async def test_stop_without_active_recording(self):
        response = await self.client.post("/api/recordings/stop", data="{}", headers=AUTH)
        self.assertEqual(409, response.status)
        self.assertEqual("no_active_recording", (await response.json())["error"])

    async def test_unknown_session_is_a_client_error(self):
        response = await self.client.get("/api/recordings/inconnue")
        self.assertEqual(400, response.status)

    async def test_listing_survives_unavailable_storage(self):
        """Une panne de montage est un ÉTAT affichable, pas un 500."""
        self.server.recording_library = recording_library.RecordingLibrary(
            os.path.join(self._tmp.name, "absent", "\0invalide"))
        response = await self.client.get("/api/recordings")
        self.assertEqual(200, response.status)
        body = await response.json()
        self.assertEqual([], body["sessions"])
        self.assertFalse(body["captureAvailable"])
        self.assertEqual("storage_unavailable", body["captureUnavailableReason"])


class RecordingCommandTests(unittest.IsolatedAsyncioTestCase):
    """L'automate qui bascule les deux publishers."""

    async def asyncSetUp(self):
        import server
        self.server = server
        server.recording_publishers.clear()
        server.recording_viewers.clear()
        server.recording_command = {"seq": 0, "action": "direct",
                                    "session": None, "anchorMs": None}

    def _publishers(self):
        self.server.recording_publishers.update({
            "recording_color": {"bootMode": "basler", "state": "direct"},
            "recording_depth": {"bootMode": "blaze", "state": "direct"},
        })

    async def _ack_soon(self, state, delay=0.05):
        await asyncio.sleep(delay)
        seq = self.server.recording_command["seq"]
        for entry in self.server.recording_publishers.values():
            entry.update({"state": state, "seq": seq})

    async def test_transition_completes_when_both_publishers_ack(self):
        self._publishers()
        asyncio.ensure_future(self._ack_soon("suspended"))
        await self.server._command_recording_publishers("suspend", timeout=2.0)
        self.assertEqual("suspend", self.server.recording_command["action"])

    async def test_transition_times_out_if_one_publisher_stays_behind(self):
        self._publishers()

        async def only_one():
            await asyncio.sleep(0.05)
            seq = self.server.recording_command["seq"]
            self.server.recording_publishers["recording_color"].update(
                {"state": "suspended", "seq": seq})

        asyncio.ensure_future(only_one())
        with self.assertRaises(RuntimeError):
            await self.server._command_recording_publishers("suspend", timeout=0.4)

    async def test_stale_error_does_not_condemn_the_next_command(self):
        """Le bug corrigé : une erreur d'une commande ANTÉRIEURE faisait
        échouer d'emblée le retour au direct, alors que le publisher se
        rétablit tout seul."""
        self._publishers()
        self.server.recording_publishers["recording_depth"].update(
            {"error": "pipeline profondeur indisponible", "seq": 0, "state": "error"})
        asyncio.ensure_future(self._ack_soon("direct"))
        await self.server._command_recording_publishers("direct", timeout=2.0)

    async def test_error_for_the_current_command_is_reported(self):
        self._publishers()

        async def fail():
            await asyncio.sleep(0.05)
            seq = self.server.recording_command["seq"]
            self.server.recording_publishers["recording_depth"].update(
                {"state": "error", "seq": seq, "error": "caméra absente"})

        asyncio.ensure_future(fail())
        with self.assertRaisesRegex(RuntimeError, "caméra absente"):
            await self.server._command_recording_publishers("suspend", timeout=2.0)

    async def test_missing_publishers_is_refused_immediately(self):
        with self.assertRaises(RuntimeError):
            await self.server._command_recording_publishers("suspend", timeout=5.0)

    async def test_replay_command_carries_the_identifier_not_a_disk_path(self):
        """Le broadcast gimbal part AUSSI vers les navigateurs : le chemin
        disque du serveur n'a rien à y faire."""
        self._publishers()
        asyncio.ensure_future(self._ack_soon("replay"))
        await self.server._command_recording_publishers("replay", "session-a", timeout=2.0)
        self.assertEqual("session-a", self.server.recording_command["session"])
        self.assertNotIn(os.sep, str(self.server.recording_command["session"]))


if __name__ == "__main__":
    unittest.main()

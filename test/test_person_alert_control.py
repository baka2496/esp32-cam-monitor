"""Tests for tools/person_alert_control.py (Hermes on/off switch for person alerts)."""
from __future__ import annotations

import http.client
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import person_alert_control as pac  # noqa: E402


def call(control: pac.AlertControl, method: str, params: dict | None = None, rid: int = 1) -> dict:
    return pac.handle_rpc(control, {"jsonrpc": "2.0", "id": rid, "method": method, "params": params or {}})


class TestSwitch(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.state = Path(self.tmp.name) / "person_alerts.json"

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_default_on_and_switch_survives_restart(self) -> None:
        control = pac.AlertControl(self.state)
        self.assertTrue(control.enabled)
        reply = call(control, "tools/call", {"name": "person_alerts_set", "arguments": {"enabled": False, "cooldown_sec": 60}})
        self.assertFalse(reply["result"]["isError"])
        self.assertIn("人物通知：關閉", reply["result"]["content"][0]["text"])
        restarted = pac.AlertControl(self.state)
        self.assertFalse(restarted.enabled)
        self.assertEqual(restarted.cooldown_sec, 60)
        call(restarted, "tools/call", {"name": "person_alerts_set", "arguments": {"enabled": True}})
        self.assertTrue(pac.AlertControl(self.state).enabled)

    def test_corrupt_state_file_falls_back_to_on(self) -> None:
        self.state.write_text("{not json", encoding="utf-8")
        self.assertTrue(pac.AlertControl(self.state).enabled)
        self.state.write_text(json.dumps({"enabled": "no", "cooldown_sec": -5}), encoding="utf-8")
        control = pac.AlertControl(self.state, default_cooldown=30)
        self.assertTrue(control.enabled)
        self.assertEqual(control.cooldown_sec, 30)

    def test_mcp_handshake_and_tools(self) -> None:
        control = pac.AlertControl(self.state)
        init = call(control, "initialize", {"protocolVersion": "2025-03-26"})["result"]
        self.assertEqual(init["protocolVersion"], "2025-03-26")
        self.assertIn("tools", init["capabilities"])
        self.assertEqual(call(control, "initialize", {"protocolVersion": "1999-01-01"})["result"]["protocolVersion"], "2025-06-18")
        self.assertIsNone(pac.handle_rpc(control, {"jsonrpc": "2.0", "method": "notifications/initialized"}))
        names = [t["name"] for t in call(control, "tools/list")["result"]["tools"]]
        self.assertEqual(names, ["person_alerts_set", "person_alerts_status"])
        status = call(control, "tools/call", {"name": "person_alerts_status", "arguments": {}})["result"]
        self.assertEqual(status["structuredContent"]["enabled"], True)

    def test_invalid_arguments_rejected_without_changing_switch(self) -> None:
        control = pac.AlertControl(self.state)
        for args in ({}, {"enabled": "false"}, {"enabled": 0}, {"enabled": False, "x": 1},
                     {"enabled": False, "cooldown_sec": -1}, {"enabled": False, "cooldown_sec": 3601},
                     {"enabled": False, "cooldown_sec": True}, {"enabled": False, "cooldown_sec": 1.5}):
            reply = call(control, "tools/call", {"name": "person_alerts_set", "arguments": args})
            self.assertEqual(reply["error"]["code"], -32602, args)
        self.assertTrue(control.enabled)
        self.assertFalse(self.state.exists())
        self.assertEqual(call(control, "tools/call", {"name": "nope", "arguments": {}})["error"]["code"], -32602)
        self.assertEqual(call(control, "resources/list")["error"]["code"], -32601)
        self.assertEqual(pac.handle_rpc(control, {"id": 1})["error"]["code"], -32600)


class TestHttp(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.tmp = tempfile.TemporaryDirectory()
        cls.control = pac.AlertControl(Path(cls.tmp.name) / "s.json")
        cls.server = pac.start_server(cls.control, 0)
        cls.port = cls.server.server_address[1]

    @classmethod
    def tearDownClass(cls) -> None:
        cls.server.shutdown()
        cls.tmp.cleanup()

    def post(self, body: object, headers: dict | None = None, path: str = "/mcp") -> tuple[int, bytes]:
        conn = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        data = body if isinstance(body, bytes) else json.dumps(body).encode()
        hdrs = {"Content-Type": "application/json", "Accept": "application/json, text/event-stream"}
        hdrs.update(headers or {})
        conn.request("POST", path, data, hdrs)
        resp = conn.getresponse()
        return resp.status, resp.read()

    def test_switch_over_http(self) -> None:
        code, body = self.post({"jsonrpc": "2.0", "id": 7, "method": "tools/call",
                                "params": {"name": "person_alerts_set", "arguments": {"enabled": False}}})
        self.assertEqual(code, 200)
        self.assertEqual(json.loads(body)["result"]["structuredContent"]["enabled"], False)
        self.assertFalse(self.control.enabled)
        self.post({"jsonrpc": "2.0", "id": 8, "method": "tools/call",
                   "params": {"name": "person_alerts_set", "arguments": {"enabled": True}}})
        self.assertTrue(self.control.enabled)
        self.assertEqual(self.post({"jsonrpc": "2.0", "method": "notifications/initialized"})[0], 202)

    def test_browser_and_foreign_requests_refused(self) -> None:
        set_off = {"jsonrpc": "2.0", "id": 1, "method": "tools/call",
                   "params": {"name": "person_alerts_set", "arguments": {"enabled": False}}}
        self.assertEqual(self.post(set_off, {"Content-Type": "text/plain"})[0], 415)
        self.assertEqual(self.post(set_off, {"Origin": "https://evil.example"})[0], 403)
        self.assertEqual(self.post(set_off, {"Host": "evil.example:8183"})[0], 403)
        self.assertEqual(self.post(set_off, path="/other")[0], 404)
        self.assertEqual(self.post(b"x" * 9000)[0], 413)
        self.assertEqual(self.post(b"{bad")[0], 400)
        self.assertTrue(self.control.enabled, "refused requests must not flip the switch")
        self.assertEqual(self.post(set_off, {"Origin": "http://localhost:3000"})[0], 200)
        self.assertFalse(self.control.enabled)
        self.control.set(True)


if __name__ == "__main__":
    unittest.main()

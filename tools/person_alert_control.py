"""On/off switch and status for the YOLO person alerts, exposed to Hermes as a tiny MCP server.

Kept free of heavy imports (no torch/cv2) so it is cheap to test. The switch is saved in a
JSON file so it survives restarts; the watcher polls `AlertControl.enabled`.

Security: listens on 127.0.0.1 only, accepts only POST with Content-Type application/json
(browsers cannot send that cross-site without a CORS preflight, which is refused), and only
loopback Host/Origin headers, so a web page cannot flip the switch via DNS rebinding.
"""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
from typing import Any

PROTOCOL_VERSIONS = ("2025-06-18", "2025-03-26", "2024-11-05")
LOOPBACK_HOSTS = ("127.0.0.1", "localhost", "[::1]")
MAX_BODY = 8192

TOOLS = [
    {
        "name": "person_alerts_set",
        "description": (
            "Turn the camera's person alerts on or off. When on, the PC runs YOLOv8n on the live "
            "video and sends a Telegram photo (with a box around the person) about 1-2 seconds after "
            "a person appears; repeated alerts wait for the cooldown. When off, no alerts are sent and "
            "the camera's Wi-Fi is freed unless someone is watching live video. Use this when the user "
            "says things like 開/關人物通知, 有人通知我, 先不要通知."
        ),
        "inputSchema": {
            "type": "object",
            "properties": {
                "enabled": {"type": "boolean", "description": "true = send person alerts, false = stop"},
                "cooldown_sec": {
                    "type": "integer", "minimum": 0, "maximum": 3600,
                    "description": "Optional: minimum seconds between alerts (default 30)",
                },
            },
            "required": ["enabled"],
            "additionalProperties": False,
        },
    },
    {
        "name": "person_alerts_status",
        "description": (
            "Report whether person alerts are on, whether the PC is currently receiving camera video, "
            "the live frame rate, when the last alert was sent and how many were sent since start."
        ),
        "inputSchema": {"type": "object", "properties": {}, "additionalProperties": False},
    },
]


class AlertControl:
    """Thread-safe switch + runtime counters shared by the watcher loop and the MCP server."""

    def __init__(self, state_path: Path, default_cooldown: float = 30.0) -> None:
        self._path = state_path
        self._lock = threading.Lock()
        self._enabled = True
        self._cooldown = float(default_cooldown)
        self.stream_connected = False
        self.frames_seen = 0
        self.fps = 0.0
        self.alerts_sent = 0
        self.last_alert_epoch: float | None = None
        self.last_error: str | None = None
        self._load()

    def _load(self) -> None:
        try:
            data = json.loads(self._path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        if isinstance(data.get("enabled"), bool):
            self._enabled = data["enabled"]
        cooldown = data.get("cooldown_sec")
        if isinstance(cooldown, (int, float)) and not isinstance(cooldown, bool) and 0 <= cooldown <= 3600:
            self._cooldown = float(cooldown)

    def _save(self) -> None:
        self._path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self._path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"enabled": self._enabled, "cooldown_sec": self._cooldown}), encoding="utf-8")
        tmp.replace(self._path)

    @property
    def enabled(self) -> bool:
        with self._lock:
            return self._enabled

    @property
    def cooldown_sec(self) -> float:
        with self._lock:
            return self._cooldown

    def set(self, enabled: bool, cooldown_sec: float | None = None) -> None:
        with self._lock:
            self._enabled = enabled
            if cooldown_sec is not None:
                self._cooldown = float(cooldown_sec)
            self._save()

    def record_alert(self) -> None:
        with self._lock:
            self.alerts_sent += 1
            self.last_alert_epoch = time.time()

    def status(self) -> dict[str, Any]:
        with self._lock:
            last = self.last_alert_epoch
            return {
                "enabled": self._enabled,
                "cooldown_sec": int(self._cooldown),
                "receiving_video": self.stream_connected,
                "video_fps": round(self.fps, 1),
                "alerts_sent_since_start": self.alerts_sent,
                "last_alert": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(last)) if last else None,
                "last_error": self.last_error,
            }


def _status_text(status: dict[str, Any]) -> str:
    lines = [f"人物通知：{'開啟' if status['enabled'] else '關閉'}（冷卻 {status['cooldown_sec']} 秒）"]
    if status["enabled"]:
        lines.append(f"影片接收：{'正常，每秒約 ' + str(status['video_fps']) + ' 張' if status['receiving_video'] else '目前收不到影片'}")
    lines.append(f"上次通知：{status['last_alert'] or '開機後尚未通知'}（共 {status['alerts_sent_since_start']} 則）")
    return "\n".join(lines)


def handle_rpc(control: AlertControl, message: Any) -> dict[str, Any] | None:
    """Handle one JSON-RPC message; None means 'notification, no response'."""
    if not isinstance(message, dict) or message.get("jsonrpc") != "2.0" or not isinstance(message.get("method"), str):
        return {"jsonrpc": "2.0", "id": None, "error": {"code": -32600, "message": "Invalid Request"}}
    if "id" not in message:
        return None
    rid, method, params = message["id"], message["method"], message.get("params") or {}

    def ok(result: dict[str, Any]) -> dict[str, Any]:
        return {"jsonrpc": "2.0", "id": rid, "result": result}

    def err(code: int, text: str) -> dict[str, Any]:
        return {"jsonrpc": "2.0", "id": rid, "error": {"code": code, "message": text}}

    if method == "initialize":
        requested = params.get("protocolVersion") if isinstance(params, dict) else None
        version = requested if requested in PROTOCOL_VERSIONS else PROTOCOL_VERSIONS[0]
        return ok({
            "protocolVersion": version,
            "capabilities": {"tools": {}},
            "serverInfo": {"name": "esp32cam-person-alerts", "version": "1.0.0"},
        })
    if method == "ping":
        return ok({})
    if method == "tools/list":
        return ok({"tools": TOOLS})
    if method != "tools/call":
        return err(-32601, "Method not found")
    if not isinstance(params, dict):
        return err(-32602, "Invalid params")
    name, args = params.get("name"), params.get("arguments") or {}
    if not isinstance(args, dict):
        return err(-32602, "arguments must be an object")
    if name == "person_alerts_status":
        if args:
            return err(-32602, "person_alerts_status takes no arguments")
    elif name == "person_alerts_set":
        enabled, cooldown = args.get("enabled"), args.get("cooldown_sec")
        if set(args) - {"enabled", "cooldown_sec"} or not isinstance(enabled, bool):
            return err(-32602, "enabled (boolean) is required; only cooldown_sec is also allowed")
        if cooldown is not None and (isinstance(cooldown, bool) or not isinstance(cooldown, int) or not 0 <= cooldown <= 3600):
            return err(-32602, "cooldown_sec must be an integer 0..3600")
        control.set(enabled, cooldown)
    else:
        return err(-32602, f"Unknown tool: {name}")
    status = control.status()
    return ok({"content": [{"type": "text", "text": _status_text(status)}], "structuredContent": status, "isError": False})


def _loopback(value: str | None, allow_missing: bool) -> bool:
    if not value:
        return allow_missing
    host = value.split("://", 1)[-1].split("/", 1)[0]
    host = host.rsplit(":", 1)[0] if not host.startswith("[") else host.split("]")[0] + "]"
    return host in LOOPBACK_HOSTS


def make_handler(control: AlertControl):
    class Handler(BaseHTTPRequestHandler):
        server_version = "esp32cam-person-alerts"

        def log_message(self, *args: Any) -> None:  # keep pythonw quiet
            pass

        def _reply(self, code: int, body: dict[str, Any] | None = None) -> None:
            data = json.dumps(body, ensure_ascii=False).encode("utf-8") if body is not None else b""
            self.send_response(code)
            if body is not None:
                self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self) -> None:
            self._reply(405, {"error": "use POST /mcp"})

        do_OPTIONS = do_DELETE = do_PUT = do_GET

        def do_POST(self) -> None:
            if self.path.split("?", 1)[0] != "/mcp":
                return self._reply(404, {"error": "not found"})
            if not _loopback(self.headers.get("Host"), False) or not _loopback(self.headers.get("Origin"), True):
                return self._reply(403, {"error": "local clients only"})
            if not (self.headers.get("Content-Type") or "").lower().startswith("application/json"):
                return self._reply(415, {"error": "Content-Type must be application/json"})
            try:
                length = int(self.headers.get("Content-Length") or "0")
            except ValueError:
                length = -1
            if not 0 < length <= MAX_BODY:
                return self._reply(413, {"error": "body required, max 8192 bytes"})
            try:
                message = json.loads(self.rfile.read(length).decode("utf-8"))
            except (UnicodeDecodeError, ValueError):
                return self._reply(400, {"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "Parse error"}})
            response = handle_rpc(control, message)
            if response is None:
                return self._reply(202)
            self._reply(200, response)

    return Handler


def start_server(control: AlertControl, port: int, host: str = "127.0.0.1") -> ThreadingHTTPServer:
    server = ThreadingHTTPServer((host, port), make_handler(control))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server

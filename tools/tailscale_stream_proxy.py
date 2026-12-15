"""Local stream hub for the ESP32-CAM live view (Tailscale Serve + YOLO watcher + recorder).

The board serves ONE viewer at a time over a weak Wi-Fi link. This hub keeps a single
upstream MJPEG connection to the board and fans every frame out to all local clients:
human viewers (browser through Tailscale Serve), the YOLO person watcher and the loop
recorder. Nobody preempts anybody, person alerts keep working while you watch, and only
one copy of the video crosses the Wi-Fi.

- Binds ONLY to 127.0.0.1 (never public interfaces).
- Checks the stream key from src/config.h locally (401 otherwise); the board never sees
  browser headers (its server rejects large header blocks with 431).
- Serves the viewer page from a copy fetched from the board while it is idle, because the
  board's single-threaded web server cannot answer while it is streaming.
- Slow clients skip frames instead of buffering, so the picture never lags behind.
- Connects upstream only while someone is subscribed; disconnects shortly after the last
  client leaves so the board's Wi-Fi is free for Telegram/MCP.

Usage:
    py tools/tailscale_stream_proxy.py
    tailscale serve --bg --https=8443 http://127.0.0.1:8181
"""
from __future__ import annotations

import argparse
import hmac
import io
from pathlib import Path
import re
import socket
import threading
import time
from urllib.parse import parse_qs, urlsplit

try:
    from PIL import Image
except ImportError:  # pragma: no cover - optional on minimal CI runners
    Image = None

BOUNDARY = b"frame"
MAX_FRAME_BYTES = 512 * 1024
FALLBACK_PAGE = (
    "<!DOCTYPE html><html lang=\"zh-Hant\"><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<meta name=\"referrer\" content=\"no-referrer\"><title>即時影片</title>"
    "<style>body{margin:0;background:#111;color:#eee;font-family:system-ui,sans-serif}"
    "img{display:block;max-width:100%;max-height:85vh;width:auto;height:auto;margin:0 auto;object-fit:contain}</style></head><body>"
    "<img id=\"v\" alt=\"即時影片畫面\"><script>var v=document.getElementById('v');"
    "function go(){v.src='/stream'+location.search+(location.search?'&':'?')+'t='+Date.now();}"
    "v.onerror=function(){setTimeout(go,2000)};go();</script></body></html>"
).encode("utf-8")


def log(message: str) -> None:
    print(f"[{time.strftime('%H:%M:%S')}] {message}", flush=True)


def load_stream_key(config_path: Path) -> str:
    match = re.search(r'#define\s+STREAM_TOKEN\s+"([^"]+)"', config_path.read_text(encoding="utf-8"))
    if not match:
        raise RuntimeError(f"STREAM_TOKEN not found in {config_path}")
    return match.group(1)


def split_jpegs(buffer: bytearray) -> list[bytes]:
    """Remove and return every complete JPEG (SOI..EOI) in buffer; keep the partial tail."""
    frames: list[bytes] = []
    while True:
        start = buffer.find(b"\xff\xd8")
        if start == -1:
            if len(buffer) > MAX_FRAME_BYTES:
                buffer.clear()
            return frames
        end = buffer.find(b"\xff\xd9", start + 2)
        if end == -1:
            if start > 0:
                del buffer[:start]
            if len(buffer) > MAX_FRAME_BYTES:
                buffer.clear()
            return frames
        frames.append(bytes(buffer[start : end + 2]))
        del buffer[: end + 2]


def rotate_jpeg(frame: bytes, degrees_cw: int) -> bytes:
    """Rotate a JPEG clockwise by 0/90/180/270 degrees; pass through unchanged on 0 or error."""
    angle = degrees_cw % 360
    if angle == 0 or Image is None:
        return frame
    transpose_map = {
        90: Image.Transpose.ROTATE_270,
        180: Image.Transpose.ROTATE_180,
        270: Image.Transpose.ROTATE_90,
    }
    op = transpose_map.get(angle)
    if op is None:
        return frame
    try:
        with Image.open(io.BytesIO(frame)) as img:
            out = io.BytesIO()
            img.transpose(op).save(out, format="JPEG", quality=82)
            return out.getvalue()
    except Exception:
        return frame


class StreamHub:
    """One upstream board connection shared by any number of local subscribers."""

    def __init__(self, connect, key: str, idle_close_sec: float = 5.0, retry_sec: float = 1.0, rotate_cw: int = 0) -> None:
        self._connect = connect  # () -> connected socket to the board's stream port
        self._key = key
        self._idle_close_sec = idle_close_sec
        self._retry_sec = retry_sec
        self._rotate_cw = rotate_cw % 360
        self._cond = threading.Condition()
        self._frame: bytes | None = None
        self._seq = 0
        self._subscribers = 0
        self._thread: threading.Thread | None = None
        self.upstream_connections = 0  # for tests / status
        self.page: bytes | None = None

    # ---- subscriber side -------------------------------------------------------------
    def subscribe(self) -> None:
        with self._cond:
            self._subscribers += 1
            if self._thread is None or not self._thread.is_alive():
                self._thread = threading.Thread(target=self._run, daemon=True)
                self._thread.start()

    def unsubscribe(self) -> None:
        with self._cond:
            self._subscribers = max(0, self._subscribers - 1)
            self._cond.notify_all()

    def wait_frame(self, after_seq: int, timeout: float) -> tuple[int, bytes | None]:
        """Newest frame with seq > after_seq (skipping older ones), or (after_seq, None)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq > after_seq, timeout=timeout)
            if self._seq > after_seq:
                return self._seq, self._frame
            return after_seq, None

    @property
    def subscribers(self) -> int:
        with self._cond:
            return self._subscribers

    # ---- upstream side ---------------------------------------------------------------
    def fetch_page(self) -> bool:
        """Copy the viewer page from the board; only possible while the hub is idle."""
        with self._cond:
            if self._thread is not None and self._thread.is_alive():
                return self.page is not None
        try:
            sock = self._connect()
        except OSError:
            return False
        try:
            sock.settimeout(5.0)
            sock.sendall(f"GET /?key={self._key} HTTP/1.1\r\nHost: esp32\r\nConnection: close\r\n\r\n".encode())
            # esp_http_server ignores "Connection: close" and keeps the socket open, so stop
            # once Content-Length bytes have arrived instead of waiting for the board to hang up.
            data = b""
            while True:
                head, sep, body = data.partition(b"\r\n\r\n")
                if sep:
                    length = re.search(rb"(?im)^content-length:\s*(\d+)", head)
                    if length and len(body) >= int(length.group(1)):
                        break
                chunk = sock.recv(16384)
                if not chunk:
                    break
                data += chunk
        except OSError:
            return False
        finally:
            sock.close()
        head, _, body = data.partition(b"\r\n\r\n")
        if not head.startswith(b"HTTP/1.1 200") or b"<html" not in body.lower():
            return False
        page = body.replace("同時只能一個裝置觀看；觀看時暫停人物偵測與定期拍照，關掉這個頁面就會恢復。".encode(),
                            "可多個裝置同時觀看；關掉分頁 15 秒後監視器自動休眠降溫。".encode())
        page = page.replace(
            b"main{max-width:960px;margin:0 auto;padding:12px 16px}",
            b"main{max-width:100%;margin:0 auto;padding:6px 8px}.btns{display:flex;gap:6px}.stage{overflow:auto;max-height:88vh;background:#000;border-radius:6px;-webkit-overflow-scrolling:touch}",
        )
        if self._rotate_cw in (90, 270):
            # Portrait video: fill phone/desktop comfortably without 16:9 cropping.
            page = page.replace(
                b"width:100%;aspect-ratio:16/9;object-fit:cover",
                b"width:100%;max-width:720px;height:auto;margin:0 auto;object-fit:contain",
            )
        page = page.replace(
            b"</head>",
            b'<script src="https://telegram.org/js/telegram-web-app.js"></script></head>',
        )
        page = page.replace(
            '<button id="r" type="button">🔄 重新連線</button>'.encode(),
            '<div class="btns"><button id="z" type="button">🔍 1x</button><button id="o" type="button">↗ 大視窗</button><button id="r" type="button">🔄 重連</button></div>'.encode(),
        )
        page = page.replace(
            '<img id="v" alt="即時影片畫面">'.encode(),
            '<div class="stage" id="st"><img id="v" alt="即時影片畫面"></div>'.encode(),
        )
        page = page.replace(
            b"r.onclick=go;",
            (
                b"var zs=[1,1.5,2,3],zb=document.getElementById('z'),st=document.getElementById('st');"
                b"var zi=Math.max(0,zs.indexOf(parseFloat(localStorage.getItem('esp32cam_zoom')||'1')));"
                b"function az(){var z=zs[zi];zb.textContent='\xf0\x9f\x94\x8d '+z+'x';"
                b"v.style.width=(z*100)+'%';v.style.maxWidth=z>1?'none':'720px';"
                b"if(z>1){st.scrollLeft=(st.scrollWidth-st.clientWidth)/2;st.scrollTop=(st.scrollHeight-st.clientHeight)/3;}}"
                b"zb.onclick=function(){zi=(zi+1)%zs.length;localStorage.setItem('esp32cam_zoom',String(zs[zi]));az();};"
                b"var tg=window.Telegram&&window.Telegram.WebApp;"
                b"if(tg){try{tg.ready();tg.expand();if(tg.requestFullscreen)tg.requestFullscreen();}catch(e){}}"
                b"document.getElementById('o').onclick=function(){if(tg&&tg.openLink)tg.openLink(location.href);else window.open(location.href,'_blank');};"
                b"az();r.onclick=go;"
            ),
        )
        self.page = page
        return True

    def _idle_expired(self, since: float | None) -> bool:
        return since is not None and time.monotonic() - since >= self._idle_close_sec

    def _run(self) -> None:
        idle_since: float | None = None
        while True:
            with self._cond:
                if self._subscribers == 0:
                    idle_since = idle_since or time.monotonic()
                    if self._idle_expired(idle_since):
                        self._thread = None
                        return
                else:
                    idle_since = None
            try:
                sock = self._connect()
            except OSError as exc:
                log(f"Board unreachable ({exc}); retry in {self._retry_sec:g}s")
                time.sleep(self._retry_sec)
                continue
            self.upstream_connections += 1
            try:
                idle_since = self._pump(sock)
            except OSError as exc:
                log(f"Upstream stream ended ({exc})")
            finally:
                try:
                    sock.close()
                except OSError:
                    pass
            with self._cond:
                if self._subscribers == 0 and self._idle_expired(idle_since):
                    self._thread = None
                    return
            time.sleep(self._retry_sec)

    def _pump(self, sock: socket.socket) -> float | None:
        sock.settimeout(10.0)
        sock.sendall(f"GET /stream?key={self._key} HTTP/1.1\r\nHost: esp32\r\nConnection: close\r\n\r\n".encode())
        buffer = bytearray()
        header_done = False
        idle_since: float | None = None
        while True:
            with self._cond:
                if self._subscribers == 0:
                    idle_since = idle_since or time.monotonic()
                    if self._idle_expired(idle_since):
                        return idle_since
                else:
                    idle_since = None
            try:
                chunk = sock.recv(32768)
            except socket.timeout:
                raise OSError("no data from board for 10 s")
            if not chunk:
                return idle_since
            buffer += chunk
            if not header_done:
                head_end = buffer.find(b"\r\n\r\n")
                if head_end == -1:
                    continue
                status = bytes(buffer[: buffer.find(b"\r\n")])
                if b" 200" not in status:
                    raise OSError(f"board answered {status.decode('latin-1', 'replace')}")
                del buffer[: head_end + 4]
                header_done = True
            frames = split_jpegs(buffer)
            if frames:
                latest = rotate_jpeg(frames[-1], self._rotate_cw)
                with self._cond:
                    self._frame = latest
                    self._seq += 1
                    self._cond.notify_all()


def read_request(client: socket.socket, max_bytes: int = 16384) -> bytes | None:
    client.settimeout(5.0)
    buf = b""
    try:
        while b"\r\n\r\n" not in buf and len(buf) < max_bytes:
            chunk = client.recv(4096)
            if not chunk:
                break
            buf += chunk
    except OSError:
        return None
    finally:
        client.settimeout(None)
    end = buf.find(b"\r\n")
    return buf[:end] if end > 0 else None


def send_simple(client: socket.socket, status: str, body: bytes, content_type: str = "text/plain; charset=utf-8") -> None:
    head = (
        f"HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {len(body)}\r\n"
        "Cache-Control: no-store\r\nReferrer-Policy: no-referrer\r\nConnection: close\r\n\r\n"
    ).encode()
    client.sendall(head + body)


def key_ok(query: dict[str, list[str]], key: str) -> bool:
    given = (query.get("key") or [""])[0]
    return bool(given) and hmac.compare_digest(given.encode(), key.encode())


def stream_to_client(client: socket.socket, hub: StreamHub) -> None:
    # A small send buffer keeps at most a frame or two queued for a slow viewer; newer
    # frames replace older ones in the hub instead of piling up behind the socket.
    client.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64 * 1024)
    hub.subscribe()
    try:
        client.sendall(
            b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=" + BOUNDARY
            + b"\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n"
        )
        client.settimeout(15.0)
        seq = 0
        while True:
            seq, frame = hub.wait_frame(seq, timeout=15.0)
            if frame is None:
                continue  # board slow or reconnecting; keep the viewer open
            client.sendall(
                b"--" + BOUNDARY + b"\r\nContent-Type: image/jpeg\r\nContent-Length: "
                + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n"
            )
    except OSError:
        pass
    finally:
        hub.unsubscribe()


def handle_client(client: socket.socket, hub: StreamHub, key: str) -> None:
    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    try:
        request_line = read_request(client)
        if not request_line:
            return
        parts = request_line.decode("latin-1", "replace").split(" ")
        if len(parts) < 2 or parts[0] != "GET":
            send_simple(client, "405 Method Not Allowed", "只支援 GET。\n".encode())
            return
        url = urlsplit(parts[1])
        query = parse_qs(url.query)
        if url.path not in ("/", "/stream"):
            send_simple(client, "404 Not Found", "找不到頁面。\n".encode())
            return
        if not key_ok(query, key):
            send_simple(client, "401 Unauthorized", "觀看密碼錯誤。\n".encode())
            return
        if url.path == "/stream":
            stream_to_client(client, hub)
            return
        if hub.page is None:
            hub.fetch_page()
        send_simple(client, "200 OK", hub.page or FALLBACK_PAGE, "text/html; charset=utf-8")
    except OSError:
        pass
    finally:
        try:
            client.close()
        except OSError:
            pass


def make_connector(host: str, fallback_ip: str, port: int, timeout: float = 3.0):
    def connect() -> socket.socket:
        last_err: Exception | None = None
        for candidate in dict.fromkeys([host, fallback_ip]):
            if not candidate:
                continue
            try:
                sock = socket.create_connection((candidate, port), timeout=timeout)
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                return sock
            except OSError as exc:
                last_err = exc
        raise OSError(f"cannot reach ESP32-CAM at {host}/{fallback_ip}:{port} ({last_err})")

    return connect


def serve(server: socket.socket, hub: StreamHub, key: str) -> None:
    while True:
        client, _ = server.accept()
        threading.Thread(target=handle_client, args=(client, hub, key), daemon=True).start()


def main() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="Local ESP32-CAM stream hub for Tailscale Serve.")
    parser.add_argument("--listen-host", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, default=8181)
    parser.add_argument("--target-host", default="esp32cam-6809472d6c60.local")
    parser.add_argument("--fallback-ip", default="192.168.50.88")
    parser.add_argument("--target-port", type=int, default=81)
    parser.add_argument("--config", type=Path, default=repo_root / "src" / "config.h")
    parser.add_argument("--rotate", type=int, choices=(0, 90, 180, 270), default=270,
                        help="Clockwise rotation in degrees (270 = 90 CCW upright for mounted camera)")
    args = parser.parse_args()
    if args.listen_host not in ("127.0.0.1", "localhost", "::1"):
        raise SystemExit("Refusing to listen on a non-loopback address.")

    key = load_stream_key(args.config)
    hub = StreamHub(make_connector(args.target_host, args.fallback_ip, args.target_port), key, rotate_cw=args.rotate)
    hub.fetch_page()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.listen_host, args.listen_port))
    server.listen(16)
    log(f"ESP32-CAM stream hub on {args.listen_host}:{args.listen_port} -> "
        f"{args.target_host} (fallback {args.fallback_ip}):{args.target_port}; "
        f"rotate={args.rotate}deg page cached={hub.page is not None}")
    try:
        serve(server, hub, key)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()

"""Tests for tools/tailscale_stream_proxy.py (one board stream shared by many viewers)."""
from __future__ import annotations

from pathlib import Path
import socket
import sys
import threading
import time
import unittest
import unittest.mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import tailscale_stream_proxy as hubmod  # noqa: E402

KEY = "test-stream-key-123456"
PAGE = ("<!DOCTYPE html><html><body>同時只能一個裝置觀看；觀看時暫停定期拍照，"
        "關掉這個頁面就會恢復。</body></html>").encode()


class FakeBoard:
    """Single-threaded like esp_http_server: one connection at a time, /stream never ends."""

    def __init__(self, fps: float = 50.0, frame_bytes: int = 200) -> None:
        self.frame_bytes = frame_bytes
        self.server = socket.socket()
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(4)
        self.port = self.server.getsockname()[1]
        self.fps = fps
        self.stream_connections = 0
        self.page_requests = 0
        self.active = 0
        self.max_active = 0
        self.closed = threading.Event()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self) -> None:
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            self.active += 1
            self.max_active = max(self.max_active, self.active)
            try:
                self._handle(conn)
            except OSError:
                pass
            finally:
                self.active -= 1
                conn.close()
                self.closed.set()

    def _handle(self, conn: socket.socket) -> None:
        request = conn.recv(4096).split(b"\r\n", 1)[0].decode()
        if f"key={KEY}" not in request:
            conn.sendall(b"HTTP/1.1 401 Unauthorized\r\nContent-Length: 0\r\n\r\n")
            return
        if request.startswith("GET /stream"):
            self.stream_connections += 1
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace;boundary=x\r\n\r\n")
            n = 0
            while True:
                n += 1
                jpeg = b"\xff\xd8" + n.to_bytes(4, "big") + b"\x00" * self.frame_bytes + b"\xff\xd9"
                conn.sendall(b"--x\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg) + jpeg + b"\r\n")
                time.sleep(1 / self.fps)
        self.page_requests += 1
        conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html\r\nContent-Length: %d\r\n\r\n" % len(PAGE) + PAGE)
        # Like the real esp_http_server: ignore "Connection: close" and keep the socket open
        # until the client hangs up (or a while passes).
        conn.settimeout(8.0)
        try:
            conn.recv(1)
        except OSError:
            pass

    def connect(self) -> socket.socket:
        return socket.create_connection(("127.0.0.1", self.port), timeout=3)


class Hub:
    def __init__(self, board: FakeBoard, idle: float = 0.5) -> None:
        self.hub = hubmod.StreamHub(board.connect, KEY, idle_close_sec=idle, retry_sec=0.1)
        self.server = socket.socket()
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(8)
        self.port = self.server.getsockname()[1]
        threading.Thread(target=hubmod.serve, args=(self.server, self.hub, KEY), daemon=True).start()

    def get(self, path: str) -> socket.socket:
        sock = socket.create_connection(("127.0.0.1", self.port), timeout=5)
        sock.sendall(f"GET {path} HTTP/1.1\r\nHost: x\r\nUser-Agent: {'a' * 2000}\r\n\r\n".encode())
        return sock


def read_all(sock: socket.socket, limit: int = 256 * 1024, seconds: float = 3.0) -> bytes:
    """Read a short reply; never hang on an endless stream (it fails the caller's checks)."""
    data, end = b"", time.monotonic() + seconds
    while len(data) < limit and time.monotonic() < end:
        try:
            chunk = sock.recv(65536)
        except socket.timeout:
            break
        if not chunk:
            break
        data += chunk
    sock.close()
    return data


def frame_numbers(sock: socket.socket, count: int, timeout: float = 5.0) -> list[int]:
    buf, numbers, end = bytearray(), [], time.monotonic() + timeout
    while len(numbers) < count and time.monotonic() < end:
        buf += sock.recv(65536)
        for frame in hubmod.split_jpegs(buf):
            numbers.append(int.from_bytes(frame[2:6], "big"))
    return numbers


class TestStreamHub(unittest.TestCase):
    def test_two_viewers_share_one_board_stream(self) -> None:
        board = FakeBoard()
        hub = Hub(board)
        viewer, watcher = hub.get(f"/stream?key={KEY}"), hub.get(f"/stream?key={KEY}&recorder=1")
        a, b = frame_numbers(viewer, 10), frame_numbers(watcher, 10)
        self.assertEqual(len(a), 10)
        self.assertEqual(len(b), 10)
        self.assertEqual(board.stream_connections, 1, "both clients must ride one board connection")
        self.assertEqual(board.max_active, 1)
        self.assertEqual(a, sorted(a))
        viewer.close(); watcher.close()

    def test_slow_viewer_skips_frames_instead_of_lagging(self) -> None:
        board = FakeBoard(fps=50, frame_bytes=20000)  # VGA-sized frames
        hub = Hub(board)
        fast = hub.get(f"/stream?key={KEY}")
        slow = socket.socket()
        slow.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 * 1024)
        slow.connect(("127.0.0.1", hub.port))
        slow.settimeout(5)
        slow.sendall(f"GET /stream?key={KEY} HTTP/1.1\r\n\r\n".encode())
        frame_numbers(fast, 5)
        time.sleep(1.5)  # slow viewer stalls while ~75 frames are produced
        stalled = frame_numbers(slow, 12)
        # A queue would replay frames one by one (gaps of 1); the hub jumps over the stall.
        self.assertGreater(max(y - x for x, y in zip(stalled, stalled[1:])), 40,
                           f"slow viewer must skip ahead, got {stalled}")
        fast.close(); slow.close()

    def test_key_required_and_page_served_while_streaming(self) -> None:
        board = FakeBoard()
        hub = Hub(board)
        self.assertTrue(hub.hub.fetch_page())  # main() copies the page at start-up
        for path in ("/stream", "/?key=wrong", f"/stream?key={KEY[:-1]}"):
            reply = read_all(hub.get(path))
            self.assertTrue(reply.startswith(b"HTTP/1.1 401"), path)
        self.assertEqual(board.stream_connections, 0)
        viewer = hub.get(f"/stream?key={KEY}")
        frame_numbers(viewer, 3)
        page = read_all(hub.get(f"/?key={KEY}"))  # board is busy streaming; hub still answers
        self.assertTrue(page.startswith(b"HTTP/1.1 200"))
        self.assertIn("可多個裝置同時觀看".encode(), page)
        self.assertNotIn("同時只能一個裝置觀看".encode(), page)
        self.assertTrue(read_all(hub.get(f"/nope?key={KEY}")).startswith(b"HTTP/1.1 404"))
        viewer.close()

    def test_board_notice_is_replaced_for_every_firmware(self) -> None:
        for paused in ("定期拍照", "人物偵測與定期拍照"):  # current firmware, and boards not reflashed yet
            page = f"<p>同時只能一個裝置觀看；觀看時暫停{paused}，關掉這個頁面就會恢復。</p>".encode()
            self.assertEqual(hubmod.BOARD_NOTICE.sub(b"", page), b"<p></p>")

    def test_fallback_page_when_board_busy_before_copy(self) -> None:
        board = FakeBoard()
        hub = Hub(board)
        viewer = hub.get(f"/stream?key={KEY}")
        frame_numbers(viewer, 3)
        page = read_all(hub.get(f"/?key={KEY}"))
        self.assertTrue(page.startswith(b"HTTP/1.1 200"))
        self.assertIn(b"/stream", page)
        self.assertEqual(board.stream_connections, 1, "page request must not disturb the stream")
        viewer.close()

    def test_page_copied_from_board_when_idle(self) -> None:
        board = FakeBoard()
        hub = Hub(board)
        started = time.monotonic()
        self.assertTrue(hub.hub.fetch_page())
        self.assertLess(time.monotonic() - started, 1.0, "must not wait for the board to hang up")
        self.assertEqual(board.page_requests, 1)
        read_all(hub.get(f"/?key={KEY}"))
        self.assertEqual(board.page_requests, 1, "cached copy must be reused")

    def test_page_opens_quickly_on_first_visit(self) -> None:
        board = FakeBoard()
        hub = Hub(board)
        started = time.monotonic()
        page = read_all(hub.get(f"/?key={KEY}"), seconds=8.0)
        self.assertLess(time.monotonic() - started, 1.0, "phone page took too long to open")
        self.assertIn(PAGE[:20], page, "board's page should be served, not the fallback")

    def test_upstream_released_after_last_viewer_leaves(self) -> None:
        board = FakeBoard()
        hub = Hub(board, idle=0.3)
        viewer = hub.get(f"/stream?key={KEY}")
        frame_numbers(viewer, 3)
        board.closed.clear()
        viewer.close()
        self.assertTrue(board.closed.wait(3.0), "board connection must close when nobody watches")
        self.assertEqual(hub.hub.subscribers, 0)
        again = hub.get(f"/stream?key={KEY}")
        self.assertEqual(len(frame_numbers(again, 3)), 3)
        self.assertEqual(board.stream_connections, 2)
        again.close()

    def test_refuses_public_listen_address(self) -> None:
        with unittest.mock.patch.object(sys, "argv", ["x", "--listen-host", "0.0.0.0"]):
            with self.assertRaises(SystemExit):
                hubmod.main()

    def test_rotate_270_turns_landscape_to_portrait(self) -> None:
        if hubmod.Image is None:
            self.skipTest("Pillow not installed")
        import io
        buf = io.BytesIO()
        hubmod.Image.new("RGB", (40, 20), (10, 200, 30)).save(buf, format="JPEG")
        rotated = hubmod.rotate_jpeg(buf.getvalue(), 270)
        with hubmod.Image.open(io.BytesIO(rotated)) as out:
            self.assertEqual(out.size, (20, 40))


if __name__ == "__main__":
    import unittest.mock  # noqa: F401
    unittest.main()

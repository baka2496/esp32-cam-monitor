"""Lightweight local TCP proxy to expose an ESP32-CAM live stream over Tailscale Serve.

Binds ONLY to 127.0.0.1 (never public interfaces), resolves the ESP32-CAM by mDNS
hostname with a fallback IP, and forwards raw TCP bytes with TCP_NODELAY so MJPEG
streams have zero extra buffering and closing the viewer immediately releases the
ESP32 single-viewer lock.

Usage:
    py tools/tailscale_stream_proxy.py
    tailscale serve --bg --https=8443 http://127.0.0.1:8181
"""
from __future__ import annotations

import argparse
import re
import socket
import threading
import time

_RECORDER_LOCK = threading.Lock()
_RECORDER_SOCKETS: set[socket.socket] = set()


def _preempt_recorders() -> bool:
    """Close any active background recorder connections so a human viewer gets priority."""
    with _RECORDER_LOCK:
        targets = list(_RECORDER_SOCKETS)
        _RECORDER_SOCKETS.clear()
    if not targets:
        return False
    for sock in targets:
        try:
            sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            sock.close()
        except OSError:
            pass
    return True


def resolve_target(host: str, fallback_ip: str, port: int, timeout: float = 3.0) -> socket.socket:
    candidates = [host]
    if fallback_ip and fallback_ip != host:
        candidates.append(fallback_ip)
    last_err: Exception | None = None
    for candidate in candidates:
        try:
            sock = socket.create_connection((candidate, port), timeout=timeout)
            sock.settimeout(None)
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return sock
        except OSError as exc:
            last_err = exc
    raise OSError(f"Cannot reach ESP32-CAM at {candidates}:{port} ({last_err})")


def close_both(*socks: socket.socket | None) -> None:
    for sock in socks:
        if sock is not None:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass


def pipe(src: socket.socket, dst: socket.socket, done: threading.Event) -> None:
    try:
        while not done.is_set():
            data = src.recv(16384)
            if not data:
                break
            dst.sendall(data)
    except OSError:
        pass
    finally:
        # Either side closing (especially the browser closing a live MJPEG stream)
        # must immediately tear down both sockets so the ESP32 releases its viewer lock.
        done.set()
        close_both(src, dst)


def read_http_request_line(client: socket.socket, max_bytes: int = 16384) -> bytes | None:
    """Read the incoming HTTP request header block and return only the request line.

    ESP32's esp_http_server has a strict ~512-byte header limit; browsers plus
    Tailscale Serve headers (User-Agent, Cookie, Sec-*, Tailscale-User-*) easily
    exceed it and trigger HTTP 431. The ESP32 stream server only needs the
    request line (path + ?key=...) and a short Host/Connection header.
    """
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
    if end <= 0:
        return None
    return buf[:end]


def watch_client_close(client: socket.socket, upstream: socket.socket, done: threading.Event) -> None:
    """Detect browser disconnect without forwarding pipelined/keep-alive requests."""
    try:
        while not done.is_set():
            data = client.recv(1024)
            if not data:
                break
    except OSError:
        pass
    finally:
        done.set()
        close_both(client, upstream)


def forward_response(upstream: socket.socket, client: socket.socket, done: threading.Event) -> None:
    """Forward HTTP response from ESP32, injecting Connection: close so Tailscale
    Serve never reuses the socket for a second request, and close promptly once a
    fixed-length body (like the HTML page) finishes.
    """
    buf = b""
    try:
        while b"\r\n\r\n" not in buf and len(buf) < 8192 and not done.is_set():
            chunk = upstream.recv(4096)
            if not chunk:
                break
            buf += chunk
        sep = buf.find(b"\r\n\r\n")
        if sep == -1:
            if buf:
                client.sendall(buf)
            return
        head = buf[:sep]
        rest = buf[sep + 4 :]
        # Inject Connection: close if absent so Go's ReverseProxy opens a fresh socket per request.
        if b"\r\nconnection:" not in head.lower():
            head = head + b"\r\nConnection: close"
        client.sendall(head + b"\r\n\r\n")
        if rest:
            client.sendall(rest)

        # If ESP32 gave an explicit Content-Length (HTML/error page), stop right after body finishes.
        content_length: int | None = None
        for line in head.split(b"\r\n")[1:]:
            if line.lower().startswith(b"content-length:"):
                try:
                    content_length = int(line.split(b":", 1)[1].strip())
                except ValueError:
                    content_length = None
                break

        sent_body = len(rest)
        while not done.is_set():
            if content_length is not None and sent_body >= content_length:
                break
            data = upstream.recv(16384)
            if not data:
                break
            client.sendall(data)
            sent_body += len(data)
    except OSError:
        pass
    finally:
        done.set()
        close_both(upstream, client)


def handle_client(client: socket.socket, target_host: str, fallback_ip: str, target_port: int) -> None:
    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    upstream: socket.socket | None = None
    is_recorder = False
    try:
        request_line = read_http_request_line(client)
        if not request_line:
            return
        is_recorder = b"recorder=1" in request_line
        if is_recorder:
            # Strip internal marker before forwarding to ESP32.
            request_line = re.sub(rb"[&?]recorder=1", b"", request_line)
        else:
            # ESP32's esp_http_server is single-threaded: preempt the background recorder
            # on ANY human request (including GET / HTML page), not just /stream.
            if _preempt_recorders():
                time.sleep(0.8)
        upstream = resolve_target(target_host, fallback_ip, target_port)
        if is_recorder:
            with _RECORDER_LOCK:
                _RECORDER_SOCKETS.add(upstream)
        minimal_req = (
            request_line
            + f"\r\nHost: {fallback_ip}:{target_port}\r\nConnection: close\r\n\r\n".encode("ascii")
        )
        upstream.sendall(minimal_req)
        done = threading.Event()
        t1 = threading.Thread(target=watch_client_close, args=(client, upstream, done), daemon=True)
        t2 = threading.Thread(target=forward_response, args=(upstream, client, done), daemon=True)
        t1.start()
        t2.start()
        t2.join()
        done.set()
        close_both(upstream, client)
        t1.join(timeout=1.0)
    except OSError:
        try:
            msg = (
                "HTTP/1.1 502 Bad Gateway\r\n"
                "Content-Type: text/plain; charset=utf-8\r\n"
                "Connection: close\r\n\r\n"
                "無法連到家裡的 ESP32-CAM，請確認板子有開機且連上 WiFi。\r\n"
            ).encode("utf-8")
            client.sendall(msg)
        except OSError:
            pass
    finally:
        if is_recorder and upstream is not None:
            with _RECORDER_LOCK:
                _RECORDER_SOCKETS.discard(upstream)
        close_both(upstream, client)


def main() -> None:
    parser = argparse.ArgumentParser(description="Local TCP proxy for ESP32-CAM Tailscale Serve.")
    parser.add_argument("--listen-host", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, default=8181)
    parser.add_argument("--target-host", default="esp32cam-6809472d6c60.local")
    parser.add_argument("--fallback-ip", default="192.168.50.88")
    parser.add_argument("--target-port", type=int, default=81)
    args = parser.parse_args()

    server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind((args.listen_host, args.listen_port))
    server.listen(16)
    print(
        f"[{time.strftime('%H:%M:%S')}] ESP32-CAM proxy listening on "
        f"{args.listen_host}:{args.listen_port} -> {args.target_host} (fallback {args.fallback_ip}):{args.target_port}",
        flush=True,
    )
    try:
        while True:
            client, _ = server.accept()
            threading.Thread(
                target=handle_client,
                args=(client, args.target_host, args.fallback_ip, args.target_port),
                daemon=True,
            ).start()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()


if __name__ == "__main__":
    main()

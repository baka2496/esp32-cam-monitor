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
import socket
import threading
import time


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


def handle_client(client: socket.socket, target_host: str, fallback_ip: str, target_port: int) -> None:
    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    upstream: socket.socket | None = None
    try:
        upstream = resolve_target(target_host, fallback_ip, target_port)
        done = threading.Event()
        t1 = threading.Thread(target=pipe, args=(client, upstream, done), daemon=True)
        t2 = threading.Thread(target=pipe, args=(upstream, client, done), daemon=True)
        t1.start()
        t2.start()
        t1.join()
        t2.join()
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
        close_both(upstream, client)


def main() -> None:
    parser = argparse.ArgumentParser(description="Local TCP proxy for ESP32-CAM Tailscale Serve.")
    parser.add_argument("--listen-host", default="127.0.0.1")
    parser.add_argument("--listen-port", type=int, default=8181)
    parser.add_argument("--target-host", default="esp32cam-6809472d6c60.local")
    parser.add_argument("--fallback-ip", default="192.168.1.116")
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

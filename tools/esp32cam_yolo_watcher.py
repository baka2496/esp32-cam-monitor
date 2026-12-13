"""Real-time person (including partial body/legs/hands) detector for ESP32-CAM using YOLOv8n.

Reads the live video from the local stream hub (tools/tailscale_stream_proxy.py), which
shares one board connection with human viewers and the recorder, so alerts keep working
while someone watches.

Alerts can be switched on/off at any time through a local MCP server (default
127.0.0.1:8183/mcp, tools person_alerts_set / person_alerts_status) that Hermes uses; the
switch is saved in .pio/person_alerts.json. While off, the watcher drops the video.

When YOLOv8n detects a person (COCO class 0) across consecutive frames, it
immediately sends the annotated high-res JPEG to Telegram with a cooldown to
prevent spam. Lighting shifts and screen reflections on blank walls are ignored.

Usage:
    .venv-yolo\\Scripts\\python.exe tools/esp32cam_yolo_watcher.py
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import time
import urllib.error
import urllib.request
import uuid

import cv2
import numpy as np
import os
import sys
import torch
from ultralytics import YOLO

sys.path.insert(0, str(Path(__file__).resolve().parent))
from person_alert_control import AlertControl, start_server  # noqa: E402


def _lower_process_priority() -> None:
    """Keep background detection below interactive UI/mouse priority."""
    try:
        torch.set_num_threads(2)
    except Exception:
        pass
    if sys.platform == "win32":
        try:
            import ctypes
            BELOW_NORMAL_PRIORITY_CLASS = 0x00004000
            handle = ctypes.windll.kernel32.GetCurrentProcess()
            ctypes.windll.kernel32.SetPriorityClass(handle, BELOW_NORMAL_PRIORITY_CLASS)
        except Exception:
            pass
    else:
        try:
            os.nice(10)
        except Exception:
            pass


def load_config(config_path: Path) -> tuple[str, str, str]:
    txt = config_path.read_text(encoding="utf-8")

    def grab(name: str) -> str:
        m = re.search(rf'#define\s+{name}\s+"([^"]+)"', txt)
        if not m:
            raise RuntimeError(f"{name} not found in {config_path}")
        return m.group(1)

    return grab("STREAM_TOKEN"), grab("BOT_TOKEN"), grab("CHAT_ID")


def send_telegram_photo(bot_token: str, chat_id: str, jpeg_bytes: bytes, caption: str) -> bool:
    boundary = f"----ESP32Yolo{uuid.uuid4().hex}"
    parts = [
        f"--{boundary}\r\nContent-Disposition: form-data; name=\"chat_id\"\r\n\r\n{chat_id}\r\n".encode("utf-8"),
        f"--{boundary}\r\nContent-Disposition: form-data; name=\"caption\"\r\n\r\n{caption}\r\n".encode("utf-8"),
        (
            f"--{boundary}\r\nContent-Disposition: form-data; name=\"photo\"; filename=\"alert.jpg\"\r\n"
            f"Content-Type: image/jpeg\r\n\r\n"
        ).encode("utf-8"),
        jpeg_bytes,
        f"\r\n--{boundary}--\r\n".encode("utf-8"),
    ]
    body = b"".join(parts)
    req = urllib.request.Request(
        f"https://api.telegram.org/bot{bot_token}/sendPhoto",
        data=body,
        headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
    )
    try:
        with urllib.request.urlopen(req, timeout=20) as resp:
            res = json.loads(resp.read().decode("utf-8"))
            return bool(res.get("ok"))
    except Exception as exc:
        print(f"[{time.strftime('%H:%M:%S')}] Telegram send failed: {exc}", flush=True)
        return False


def detect_person(model: YOLO, jpeg_bytes: bytes, conf: float) -> tuple[float, bytes | None]:
    """Run YOLOv8n person detection. Returns (best_conf, annotated_jpeg or None)."""
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return 0.0, None
    results = model.predict(img, classes=[0], conf=conf, imgsz=320, verbose=False)
    boxes = results[0].boxes if results else None
    if boxes is None or len(boxes) == 0:
        return 0.0, None

    best = 0.0
    annotated = img.copy()
    for box in boxes:
        score = float(box.conf[0])
        if score > best:
            best = score
        x1, y1, x2, y2 = [int(v) for v in box.xyxy[0]]
        cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 220, 80), 2)
        cv2.putText(
            annotated,
            f"person {int(score * 100)}%",
            (x1, max(18, y1 - 6)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 220, 80),
            2,
            cv2.LINE_AA,
        )
    ok, encoded = cv2.imencode(".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 88])
    return best, (encoded.tobytes() if ok else jpeg_bytes)


def run_stream(stream_url: str, model, args, control: AlertControl, bot_token: str, chat_id: str) -> None:
    """Consume the hub stream until it ends or alerts are switched off."""
    req = urllib.request.urlopen(stream_url, timeout=20)
    buf = b""
    last_infer = 0.0
    hits = 0
    fps_window_start, fps_frames = time.monotonic(), 0
    control.stream_connected = True
    control.last_error = None
    try:
        while control.enabled:
            chunk = req.read1(8192) if hasattr(req, "read1") else req.read(8192)
            if not chunk:
                return
            buf += chunk
            # Always jump to the newest complete JPEG in the buffer for lowest latency.
            latest_jpg = None
            while True:
                s = buf.find(b"\xff\xd8")
                if s == -1:
                    if len(buf) > 131072:
                        buf = b""
                    break
                e = buf.find(b"\xff\xd9", s + 2)
                if e == -1:
                    if s > 0:
                        buf = buf[s:]
                    break
                latest_jpg = buf[s : e + 2]
                buf = buf[e + 2 :]
                fps_frames += 1
            now = time.monotonic()
            if now - fps_window_start >= 5.0:
                control.fps = fps_frames / (now - fps_window_start)
                fps_window_start, fps_frames = now, 0
            if latest_jpg is None or now - last_infer < args.min_interval_sec:
                continue
            last_infer = now
            control.frames_seen += 1

            score, annotated = detect_person(model, latest_jpg, args.conf)
            if score < args.conf:
                hits = 0
                continue
            hits += 1
            last_alert = control.last_alert_epoch or 0.0
            if hits >= args.confirm_frames and time.time() - last_alert >= control.cooldown_sec:
                caption = f"👤 有人出現（信心度 {int(score * 100)}%）{time.strftime('%H:%M:%S')}"
                if send_telegram_photo(bot_token, chat_id, annotated or latest_jpg, caption):
                    control.record_alert()
                    print(f"[{time.strftime('%H:%M:%S')}] Alert sent ({caption})", flush=True)
                else:
                    control.last_error = "Telegram 傳送失敗"
                hits = 0
    finally:
        control.stream_connected = False
        control.fps = 0.0
        req.close()


def main() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="ESP32-CAM real-time YOLOv8n person watcher.")
    parser.add_argument("--config", type=Path, default=repo_root / "src" / "config.h")
    parser.add_argument("--proxy-base", default="http://127.0.0.1:8181")
    parser.add_argument("--model", default=str(repo_root / ".pio" / "yolov8n.pt"))
    parser.add_argument("--conf", type=float, default=0.45, help="Minimum confidence for person (default 0.45)")
    parser.add_argument("--confirm-frames", type=int, default=2, help="Consecutive hits before alerting (default 2)")
    parser.add_argument("--cooldown-sec", type=float, default=30.0, help="Default seconds between alerts (saved switch wins)")
    parser.add_argument("--min-interval-sec", type=float, default=0.5, help="Min seconds between inferences")
    parser.add_argument("--retry-sec", type=float, default=2.0, help="Reconnect delay after stream disconnect")
    parser.add_argument("--state", type=Path, default=repo_root / ".pio" / "person_alerts.json")
    parser.add_argument("--control-port", type=int, default=8183, help="Local MCP switch for Hermes (0 = off)")
    parser.add_argument("--test-frames", type=int, default=0, help="If >0, print scores for N live frames and exit")
    args = parser.parse_args()
    _lower_process_priority()

    stream_token, bot_token, chat_id = load_config(args.config)
    model_path = Path(args.model)
    model_path.parent.mkdir(parents=True, exist_ok=True)
    # Download/load yolov8n.pt inside .pio/ (gitignored) so repo stays clean.
    model = YOLO(str(model_path) if model_path.exists() else "yolov8n.pt")
    if not model_path.exists() and Path("yolov8n.pt").exists():
        Path("yolov8n.pt").replace(model_path)

    stream_url = f"{args.proxy_base.rstrip('/')}/stream?key={stream_token}&recorder=1"
    if args.test_frames > 0:
        req = urllib.request.urlopen(stream_url, timeout=20)
        buf, tested = b"", 0
        while tested < args.test_frames:
            buf += req.read1(8192)
            s = buf.find(b"\xff\xd8"); e = buf.find(b"\xff\xd9", s + 2) if s != -1 else -1
            if s != -1 and e != -1:
                score, _ = detect_person(model, buf[s : e + 2], args.conf)
                buf = buf[e + 2 :]
                tested += 1
                print(f"[test {tested}/{args.test_frames}] person_conf={score:.3f}", flush=True)
        return

    control = AlertControl(args.state, args.cooldown_sec)
    if args.control_port:
        start_server(control, args.control_port)
    print(
        f"[{time.strftime('%H:%M:%S')}] YOLOv8n watcher ready (alerts {'on' if control.enabled else 'off'}, "
        f"conf>={args.conf}, confirm={args.confirm_frames}, cooldown={control.cooldown_sec:g}s, "
        f"switch=127.0.0.1:{args.control_port}/mcp)",
        flush=True,
    )

    while True:
        if not control.enabled:
            time.sleep(1.0)
            continue
        try:
            run_stream(stream_url, model, args, control, bot_token, chat_id)
        except urllib.error.HTTPError as exc:
            control.last_error = f"影片 HTTP {exc.code}"
            print(f"[{time.strftime('%H:%M:%S')}] Stream HTTP {exc.code}; retry in {args.retry_sec:g}s", flush=True)
        except Exception as exc:
            control.last_error = "收不到影片"
            print(f"[{time.strftime('%H:%M:%S')}] Stream paused ({exc}); retry in {args.retry_sec:g}s", flush=True)
        if control.enabled:
            time.sleep(args.retry_sec)


if __name__ == "__main__":
    main()

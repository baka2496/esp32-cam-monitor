"""Real-time person (including partial body/legs/hands) detector for ESP32-CAM using YOLOv8n.

Connects to the ESP32-CAM MJPEG stream through the local proxy (`&recorder=1`),
so human viewers opening the live page immediately preempt the watcher and the
watcher resumes automatically afterwards.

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


def main() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="ESP32-CAM real-time YOLOv8n person watcher.")
    parser.add_argument("--config", type=Path, default=repo_root / "src" / "config.h")
    parser.add_argument("--proxy-base", default="http://127.0.0.1:8181")
    parser.add_argument("--model", default=str(repo_root / ".pio" / "yolov8n.pt"))
    parser.add_argument("--conf", type=float, default=0.45, help="Minimum confidence for person (default 0.45)")
    parser.add_argument("--confirm-frames", type=int, default=2, help="Consecutive hits before alerting (default 2)")
    parser.add_argument("--cooldown-sec", type=float, default=30.0, help="Seconds between Telegram alerts")
    parser.add_argument("--min-interval-sec", type=float, default=0.6, help="Min seconds between inferences")
    parser.add_argument("--retry-sec", type=int, default=10, help="Reconnect delay after stream disconnect/busy")
    parser.add_argument("--test-frames", type=int, default=0, help="If >0, inspect N live frames and exit")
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
    print(
        f"[{time.strftime('%H:%M:%S')}] YOLOv8n watcher ready (conf>={args.conf}, "
        f"confirm={args.confirm_frames}, cooldown={args.cooldown_sec}s)",
        flush=True,
    )

    last_alert_at = 0.0
    hits = 0
    tested = 0

    while True:
        try:
            req = urllib.request.urlopen(stream_url, timeout=20)
            buf = b""
            last_infer = 0.0
            try:
                while True:
                    chunk = req.read1(8192) if hasattr(req, "read1") else req.read(8192)
                    if not chunk:
                        break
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

                    if latest_jpg is None:
                        continue
                    now = time.monotonic()
                    if now - last_infer < args.min_interval_sec:
                        continue
                    last_infer = now

                    score, annotated = detect_person(model, latest_jpg, args.conf)
                    if args.test_frames > 0:
                        tested += 1
                        print(f"[test {tested}/{args.test_frames}] person_conf={score:.3f}", flush=True)
                        if tested >= args.test_frames:
                            return
                        continue

                    if score >= args.conf:
                        hits += 1
                        if hits >= args.confirm_frames and (now - last_alert_at) >= args.cooldown_sec:
                            caption = f"👤 偵測到人（信心度 {int(score * 100)}%）"
                            if send_telegram_photo(bot_token, chat_id, annotated or latest_jpg, caption):
                                print(f"[{time.strftime('%H:%M:%S')}] Alert sent ({caption})", flush=True)
                                last_alert_at = now
                            hits = 0
                    else:
                        hits = 0
            finally:
                req.close()
        except urllib.error.HTTPError as exc:
            print(f"[{time.strftime('%H:%M:%S')}] Stream HTTP {exc.code}; retry in {args.retry_sec}s", flush=True)
        except Exception as exc:
            print(f"[{time.strftime('%H:%M:%S')}] Stream paused ({exc}); retry in {args.retry_sec}s", flush=True)

        hits = 0
        if args.test_frames > 0:
            return
        time.sleep(args.retry_sec)


if __name__ == "__main__":
    main()

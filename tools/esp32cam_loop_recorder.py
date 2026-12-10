"""Background loop recorder for ESP32-CAM MJPEG live stream.

Records segmented H.264 MP4 clips (default: 10 minutes each) into
~/Videos/ESP32-CAM and automatically prunes the oldest recordings once either
age (>72h) or total disk usage (>2048 MB) exceeds the configured limits.

Connects through the local Tailscale stream proxy with `&recorder=1` so any
human viewer opening the live stream immediately preempts the recorder; the
recorder automatically resumes after the viewer disconnects.

Usage:
    py tools/esp32cam_loop_recorder.py
    py tools/esp32cam_loop_recorder.py --segment-sec 10 --once
"""
from __future__ import annotations

import argparse
import datetime as dt
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import time
import urllib.error
import urllib.request

CLIP_NAME_RE = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.mp4$")


def load_stream_token(config_path: Path) -> str:
    txt = config_path.read_text(encoding="utf-8")
    match = re.search(r'#define\s+STREAM_TOKEN\s+"([^"]+)"', txt)
    if not match or len(match.group(1)) < 16:
        raise RuntimeError(f"STREAM_TOKEN not found or too short in {config_path}")
    return match.group(1)


def find_ffmpeg() -> str:
    found = shutil.which("ffmpeg")
    if found:
        return found
    winget_root = Path(os.environ.get("LOCALAPPDATA", "")) / "Microsoft" / "WinGet" / "Packages"
    if winget_root.exists():
        for exe in winget_root.rglob("ffmpeg.exe"):
            return str(exe)
    raise RuntimeError("ffmpeg not found in PATH")


def prune_old_clips(out_dir: Path, max_age_hours: float, max_mb: float) -> list[str]:
    """Delete oldest managed .mp4 clips exceeding age or size caps."""
    removed: list[str] = []
    clips = sorted(
        (p for p in out_dir.iterdir() if p.is_file() and CLIP_NAME_RE.match(p.name)),
        key=lambda p: p.stat().st_mtime,
    )
    now = time.time()
    cutoff = now - max_age_hours * 3600.0
    kept: list[Path] = []
    for clip in clips:
        if clip.stat().st_mtime < cutoff:
            try:
                clip.unlink()
                removed.append(clip.name)
            except OSError:
                kept.append(clip)
        else:
            kept.append(clip)

    max_bytes = int(max_mb * 1024 * 1024)
    total = sum(p.stat().st_size for p in kept)
    while total > max_bytes and len(kept) > 1:
        oldest = kept.pop(0)
        size = oldest.stat().st_size
        try:
            oldest.unlink()
            removed.append(oldest.name)
            total -= size
        except OSError:
            break
    return removed


def encode_frames_to_mp4(
    ffmpeg_exe: str,
    frames: list[tuple[float, Path]],
    output_mp4: Path,
) -> bool:
    if not frames:
        return False
    concat_path = frames[0][1].parent / "frames.ffconcat"
    lines = ["ffconcat version 1.0"]
    for idx, (ts, frame_path) in enumerate(frames):
        if idx + 1 < len(frames):
            dur = max(0.05, min(5.0, frames[idx + 1][0] - ts))
        else:
            dur = 0.5
        posix_path = frame_path.as_posix().replace("'", "'\\''")
        lines.append(f"file '{posix_path}'")
        lines.append(f"duration {dur:.3f}")
    # Repeat last frame per ffconcat spec so the final duration is respected.
    last_posix = frames[-1][1].as_posix().replace("'", "'\\''")
    lines.append(f"file '{last_posix}'")
    concat_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    tmp_mp4 = output_mp4.with_suffix(".tmp.mp4")
    cmd = [
        ffmpeg_exe,
        "-y",
        "-hide_banner",
        "-loglevel",
        "error",
        "-f",
        "concat",
        "-safe",
        "0",
        "-i",
        str(concat_path),
        "-vf",
        "crop=iw:trunc(iw*9/16/2)*2",
        "-c:v",
        "libx264",
        "-preset",
        "veryfast",
        "-crf",
        "20",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(tmp_mp4),
    ]
    res = subprocess.run(
        cmd,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )
    if res.returncode != 0 or not tmp_mp4.exists() or tmp_mp4.stat().st_size == 0:
        if tmp_mp4.exists():
            try:
                tmp_mp4.unlink()
            except OSError:
                pass
        return False
    tmp_mp4.replace(output_mp4)
    return True


def record_segment(
    stream_url: str,
    ffmpeg_exe: str,
    out_dir: Path,
    segment_sec: int,
) -> Path | None:
    started_at = dt.datetime.now()
    clip_name = started_at.strftime("%Y-%m-%d_%H-%M-%S.mp4")
    output_mp4 = out_dir / clip_name

    with tempfile.TemporaryDirectory(prefix="esp32cam_rec_") as tmp_dir:
        tmp_path = Path(tmp_dir)
        frames: list[tuple[float, Path]] = []
        req = urllib.request.urlopen(stream_url, timeout=20)
        buf = b""
        deadline = time.monotonic() + segment_sec
        try:
            while time.monotonic() < deadline:
                chunk = req.read1(8192) if hasattr(req, "read1") else req.read(8192)
                if not chunk:
                    break
                buf += chunk
                while True:
                    s = buf.find(b"\xff\xd8")
                    if s == -1:
                        break
                    e = buf.find(b"\xff\xd9", s + 2)
                    if e == -1:
                        break
                    jpg = buf[s : e + 2]
                    buf = buf[e + 2 :]
                    frame_file = tmp_path / f"f_{len(frames):06d}.jpg"
                    frame_file.write_bytes(jpg)
                    frames.append((time.monotonic(), frame_file))
        finally:
            req.close()

        if len(frames) < 1:
            return None
        if encode_frames_to_mp4(ffmpeg_exe, frames, output_mp4):
            return output_mp4
        return None


def main() -> None:
    repo_root = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description="ESP32-CAM background loop recorder.")
    parser.add_argument("--config", type=Path, default=repo_root / "src" / "config.h")
    parser.add_argument("--proxy-base", default="http://127.0.0.1:8181")
    parser.add_argument("--out-dir", type=Path, default=Path.home() / "Videos" / "ESP32-CAM")
    parser.add_argument("--segment-sec", type=int, default=600, help="Seconds per MP4 clip (default 600)")
    parser.add_argument("--max-age-hours", type=float, default=72.0, help="Delete clips older than this (default 72h)")
    parser.add_argument("--max-mb", type=float, default=2048.0, help="Max total folder size in MB (default 2048)")
    parser.add_argument("--retry-sec", type=int, default=15, help="Wait before reconnect after disconnect/busy")
    parser.add_argument("--once", action="store_true", help="Record a single segment and exit (for testing)")
    args = parser.parse_args()

    token = load_stream_token(args.config)
    ffmpeg_exe = find_ffmpeg()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    stream_url = f"{args.proxy_base.rstrip('/')}/stream?key={token}&recorder=1"

    print(
        f"[{time.strftime('%H:%M:%S')}] Loop recorder started -> {args.out_dir} "
        f"(segment={args.segment_sec}s, keep<={args.max_age_hours}h & <={args.max_mb}MB)",
        flush=True,
    )

    while True:
        try:
            clip = record_segment(stream_url, ffmpeg_exe, args.out_dir, args.segment_sec)
            if clip:
                kb = clip.stat().st_size / 1024
                removed = prune_old_clips(args.out_dir, args.max_age_hours, args.max_mb)
                note = f" (pruned {len(removed)} old)" if removed else ""
                print(f"[{time.strftime('%H:%M:%S')}] Saved {clip.name} ({kb:.1f} KB){note}", flush=True)
                if args.once:
                    return
                continue
        except urllib.error.HTTPError as exc:
            if exc.code == 503:
                print(f"[{time.strftime('%H:%M:%S')}] Live viewer active; retrying in {args.retry_sec}s", flush=True)
            else:
                print(f"[{time.strftime('%H:%M:%S')}] HTTP {exc.code}; retrying in {args.retry_sec}s", flush=True)
        except Exception as exc:
            print(f"[{time.strftime('%H:%M:%S')}] Stream paused ({exc}); retrying in {args.retry_sec}s", flush=True)

        if args.once:
            return
        time.sleep(args.retry_sec)


if __name__ == "__main__":
    main()

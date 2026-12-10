"""Automated tests for tools/esp32cam_loop_recorder.py and background tool hygiene."""
from __future__ import annotations

import ast
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import esp32cam_loop_recorder as recorder  # noqa: E402


class TestLoopRecorderNoConsolePopup(unittest.TestCase):
    def test_encode_frames_passes_create_no_window_on_windows(self) -> None:
        """ffmpeg invoked from pythonw.exe must pass CREATE_NO_WINDOW so no terminal pops up."""
        fake_flag = 0x08000000
        captured: dict[str, object] = {}

        def fake_run(cmd, **kwargs):
            captured["cmd"] = cmd
            captured["kwargs"] = kwargs
            out_tmp = Path(cmd[-1])
            out_tmp.write_bytes(b"fake-mp4-data")
            return subprocess.CompletedProcess(cmd, 0, "", "")

        with tempfile.TemporaryDirectory() as tmp:
            tmp_dir = Path(tmp)
            frame = tmp_dir / "000001.jpg"
            frame.write_bytes(b"\xff\xd8\xff\xd9")
            out_mp4 = tmp_dir / "clip.mp4"

            with (
                mock.patch.object(subprocess, "CREATE_NO_WINDOW", fake_flag, create=True),
                mock.patch.object(subprocess, "run", side_effect=fake_run),
            ):
                ok = recorder.encode_frames_to_mp4("ffmpeg.exe", [(1.0, frame)], out_mp4)

            self.assertTrue(ok)
            self.assertTrue(out_mp4.exists())
            kwargs = captured["kwargs"]
            self.assertEqual(kwargs.get("creationflags"), fake_flag)
            self.assertEqual(kwargs.get("stdin"), subprocess.DEVNULL)

    def test_all_background_tools_subprocess_calls_set_creationflags(self) -> None:
        """Prevent regressions: every subprocess.run/Popen in tools/*.py must specify creationflags."""
        tools_dir = ROOT / "tools"
        for py_file in sorted(tools_dir.glob("*.py")):
            tree = ast.parse(py_file.read_text(encoding="utf-8"), filename=str(py_file))
            for node in ast.walk(tree):
                if not isinstance(node, ast.Call):
                    continue
                func = node.func
                if (
                    isinstance(func, ast.Attribute)
                    and isinstance(func.value, ast.Name)
                    and func.value.id == "subprocess"
                    and func.attr in {"run", "Popen", "call", "check_call", "check_output"}
                ):
                    kw_names = {kw.arg for kw in node.keywords}
                    self.assertIn(
                        "creationflags",
                        kw_names,
                        f"{py_file.name}:{node.lineno} calls subprocess.{func.attr} without creationflags",
                    )


if __name__ == "__main__":
    unittest.main()

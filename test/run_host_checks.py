"""Build/run camera, shared controls, Telegram and MCP with deterministic hardware doubles."""
from pathlib import Path
import os
import shlex
import shutil
import subprocess

root = Path(__file__).resolve().parents[1]
# CXX may name another compiler, e.g. CXX="py -m ziglang c++" on Windows without g++.
compiler = shlex.split(os.environ["CXX"]) if os.environ.get("CXX") else [shutil.which("g++")]
if not compiler[0]:
    raise SystemExit("g++ (or CXX) is required for host checks")
output = root / ".pio" / "host-checks.exe"
output.parent.mkdir(exist_ok=True)
subprocess.run([
    *compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", "-Wno-format", "-Wno-sign-compare",
    "-I" + str(root / "test" / "host"),
    "-I" + str(root / ".pio" / "libdeps" / "esp32cam" / "ArduinoJson" / "src"),
    str(root / "test" / "host" / "test_firmware.cpp"), "-o", str(output),
], check=True, cwd=root)
subprocess.run([str(output)], check=True, cwd=root)

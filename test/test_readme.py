"""README must not advertise files that are no longer in the repository."""
from __future__ import annotations

from pathlib import Path
import re
import unittest

ROOT = Path(__file__).resolve().parents[1]
# Created by the user from an example file and gitignored on purpose.
PRIVATE = {"src/config.h", "mcp.local.json"}


def missing_files(text: str) -> list[str]:
    scripts = {path.name for folder in ("tools", "test") for path in (ROOT / folder).rglob("*.py")}
    missing = []
    for name in re.findall(r"[\w./-]+\.py\b", text):
        if "/" in name and not (ROOT / name).is_file() or "/" not in name and name not in scripts:
            missing.append(name)
    for target in re.findall(r"\]\((?!https?:|#)([^)#]+)", text):
        if target not in PRIVATE and not (ROOT / target).exists():
            missing.append(target)
    return missing


class ReadmeTest(unittest.TestCase):
    def test_every_file_in_readme_exists(self) -> None:
        # README kept describing esp32cam_yolo_watcher.py after PR #16 deleted it.
        self.assertEqual(missing_files((ROOT / "README.md").read_text(encoding="utf-8")), [])

    def test_check_catches_a_deleted_file(self) -> None:
        self.assertEqual(missing_files("`tools/gone.py` `gone.py` [x](docs/gone.png)"),
                         ["tools/gone.py", "gone.py", "docs/gone.png"])


if __name__ == "__main__":
    unittest.main()

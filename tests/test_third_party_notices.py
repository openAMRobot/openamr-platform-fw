"""THIRD_PARTY_NOTICES.md covers the third-party code compiled into the Teensy images.

Run: python3 -m unittest discover -s tests -v
"""
import re
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
NOTICES = REPO / "THIRD_PARTY_NOTICES.md"
ENCODER = REPO / "boards" / "teensy_4_0" / "linorobot2_overlay" / "lib" / "encoder" / "encoder.h"
PORTABLE_SKETCH = "boards/teensy_4_0/portable_zd/firmware.ino"


def words(text: str) -> str:
    return " ".join(text.split())


def header_notice(path: Path) -> tuple[str, str]:
    """The copyright line and the permission notice of a C file's first comment."""
    block = path.read_text(encoding="utf-8").split("*/", 1)[0]
    lines = [re.sub(r"^\s*/?\*+ ?", "", line).rstrip() for line in block.splitlines()]
    copyright_line = next(line for line in lines if line.startswith("Copyright (c)"))
    start = next(i for i, line in enumerate(lines) if line.startswith("Permission is hereby granted"))
    end = next(i for i, line in enumerate(lines) if line.endswith("THE SOFTWARE."))
    return copyright_line, words("\n".join(lines[start:end + 1]))


class ThirdPartyNotices(unittest.TestCase):
    def setUp(self):
        self.notices = NOTICES.read_text(encoding="utf-8")

    def test_pjrc_encoder_notice_is_reproduced(self):
        copyright_line, permission = header_notice(ENCODER)
        self.assertIn(copyright_line, self.notices)
        self.assertIn(permission, words(self.notices))
        self.assertIn(str(ENCODER.relative_to(REPO)), self.notices)

    def test_portable_sketch_is_in_the_inventory(self):
        self.assertIn(f"`{PORTABLE_SKETCH}`", self.notices)
        self.assertIn("Juan Miguel Jimeno", (REPO / PORTABLE_SKETCH).read_text(encoding="utf-8"))


if __name__ == "__main__":
    unittest.main()

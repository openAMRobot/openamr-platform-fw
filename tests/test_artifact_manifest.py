"""tools/ci/artifact_manifest.py: every distributed Teensy artifact has its own SHA256SUMS.

Run: python3 -m unittest discover -s tests -v
"""
import hashlib
import importlib.util
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
TOOL = REPO / "tools" / "ci" / "artifact_manifest.py"
WORKFLOWS = REPO / ".github" / "workflows"


def load_tool():
    spec = importlib.util.spec_from_file_location("artifact_manifest", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class ArtifactManifest(unittest.TestCase):
    def setUp(self):
        self.tool = load_tool()
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        for name in ("firmware.hex", "firmware.elf", "THIRD_PARTY_NOTICES.md", "LICENSE",
                     "LICENSE-Apache-2.0", "info.txt"):
            (self.dir / name).write_bytes(name.encode() * 3)

    def tearDown(self):
        self.tmp.cleanup()

    def test_lists_every_file_with_its_digest(self):
        self.assertEqual(self.tool.main(["x", str(self.dir)]), 0)
        lines = (self.dir / "SHA256SUMS").read_text().splitlines()
        names = sorted(p.name for p in self.dir.iterdir() if p.name != "SHA256SUMS")
        self.assertEqual([line.split("  ", 1)[1] for line in lines], names)
        for line in lines:
            value, name = line.split("  ", 1)
            self.assertEqual(value, hashlib.sha256((self.dir / name).read_bytes()).hexdigest())

    def test_missing_licence_text_fails(self):
        (self.dir / "LICENSE-Apache-2.0").unlink()
        with self.assertRaises(SystemExit):
            self.tool.main(["x", str(self.dir)])

    def test_tampered_or_extra_file_fails_verification(self):
        self.tool.main(["x", str(self.dir)])
        (self.dir / "firmware.hex").write_bytes(b"changed")
        with self.assertRaises(SystemExit):
            self.tool.verify_manifest(self.dir)
        self.tool.main(["x", str(self.dir)])
        (self.dir / "late.txt").write_text("not listed")
        with self.assertRaises(SystemExit):
            self.tool.verify_manifest(self.dir)

    def test_every_teensy_image_upload_runs_the_manifest(self):
        for name in ("firmware-teensy-gate-a.yml", "firmware-teensy-portable-zd.yml"):
            text = (WORKFLOWS / name).read_text()
            self.assertIn("tools/ci/artifact_manifest.py out", text, name)
            self.assertIn("path: out/", text, name)


if __name__ == "__main__":
    unittest.main()

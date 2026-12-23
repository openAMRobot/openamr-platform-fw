#!/usr/bin/env python3
"""Write SHA256SUMS into one artifact directory and verify it.

Every regular file in the directory is listed (sha256sum format, sorted), and
the licence texts that must travel with a Teensy image have to be present.
Usage: artifact_manifest.py <dir>
"""

from __future__ import annotations

import hashlib
import sys
from pathlib import Path

MANIFEST = "SHA256SUMS"
REQUIRED = ("THIRD_PARTY_NOTICES.md", "LICENSE", "LICENSE-Apache-2.0")


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 16), b""):
            h.update(block)
    return h.hexdigest()


def write_manifest(directory: Path) -> list[str]:
    files = sorted(p for p in directory.iterdir() if p.is_file() and p.name != MANIFEST)
    missing = [name for name in REQUIRED if not (directory / name).is_file()]
    if missing:
        raise SystemExit(f"{directory}: missing {', '.join(missing)}")
    if not any(p.suffix == ".hex" for p in files):
        raise SystemExit(f"{directory}: no .hex image")
    lines = [f"{digest(p)}  {p.name}" for p in files]
    (directory / MANIFEST).write_text("\n".join(lines) + "\n", encoding="utf-8")
    return lines


def verify_manifest(directory: Path) -> None:
    listed = {}
    for line in (directory / MANIFEST).read_text(encoding="utf-8").splitlines():
        value, name = line.split("  ", 1)
        listed[name] = value
    present = {p.name for p in directory.iterdir() if p.is_file() and p.name != MANIFEST}
    if set(listed) != present:
        raise SystemExit(f"{directory}: {MANIFEST} does not list exactly the files present")
    for name, value in listed.items():
        if digest(directory / name) != value:
            raise SystemExit(f"{directory}: {name} does not match {MANIFEST}")


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print(__doc__, file=sys.stderr)
        return 2
    directory = Path(argv[1])
    lines = write_manifest(directory)
    verify_manifest(directory)
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))

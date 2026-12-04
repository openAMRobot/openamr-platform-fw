#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check board profile inputs and linked Release evidence."""

import argparse
import json
from pathlib import Path
import re
import shlex
import subprocess
import sys


PROFILES = {
    "zltech_canopen": ("app_drive.c", "zlac_backend.c", "oamr_zlac_backend_ops"),
    "zd_pwm_encoder": ("app_drive_zd.c", "zd_pwm_encoder_backend.c", "oamr_zd_pwm_encoder_ops"),
}
TEST_INPUT = re.compile(r"(test[_-]?permit|test[_-]?provider|fake[_-]?counters?)", re.I)


def check(profile, commands, link_map, symbols):
    errors = []
    expected = PROFILES[profile]
    excluded = next(value for key, value in PROFILES.items() if key != profile)
    sources = {Path(entry["file"]).name for entry in commands}
    argv = [arg for entry in commands
            for arg in (entry.get("arguments") or shlex.split(entry["command"]))]
    for source in expected[:2]:
        if source not in sources or f"{source}.obj" not in link_map:
            errors.append(f"missing expected compile/map entry for {source}")
    for source in excluded[:2]:
        if source in sources or f"{source}.obj" in link_map:
            errors.append(f"unexpected backend source {source}")
    if expected[2] not in symbols.split() or excluded[2] in symbols.split():
        errors.append("linked backend symbols do not match the selected profile")
    for value in [*sources, *(arg for arg in argv if arg.startswith("-D"))]:
        if TEST_INPUT.search(value):
            errors.append(f"test behavior in build inputs: {value}")
    for line in (link_map + "\n" + symbols).splitlines():
        if TEST_INPUT.search(line):
            errors.append(f"test behavior in link evidence: {line.strip()}")
    return errors


def check_qualification(profile, manifest):
    if manifest.get("drive_profile") != profile:
        return ["build manifest profile does not match the requested qualification"]
    pending = manifest.get("unconfirmed_required")
    if not isinstance(pending, list):
        return ["build manifest is missing required calibration status"]
    if pending:
        return ["unconfirmed required calibration: " + ", ".join(pending)]
    if manifest.get("build_mode") != "production_qualified":
        return ["build manifest does not declare production qualification"]
    return []


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=PROFILES)
    parser.add_argument("build_dir", type=Path)
    parser.add_argument("--qualify-production", action="store_true",
                        help="also require an approved fitted-calibration manifest")
    args = parser.parse_args()
    build = args.build_dir
    commands = json.loads((build / "compile_commands.json").read_text())
    link_map = (build / "OpenAMRobot.map").read_text()
    symbols = subprocess.check_output(
        ["arm-none-eabi-nm", str(build / "OpenAMRobot.elf")], text=True)
    errors = check(args.profile, commands, link_map, symbols)
    if args.qualify_production:
        manifest = build / "build-profile.json"
        if manifest.is_file():
            errors.extend(check_qualification(args.profile, json.loads(manifest.read_text())))
        else:
            errors.append(f"missing production qualification manifest: {manifest}")
    for error in errors:
        print(error, file=sys.stderr)
    return int(bool(errors))


if __name__ == "__main__":
    sys.exit(main())

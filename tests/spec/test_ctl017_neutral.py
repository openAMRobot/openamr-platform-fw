# SPDX-License-Identifier: MIT
"""CTL-017 is a CANopen node (0x10) defined by the contract of openamr-upperbody-fw, not by a microcontroller.

The controller board of the lift may change (stock, a different Nucleo): nothing on the H723 side may depend on it. This test keeps the model of
CTL-017, the lift link code, the lift Robot suite and the lift design document free of any part number or board name of the lift controller.
Test oracle, not a safety function.
"""
import pathlib
import re

ROOT = pathlib.Path(__file__).resolve().parents[2]
FILES = [
    ROOT / "tests" / "renode" / "models" / "OamrCtl017Model.cs",
    ROOT / "tests" / "renode" / "models" / "OamrArmFeeder.cs",
    ROOT / "tests" / "renode" / "robot" / "oamr_lift_permit.robot",
    ROOT / "docs" / "safety" / "h723-lift-permit.md",
    ROOT / "boards" / "stm32" / "OpenAMRobot" / "Config" / "oamr_lift_config.h",
    ROOT / "boards" / "stm32" / "OpenAMRobot" / "App" / "Src" / "board_lift.c",
    ROOT / "boards" / "stm32" / "OpenAMRobot" / "App" / "Src" / "board_can3.c",
]
FILES += sorted((ROOT / "firmware" / "lift_link").rglob("*.[ch]"))
FILES += sorted((ROOT / "firmware" / "safety").rglob("*.[ch]"))
# STM32G4 parts (G431, G474, G491 ...) and Nucleo-G boards: the lift controller's, never the H723's.
PART = re.compile(r"STM32G|\bG4[0-9]{2}[A-Z]{0,2}\b|NUCLEO[-_ ]?G", re.IGNORECASE)


def test_the_files_exist():
    missing = [str(f.relative_to(ROOT)) for f in FILES if not f.is_file()]
    assert not missing, missing
    assert len(FILES) >= 10


def test_no_lift_controller_part_is_named():
    hits = []
    for f in FILES:
        for n, line in enumerate(f.read_text(encoding="utf-8", errors="replace").splitlines(), 1):
            if PART.search(line):
                hits.append("%s:%d: %s" % (f.relative_to(ROOT), n, line.strip()[:100]))
    assert not hits, "the lift controller board must not be named on the H723 side:\n" + "\n".join(hits)


def test_the_pattern_sees_what_it_should():
    for name in ("G474RE", "NUCLEO-G491RE", "STM32G474", "Nucleo G491", "g431"):
        assert PART.search(name), name
    for name in ("STM32H723", "NUCLEO-H723ZG", "FDCAN3", "0x410", "CAN G"):
        assert not PART.search(name), name

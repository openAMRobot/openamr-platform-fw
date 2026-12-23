#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the IWDG1 debug-halt policy in a linked image (independent firmware audit, 19 Dec spot-check, option B).

The IWDG1 stops counting while a debugger halts the core only in a Debug build; a Release build explicitly
clears the freeze bit (DBGMCU_APB4FZ1.DBG_IWDG1, bit 18, which survives a system reset and may have been set by an
earlier debug session). board_watchdog_configure_debug_halt() does either in one read-modify-write; this script
looks at the instruction in the image:

  Debug    an ORR of 0x40000 (262144): freeze
  Release  a BIC of 0x40000 (262144): unfreeze, and no ORR of it
Usage: check_iwdg_freeze.py --preset Debug|Release [--objdump arm-none-eabi-objdump] ELF
"""
import argparse
import re
import subprocess
import sys

FUNCTION = "board_watchdog_configure_debug_halt"
BIT = 1 << 18
HEADER_RE = re.compile(r"^([0-9a-f]+) <([^>]+)>:\s*$")
LINE_RE = re.compile(r"^\s*([0-9a-f]+):\s+(\S+)(?:\s+(.*))?$")


def function_lines(text, name):
    lines = text.splitlines()
    for i, line in enumerate(lines):
        m = HEADER_RE.match(line)
        if m and m.group(2) == name:
            out = []
            for l in lines[i + 1:]:
                if not l.strip() or HEADER_RE.match(l):
                    break
                m2 = LINE_RE.match(l)
                if m2:
                    out.append((m2.group(2), (m2.group(3) or "").partition("@")[0].strip()))
            return out
    return None


def immediates(ops):
    return [int(v) for v in re.findall(r"#(\d+)", ops)]


def check(text, preset):
    insns = function_lines(text, FUNCTION)
    if insns is None:
        return ["%s not found in the image" % FUNCTION]
    orr = [i for i in insns if re.match(r"^orr(\.\w+)?$", i[0]) and BIT in immediates(i[1])]
    bic = [i for i in insns if re.match(r"^bic(\.\w+)?$", i[0]) and BIT in immediates(i[1])]
    errors = []
    if preset == "Debug":
        if not orr:
            errors.append("Debug: no ORR of 0x40000 (the freeze) in %s" % FUNCTION)
        if bic:
            errors.append("Debug: a BIC of 0x40000 (an unfreeze) in %s" % FUNCTION)
    elif preset == "Release":
        if not bic:
            errors.append("Release: no BIC of 0x40000 (the explicit unfreeze) in %s" % FUNCTION)
        if orr:
            errors.append("Release: an ORR of 0x40000 (a freeze) in %s" % FUNCTION)
    else:
        errors.append("unknown preset " + preset)
    return errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--preset", required=True, choices=["Debug", "Release"])
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("elf")
    args = ap.parse_args()
    text = subprocess.run([args.objdump, "-d", "--no-show-raw-insn", args.elf], capture_output=True, text=True, check=True).stdout
    errors = check(text, args.preset)
    for e in errors:
        print("ERROR %s: %s" % (args.elf, e))
    if not errors:
        print("OK %s: IWDG1 debug-halt policy of the %s build is in the image" % (args.elf, args.preset))
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check that the code that runs before the regulator is ready writes no RAM.

RM0468 (Rev 3) section 6.4.1 allows no RAM write in Run* mode until PWR_CSR1.ACTVOSRDY is set
(independent firmware audit, 19 Dec spot-check). Reset_Handler calls ExitRun0Mode first, so in every
linked image (Debug and Release) this script disassembles

  * Reset_Handler up to its call of ExitRun0Mode: no store, no push, and
  * ExitRun0Mode: no push or pop, no call, no store except the two device-register stores
    (PWR_CR3 at 0x5802480C and SCB_AIRCR at 0xE000ED0C), where the base register of a store must
    come from a flash literal so that the address is known.

A C version of ExitRun0Mode passes in a -Os build where the optimiser inlines its callees and fails in -O0,
which is why the function is naked assembly and why every linked configuration is checked.
Usage: check_early_boot.py [--objdump arm-none-eabi-objdump] [--header oamr_early_boot.h] ELF...
"""
import argparse
import re
import subprocess
import sys

ALLOWED_STORE_ADDRESSES = {0x5802480C: "PWR_CR3", 0xE000ED0C: "SCB_AIRCR"}
STORE_RE = re.compile(r"^(str\w*|stm\w*|stl\w*|stc\w*|push|vpush|vstr|vstm\w*)(\.[wn])?$")
CALL_RE = re.compile(r"^(bl|blx)(\.[wn])?$")
LINE_RE = re.compile(r"^\s*([0-9a-f]+):\s+(\S+)(?:\s+(.*))?$")
HEADER_RE = re.compile(r"^([0-9a-f]+) <([^>]+)>:\s*$")
NON_WRITING = re.compile(r"^(cmp|cmn|tst|teq|b\w*|bx|blx|dsb|dmb|isb|nop|str\w*|stm\w*|push|vpush|vstr|vstm\w*|cpsi\w*|svc|bkpt)(\.[wn])?$")


def parse_function(text, name):
    """Return the list of (address, mnemonic, operands, comment) of function name, or None."""
    lines = text.splitlines()
    start = None
    for i, line in enumerate(lines):
        m = HEADER_RE.match(line)
        if m and m.group(2) == name:
            start = i + 1
            break
    if start is None:
        return None
    out = []
    for line in lines[start:]:
        if not line.strip() or HEADER_RE.match(line):
            break
        m = LINE_RE.match(line)
        if not m:
            continue
        addr, mnem, rest = int(m.group(1), 16), m.group(2), (m.group(3) or "")
        ops, _, comment = rest.partition("@")
        out.append((addr, mnem, ops.strip(), comment.strip()))
    return out


def literal_pool(insns):
    pool = {}
    for addr, mnem, ops, _c in insns:
        if mnem == ".word":
            try:
                pool[addr] = int(ops.split()[0], 16)
            except (ValueError, IndexError):
                pass
    return pool


def literal_target(comment):
    m = re.match(r"\(?\s*([0-9a-f]+)", comment)
    return int(m.group(1), 16) if m else None


BRANCH_RE = re.compile(r"^(b|b[a-z]{2})(\.[wn])?$")
BRANCH_TARGET_RE = re.compile(r"^[0-9a-f]+ <([^>+]+)")


def check_exit_run0mode(insns, expected_reads=None, name="ExitRun0Mode"):
    errors = []
    pool = literal_pool(insns)
    known = {}
    stores = set()
    saw_return = False
    reads_literal = False
    for addr, mnem, ops, comment in insns:
        if mnem.startswith("."):
            continue
        if re.match(r"^(push|pop)(\.[wn])?$", mnem) or mnem.startswith("vpush") or mnem.startswith("vpop"):
            errors.append("%x: %s %s: the pre-ready path must not use the stack" % (addr, mnem, ops))
        if CALL_RE.match(mnem):
            errors.append("%x: %s %s: the pre-ready path must not call" % (addr, mnem, ops))
        elif BRANCH_RE.match(mnem) and mnem not in ("bx", "bxns"):
            t = BRANCH_TARGET_RE.match(ops)
            if t and t.group(1) != name:
                errors.append("%x: %s %s: the pre-ready path must not call (a branch out of %s is a tail call)" % (addr, mnem, ops, name))
        if mnem.startswith("bx") and ops.strip() == "lr":
            saw_return = True
        m = re.match(r"^(r\d+|sp|lr)\s*,\s*\[pc", ops)
        if mnem.startswith("ldr") and m:
            target = literal_target(comment)
            if target in pool:
                known[m.group(1)] = pool[target]
                if expected_reads is not None and pool[target] == expected_reads:
                    reads_literal = True
            else:
                known.pop(m.group(1), None)
            continue
        if STORE_RE.match(mnem) and not re.match(r"^(push|vpush)", mnem):
            sm = re.match(r"^(r\d+|sp|lr)(?:\s*,\s*(r\d+|sp|lr))?\s*,\s*\[(r\d+|sp|lr)(?:\s*,\s*#?(-?\d+))?\]", ops)
            if not sm or not mnem.startswith("str") or mnem.startswith(("strex", "strd")):
                errors.append("%x: %s %s: a store the checker cannot place" % (addr, mnem, ops))
                continue
            base, off = sm.group(3), int(sm.group(4) or 0)
            if base not in known:
                errors.append("%x: %s %s: store through %s, whose value is not a flash literal" % (addr, mnem, ops, base))
                continue
            target = known[base] + off
            if target not in ALLOWED_STORE_ADDRESSES:
                errors.append("%x: %s %s: store to 0x%08X, which is not PWR_CR3 or SCB_AIRCR" % (addr, mnem, ops, target))
            else:
                stores.add(ALLOWED_STORE_ADDRESSES[target])
            continue
        first = re.match(r"^(r\d+|sp|lr)\b", ops)
        if first and not NON_WRITING.match(mnem):
            known.pop(first.group(1), None)
    if stores != {"PWR_CR3", "SCB_AIRCR"}:
        errors.append("expected exactly the stores to PWR_CR3 and SCB_AIRCR, found %s" % sorted(stores))
    if not saw_return:
        errors.append("no return (bx lr) found")
    if expected_reads is not None and not reads_literal:
        errors.append("the read count %d (OAMR_EARLY_PWR_READY_MAX_READS) is not among the function's literals" % expected_reads)
    return errors


def check_reset_handler(insns):
    errors = []
    found = False
    for addr, mnem, ops, comment in insns:
        if CALL_RE.match(mnem) and "ExitRun0Mode" in ops + " " + comment:
            found = True
            break
        if STORE_RE.match(mnem) or re.match(r"^(push|pop)", mnem):
            errors.append("%x: %s %s: Reset_Handler writes memory before it calls ExitRun0Mode" % (addr, mnem, ops))
    if not found:
        errors.append("Reset_Handler does not call ExitRun0Mode (first)")
    return errors


def check_listing(text, expected_reads=None):
    errors = []
    reset = parse_function(text, "Reset_Handler")
    if reset is None:
        errors.append("Reset_Handler not found")
    else:
        errors += check_reset_handler(reset)
    exit_run0 = parse_function(text, "ExitRun0Mode")
    if exit_run0 is None:
        errors.append("ExitRun0Mode not found")
    else:
        errors += check_exit_run0mode(exit_run0, expected_reads)
    return errors


def header_reads(path):
    for line in open(path):
        m = re.match(r"#define\s+OAMR_EARLY_PWR_READY_MAX_READS\s+(\d+)", line)
        if m:
            return int(m.group(1))
    sys.exit("OAMR_EARLY_PWR_READY_MAX_READS not found in " + path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    ap.add_argument("--header", help="oamr_early_boot.h, to check the read count literal")
    ap.add_argument("elf", nargs="+")
    args = ap.parse_args()
    reads = header_reads(args.header) if args.header else None
    ok = True
    for elf in args.elf:
        text = subprocess.run([args.objdump, "-d", "--no-show-raw-insn", elf], capture_output=True, text=True, check=True).stdout
        errors = check_listing(text, reads)
        if errors:
            ok = False
            for e in errors:
                print("ERROR %s: %s" % (elf, e))
        else:
            print("OK %s: the path before ACTVOSRDY has no stack use and no store but PWR_CR3 and SCB_AIRCR" % elf)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

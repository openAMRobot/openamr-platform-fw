#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check that the code that runs before the regulator is ready writes no RAM, FAILING CLOSED.

RM0468 (Rev 3) section 6.4.1 allows no RAM write in Run* mode until PWR_CSR1.ACTVOSRDY is set
(independent firmware audit, 19 Dec spot-check and 19 Dec round-4 spot-check). In every linked image (Debug and
Release) this script disassembles

  * Reset_Handler and requires its EXACT reset prefix: the first instruction loads SP from a flash literal, the
    second is the call of ExitRun0Mode. Nothing else runs before it, whatever follows.
  * ExitRun0Mode and accepts ONLY instructions on an explicit allow-list: register moves and arithmetic, compares,
    conditional and unconditional branches whose target is inside the function, barriers, WFI/WFE, one return
    (bx lr), and loads and stores of the form [base, #offset] with no writeback, no post-index, no register
    offset and no stack, whose base register holds a flash-literal constant on EVERY path that reaches the
    instruction (a forward data-flow over the control-flow graph, not a linear scan), and whose effective address is on
    a short list of device registers. Anything else is an error: an unknown mnemonic, a push or pop, a call, an
    indirect branch, a stack operand, an address that is not listed.

LIMIT OF "FAIL CLOSED" (independent firmware audit, 20 Dec round-5 closing check). It holds for the instructions this script
DECODES, not for arbitrary future images. The script reads objdump text: it skips listing lines it cannot parse, drops the
dotted data directives (.word, .short, ...) from the code, builds each fall-through from the next RETAINED instruction, and does not
verify that the executable bytes of a fall-through, or of the two instructions of the reset prefix, are contiguous (an instruction
that objdump does not print as a line, or a gap that holds other code, would not be seen). The checks of the two real images and
the unit-test listings do not establish that broader property. It is a check of this build with GNU Arm 13.2.rel1, not a proof of the
bytes that run.

An earlier version looked for known-bad patterns and let a bl in Reset_Handler before the call, a bx r4, a stack
load and a writeback store through (the audit's four bypasses of the real binaries' shape). A C version of ExitRun0Mode
passes in a -Os build where the optimiser inlines its callees and fails in -O0, which is why the function is naked assembly
and why every linked configuration is checked.
Usage: check_early_boot.py [--objdump arm-none-eabi-objdump] [--header oamr_early_boot.h] ELF...
"""
import argparse
import re
import subprocess
import sys

# Device registers the early path may read and write, with the reason. Every other address is an error.
LOAD_ADDRESSES = {
    0x58024800: "PWR_CR1",
    0x58024804: "PWR_CSR1",
    0x5802480C: "PWR_CR3",
    0x580244D0: "RCC_RSR",
    0x58004050: "RTC_BKP0R",
}
STORE_ADDRESSES = {
    0x58024800: "PWR_CR1",
    0x5802480C: "PWR_CR3",
    0x580244D0: "RCC_RSR",
    0x58004050: "RTC_BKP0R",
    0xE000ED0C: "SCB_AIRCR",
}
# What the early path does: LDOEN, the retry count (with DBP), the park (RMVF) and the reset request.
REQUIRED_STORES = {"PWR_CR1", "PWR_CR3", "RCC_RSR", "RTC_BKP0R", "SCB_AIRCR"}
RESET_SP_TOP = 0x20020000

LINE_RE = re.compile(r"^\s*([0-9a-f]+):\s+(\S+)(?:\s+(.*))?$")
HEADER_RE = re.compile(r"^([0-9a-f]+) <([^>]+)>:\s*$")
REG = r"(?:r\d+|sp|lr|pc)"
CONDS = "eq|ne|cs|hs|cc|lo|mi|pl|vs|vc|hi|ls|ge|lt|gt|le"
COND_BRANCH_RE = re.compile(r"^b(?:%s)$" % CONDS)
ARITH = {"add", "adds", "sub", "subs", "orr", "orrs", "eor", "eors", "and", "ands", "bic", "bics",
         "lsl", "lsls", "lsr", "lsrs", "asr", "asrs", "mov", "movs", "mvn", "mvns"}
COMPARE = {"cmp", "cmn", "tst", "teq"}
BARRIER = {"nop", "dsb", "isb", "dmb", "wfi", "wfe"}
GPR_RE = re.compile(r"^r(\d+)$")


def normalise(mnemonic):
    return re.sub(r"\.(w|n)$", "", mnemonic)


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


def literal_pool(text):
    """Every data word of the listing by address: the pool words of Reset_Handler sit under a label of their own in the
    listing (LoopForever), outside the function the loader is parsing."""
    pool = {}
    for line in text.splitlines():
        m = LINE_RE.match(line)
        if m and m.group(2) == ".word":
            try:
                pool[int(m.group(1), 16)] = int((m.group(3) or "").split()[0], 16)
            except (ValueError, IndexError):
                pass
    return pool


def literal_target(comment):
    m = re.match(r"\(?\s*([0-9a-f]+)", comment)
    return int(m.group(1), 16) if m else None


def is_gpr(name):
    m = GPR_RE.match(name)
    return m is not None and int(m.group(1)) <= 12


def split_operands(ops):
    """Split on commas that are not inside [ ]."""
    parts, depth, cur = [], 0, ""
    for ch in ops:
        if ch == "[":
            depth += 1
        elif ch == "]":
            depth -= 1
        if ch == "," and depth == 0:
            parts.append(cur.strip())
            cur = ""
        else:
            cur += ch
    if cur.strip():
        parts.append(cur.strip())
    return parts


def parse_memory_operand(text):
    """[rB], [rB, #imm] -> (base, imm). Anything with writeback (!), post-index, a register offset, a shift or a
    negative-or-odd form is None."""
    m = re.match(r"^\[\s*(r\d+)\s*(?:,\s*#(-?(?:0x[0-9a-f]+|\d+))\s*)?\]$", text)
    if not m:
        return None
    return m.group(1), int(m.group(2), 0) if m.group(2) else 0


def code_only(insns):
    return [i for i in insns if not i[1].startswith(".")]


def branch_target(ops):
    m = re.match(r"^([0-9a-f]+)\b", ops.strip())
    return int(m.group(1), 16) if m else None


def check_exit_run0mode(insns, pool, expected_reads=None, name="ExitRun0Mode"):
    errors = []
    code = code_only(insns)
    if not code:
        return ["%s has no instructions" % name]
    index_of = {addr: i for i, (addr, _m, _o, _c) in enumerate(code)}
    succ = [None] * len(code)
    # state transfer is computed after the structural pass, which also produces the successors
    for i, (addr, mnem0, ops, comment) in enumerate(code):
        mnem = normalise(mnem0)
        where = "%x: %s %s" % (addr, mnem0, ops)
        regs = re.findall(r"\b(r\d+|sp|lr|pc)\b", ops)
        if mnem in ("push", "pop") or mnem.startswith(("vpush", "vpop", "ldm", "stm")):
            errors.append("%s: the pre-ready path must not use the stack" % where)
            succ[i] = [i + 1]
            continue
        if mnem in ("bl", "blx"):
            errors.append("%s: the pre-ready path must not call" % where)
            succ[i] = []
            continue
        if mnem == "bx":
            if ops.strip() != "lr":
                errors.append("%s: an indirect branch is not allowed in the pre-ready path (only bx lr)" % where)
            succ[i] = []
            continue
        if mnem == "b" or COND_BRANCH_RE.match(mnem) or mnem in ("cbz", "cbnz"):
            target = branch_target(split_operands(ops)[-1]) if ops.strip() else None
            if target is None or target not in index_of:
                tm = re.search(r"<([^>+]+)", ops)
                if tm and tm.group(1) != name:
                    errors.append("%s: the pre-ready path must not call (a branch out of %s is a tail call)" % (where, name))
                else:
                    errors.append("%s: a branch whose target is not an instruction of %s" % (where, name))
                succ[i] = [i + 1] if mnem != "b" else []
                continue
            if mnem == "b":
                succ[i] = [index_of[target]]
            else:
                succ[i] = [index_of[target], i + 1]
            if mnem in ("cbz", "cbnz") and not (regs and is_gpr(regs[0])):
                errors.append("%s: not a register compare-and-branch" % where)
            continue
        succ[i] = [i + 1]
        if mnem in BARRIER:
            continue
        if any(not is_gpr(r) for r in regs) and not (mnem == "ldr" and re.match(r"^\s*r\d+\s*,\s*\[pc,\s*#\d+\]\s*$", ops)):
            errors.append("%s: sp, lr and pc are not allowed as operands here" % where)
            continue
        if mnem == "ldr" or mnem == "str":
            parts = split_operands(ops)
            if len(parts) != 2 or not is_gpr(parts[0]):
                errors.append("%s: a load or store form the checker does not allow" % where)
                continue
            if mnem == "ldr" and re.match(r"^\[pc,\s*#\d+\]$", parts[1]):
                if literal_target(comment) not in pool:
                    errors.append("%s: a literal load whose pool word is not in the function" % where)
                continue
            if parse_memory_operand(parts[1]) is None:
                errors.append("%s: a load or store form the checker does not allow (writeback, post-index, register offset or sp)" % where)
            continue
        if mnem in COMPARE or mnem in ARITH:
            parts = split_operands(ops)
            if not parts or not all((is_gpr(p) or re.match(r"^#-?(?:0x[0-9a-f]+|\d+)$", p)) for p in parts):
                errors.append("%s: an operand form the checker does not allow" % where)
            elif mnem in ARITH and not is_gpr(parts[0]):
                errors.append("%s: a destination that is not a general register" % where)
            continue
        errors.append("%s: an instruction that is not on the allow-list of the pre-ready path" % where)
    last = normalise(code[-1][1])
    if not (last == "b" or (last == "bx" and code[-1][2].strip() == "lr")):
        errors.append("%x: the function can fall off its end (%s)" % (code[-1][0], last))
    for i, s in enumerate(succ):
        for t in s or []:
            if t >= len(code):
                errors.append("%x: control flows past the last instruction" % code[i][0])
    if errors:
        return errors

    # Forward data-flow: register -> constant (flash literal) or None, merged across paths.
    states = [None] * len(code)

    def merge(a, b):
        if a is None:
            return dict(b)
        return {r: (a.get(r) if a.get(r) == b.get(r) else None) for r in set(a) | set(b)}

    states[0] = {}
    work = [0]
    guard = 0
    while work:
        guard += 1
        if guard > 100000:
            return ["the data-flow did not settle"]
        i = work.pop()
        addr, mnem0, ops, comment = code[i]
        mnem = normalise(mnem0)
        st = dict(states[i])
        parts = split_operands(ops)
        if mnem == "ldr":
            if re.match(r"^\[pc,\s*#\d+\]$", parts[1]):
                st[parts[0]] = pool[literal_target(comment)]
            else:
                st[parts[0]] = None
        elif mnem in ARITH:
            st[parts[0]] = None
        for t in succ[i]:
            new = merge(states[t], st)
            if states[t] is None or new != states[t]:
                states[t] = new
                work.append(t)

    stores = set()
    reads_literal = False
    saw_return = False
    for i, (addr, mnem0, ops, comment) in enumerate(code):
        mnem = normalise(mnem0)
        where = "%x: %s %s" % (addr, mnem0, ops)
        if states[i] is None:
            errors.append("%s: unreachable code in the pre-ready path" % where)
            continue
        if mnem == "bx":
            saw_return = True
        if mnem == "ldr" and re.search(r"\[pc", ops):
            value = pool[literal_target(comment)]
            if expected_reads is not None and value == expected_reads:
                reads_literal = True
        if mnem in ("ldr", "str") and not re.search(r"\[pc", ops):
            parts = split_operands(ops)
            base, off = parse_memory_operand(parts[1])
            value = states[i].get(base)
            if value is None:
                errors.append("%s: %s through %s, whose value is not a flash literal on every path" %
                              (where, "store" if mnem == "str" else "load", base))
                continue
            target = value + off
            table = STORE_ADDRESSES if mnem == "str" else LOAD_ADDRESSES
            if target not in table:
                errors.append("%s: %s 0x%08X, which is not an allowed early-boot register (%s)" % (
                    where, "store to" if mnem == "str" else "load from", target, ", ".join(sorted(table.values()))))
            elif mnem == "str":
                stores.add(table[target])
    if not REQUIRED_STORES <= stores:
        errors.append("expected the stores %s, missing %s, found %s" % (sorted(REQUIRED_STORES), sorted(REQUIRED_STORES - stores), sorted(stores)))
    if not saw_return:
        errors.append("no return (bx lr) found")
    if expected_reads is not None and not reads_literal:
        errors.append("the read count %d (OAMR_EARLY_PWR_READY_MAX_READS) is not among the function's literals" % expected_reads)
    return errors


def check_reset_handler(insns, pool):
    """The exact reset prefix: SP from a flash literal, then the call of ExitRun0Mode. Nothing runs before it."""
    code = code_only(insns)
    errors = []
    if len(code) < 2:
        return ["Reset_Handler is shorter than its two-instruction prefix"]
    a0, m0, o0, c0 = code[0]
    ok_sp = normalise(m0) == "ldr" and re.match(r"^sp\s*,\s*\[pc,\s*#\d+\]$", o0) is not None
    if not ok_sp:
        errors.append("%x: %s %s: Reset_Handler must begin with the load of SP from a flash literal" % (a0, m0, o0))
    else:
        target = literal_target(c0)
        if target not in pool:
            errors.append("%x: the SP literal of Reset_Handler is not in the function" % a0)
        elif pool[target] != RESET_SP_TOP:
            errors.append("%x: Reset_Handler loads SP from 0x%08X, not the top of RAM 0x%08X" % (a0, pool[target], RESET_SP_TOP))
    a1, m1, o1, c1 = code[1]
    if not (normalise(m1) == "bl" and "<ExitRun0Mode>" in o1 + " " + c1):
        errors.append("%x: %s %s: the second instruction of Reset_Handler must be bl ExitRun0Mode (Reset_Handler does not call ExitRun0Mode first)" % (a1, m1, o1))
    return errors


def check_listing(text, expected_reads=None):
    errors = []
    pool = literal_pool(text)
    reset = parse_function(text, "Reset_Handler")
    if reset is None:
        errors.append("Reset_Handler not found")
    else:
        errors += check_reset_handler(reset, pool)
    exit_run0 = parse_function(text, "ExitRun0Mode")
    if exit_run0 is None:
        errors.append("ExitRun0Mode not found")
    else:
        errors += check_exit_run0mode(exit_run0, pool, expected_reads)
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
            print("OK %s: the path before ACTVOSRDY has the exact reset prefix, only allow-listed instructions and register accesses, no stack, no call" % elf)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

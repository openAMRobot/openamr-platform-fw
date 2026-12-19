#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Renode check of the regulator-ready wait before main (independent firmware audit, 18 Dec finding H4,
and 19 Dec spot-check).

Four scenarios on the real image (Debug or Release), with PWR_CSR1 (ACTVOSRDY, bit 13) under the test's
control and the RAM regions UNMAPPED until the flag is set, so that a RAM write before ACTVOSRDY, which
RM0468 section 6.4.1 forbids in Run* mode, is logged by Renode and fails the check:

  never-ready            the flag never comes: the core resets itself again and again, never reaches main(),
                         writes no RAM and touches no peripheral other than PWR (no RCC, no GPIO)
  ready-at-start         the flag is set, RAM mapped: boot goes on to main() once, no reset
  delayed-ready          the flag comes 0.5 ms (virtual) after reset: no RAM write before it, main() reached
  recovers-after-resets  the flag stays clear for several resets, then comes: no RAM write, main() reached
Exit status 0 only if every scenario behaves as stated.
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

CSR1 = "0x58024804"
READY = "0x2000"

# (name, RAM mapped from the start, steps before the flag is set, virtual seconds after it)
SCENARIOS = [
    ("never-ready", False, None, "0.2"),
    ("ready-at-start", True, "0", "0.02"),
    ("delayed-ready", False, "0.0005", "0.02"),
    ("recovers-after-resets", False, "0.12", "0.02"),
]

# The memory regions of STM32H723xG_flash.ld: ITCM, DTCM, RAM_D1 (AXI), SRAM1, SRAM2, RAM_D3 (SRAM4).
RAM_REGIONS = [(0x00000000, 0x10000), (0x20000000, 0x20000), (0x24000000, 0x50000),
               (0x30000000, 0x4000), (0x30004000, 0x4000), (0x38000000, 0x4000)]

UNMAPPED_RE = re.compile(r"(Read|Write)(?:Byte|Word|DoubleWord|QuadWord)\w* (?:from|to) non existing peripheral at 0x([0-9A-Fa-f]+)")


def in_ram(address):
    return any(start <= address < start + size for start, size in RAM_REGIONS)


def symbol(nm, elf, name):
    out = subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return "0x" + parts[0]
    sys.exit("symbol %s not found in %s" % (name, elf))


def build_script(elf, base_repl, ram_repl, reset_addr, main_addr):
    lines = ["using sysbus"]
    for name, ram_first, ready_after, run in SCENARIOS:
        mach = name.replace("-", "_")
        lines += [
            'mach create "%s"' % mach,
            # A reset (the SYSRESETREQ of the timeout) leaves the CPU's vector table offset at 0, where this model has
            # no memory (ITCM is unmapped on purpose); loading the image again points it at the flash, as the boot
            # address does on the silicon.
            "macro reset",
            '"""',
            "sysbus LoadELF @" + elf,
            '"""',
            "machine LoadPlatformDescription @" + base_repl,
        ]
        if ram_first:
            lines.append("machine LoadPlatformDescription @" + ram_repl)
        lines += [
            "sysbus LoadELF @" + elf,
            "sysbus.cpu AddHook %s \"print 'HOOK %s Reset_Handler'\"" % (reset_addr, mach),
            "sysbus.cpu AddHook %s \"print 'HOOK %s main'\"" % (main_addr, mach),
            'log "SCENARIO %s"' % name,
        ]
        if ready_after is not None:
            if ready_after != "0":
                lines.append('emulation RunFor "%s"' % ready_after)
                lines.append("machine LoadPlatformDescription @" + ram_repl)
            lines.append("sysbus WriteDoubleWord " + CSR1 + " " + READY)
        # The machine is removed so that it does not keep running while the next one is measured.
        lines += ['emulation RunFor "%s"' % run, 'log "END %s"' % name, 'mach rem "%s"' % mach]
    lines.append("quit")
    return "\n".join(lines) + "\n"


def parse(log):
    """Each scenario runs alone (its machine is removed at the end). Renode names the machine in a log line
    only while several exist, so an event is attributed to the machine named in the line if there is one and
    otherwise to the scenario that is running."""
    result = {}
    for name, _r, _a, _b in SCENARIOS:
        result[name] = {"reset_handler": 0, "main": 0, "ram_writes": [], "other_unmapped": [],
                        "sysresetreq": 0, "ran": False}
    by_machine = {name.replace("-", "_"): name for name, _r, _a, _b in SCENARIOS}
    current = None
    for line in log.splitlines():
        m = re.search(r"Script: SCENARIO (\S+)", line)
        if m and m.group(1) in result:
            current = m.group(1)
            result[current]["ran"] = True
            continue
        if re.search(r"Script: END \S+", line):
            current = None
            continue
        m = re.search(r"HOOK (\w+) (Reset_Handler|main)", line)
        if m and m.group(1) in by_machine:
            result[by_machine[m.group(1)]]["reset_handler" if m.group(2) == "Reset_Handler" else "main"] += 1
            continue
        m = re.search(r"\] (\w+)/", line)
        owner = by_machine.get(m.group(1)) if m else current
        if owner is None:
            continue
        u = UNMAPPED_RE.search(line)
        if u:
            address = int(u.group(2), 16)
            if in_ram(address):
                if u.group(1) == "Write":
                    result[owner]["ram_writes"].append(line.strip())
            else:
                result[owner]["other_unmapped"].append(line.strip())
        elif "SYSRESETREQ" in line:
            result[owner]["sysresetreq"] += 1
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode", required=True)
    ap.add_argument("--elf", required=True)
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--timeout", type=int, default=900)
    ap.add_argument("--keep", help="write the Renode log to this file")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    elf = os.path.abspath(args.elf)
    script = build_script(elf, os.path.join(here, "h723_pwr_model.repl"), os.path.join(here, "h723_ram.repl"),
                          symbol(args.nm, elf, "Reset_Handler"), symbol(args.nm, elf, "main"))
    with tempfile.TemporaryDirectory() as tmp:
        resc = os.path.join(tmp, "early_boot.resc")
        with open(resc, "w") as f:
            f.write(script)
        proc = subprocess.run([args.renode, "--disable-xwt", "--plain", "--console", resc],
                              capture_output=True, text=True, timeout=args.timeout)
    log = proc.stdout + proc.stderr
    if args.keep:
        with open(args.keep, "w") as f:
            f.write(log)
    got = parse(log)
    ok = True

    def check(cond, text):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + text)
        ok = ok and cond

    for name, _r, _a, _b in SCENARIOS:
        r = got.get(name)
        check(r is not None and r["ran"], name + ": scenario ran")
        if r is None or not r["ran"]:
            continue
        print("     %s: Reset_Handler x%d, main x%d, SYSRESETREQ x%d, RAM writes before ready %d, other unmapped accesses %d" %
              (name, r["reset_handler"], r["main"], r["sysresetreq"], len(r["ram_writes"]), len(r["other_unmapped"])))
    for name in ("never-ready", "delayed-ready", "recovers-after-resets"):
        r = got.get(name)
        if r is not None and r["ran"]:
            check(len(r["ram_writes"]) == 0, "%s: no pre-ready RAM write (RM0468 6.4.1)%s" % (
                name, "" if not r["ram_writes"] else ": " + r["ram_writes"][0][-110:]))
    n = got.get("never-ready")
    if n is not None and n["ran"]:
        check(n["main"] == 0, "never-ready: main() is never reached")
        check(n["reset_handler"] >= 3 and n["sysresetreq"] >= 2, "never-ready: the core resets itself repeatedly (bounded wait)")
        check(len(n["other_unmapped"]) == 0, "never-ready: no peripheral but PWR is touched (no clock bring-up)")
    s = got.get("ready-at-start")
    if s is not None and s["ran"]:
        check(s["main"] == 1 and s["reset_handler"] == 1 and s["sysresetreq"] == 0, "ready-at-start: one boot, main() reached, no reset")
    d = got.get("delayed-ready")
    if d is not None and d["ran"]:
        check(d["main"] == 1 and d["reset_handler"] == 1 and d["sysresetreq"] == 0, "delayed-ready: main() reached without a reset")
    c = got.get("recovers-after-resets")
    if c is not None and c["ran"]:
        check(c["sysresetreq"] >= 2 and c["main"] == 1, "recovers-after-resets: reset at least twice, then main() is reached")
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

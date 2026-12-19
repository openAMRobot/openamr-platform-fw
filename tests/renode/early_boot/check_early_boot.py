#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Renode check of the bounded regulator-ready wait (independent firmware audit, 18 Dec, finding H4).

Four scenarios on the real image, with PWR_CSR1 (ACTVOSRDY, bit 13) under the test's control:
  never-ready        the flag never comes: the core resets itself again and again, never reaches
                     main(), and never touches a peripheral other than PWR (no RCC, no GPIO)
  ready-at-start     the flag is set: boot goes on to main() once, no reset
  delayed-ready      the flag comes 0.5 ms (virtual) after reset, inside the bound: main() is reached
  recovers-after-resets  the flag stays clear for several resets, then comes: main() is reached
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

SCENARIOS = [
    ("never-ready", "", "0.2"),
    ("ready-at-start", "sysbus WriteDoubleWord " + CSR1 + " " + READY + "\n", "0.02"),
    ("delayed-ready", "RUN:0.0005\nsysbus WriteDoubleWord " + CSR1 + " " + READY + "\n", "0.02"),
    ("recovers-after-resets", "RUN:0.12\nsysbus WriteDoubleWord " + CSR1 + " " + READY + "\n", "0.02"),
]


def symbol(nm, elf, name):
    out = subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return "0x" + parts[0]
    sys.exit("symbol %s not found in %s" % (name, elf))


def build_script(elf, repl, reset_addr, main_addr):
    lines = ["using sysbus"]
    for name, pre, run in SCENARIOS:
        mach = name.replace("-", "_")
        lines += [
            'mach create "%s"' % mach,
            "machine LoadPlatformDescription @" + repl,
            "sysbus LoadELF @" + elf,
            "sysbus.cpu AddHook %s \"print 'HOOK %s Reset_Handler'\"" % (reset_addr, mach),
            "sysbus.cpu AddHook %s \"print 'HOOK %s main'\"" % (main_addr, mach),
            'log "SCENARIO %s"' % name,
        ]
        for step in pre.splitlines():
            if step.startswith("RUN:"):
                lines.append('emulation RunFor "%s"' % step[4:])
            else:
                lines.append(step)
        # The machine is removed so that it does not keep running while the next one is measured.
        lines += ['emulation RunFor "%s"' % run, 'log "END %s"' % name, 'mach rem "%s"' % mach]
    lines.append("quit")
    return "\n".join(lines) + "\n"


def parse(log):
    """Each scenario runs alone (its machine is removed at the end). Renode names the machine in
    a log line only while several exist, so an event is attributed to the machine named in the
    line if there is one and otherwise to the scenario that is running."""
    result = {}
    for name, _pre, _run in SCENARIOS:
        result[name] = {"reset_handler": 0, "main": 0, "unmapped": [], "sysresetreq": 0, "ran": False}
    by_machine = {name.replace("-", "_"): name for name, _pre, _run in SCENARIOS}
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
        if "non existing peripheral" in line:
            result[owner]["unmapped"].append(line.strip())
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

    elf = os.path.abspath(args.elf)
    repl = os.path.join(os.path.dirname(os.path.abspath(__file__)), "h723_pwr_model.repl")
    script = build_script(elf, repl, symbol(args.nm, elf, "Reset_Handler"), symbol(args.nm, elf, "main"))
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

    for name, _pre, _run in SCENARIOS:
        r = got.get(name)
        check(r is not None and r["ran"], name + ": scenario ran")
        if r is None or not r["ran"]:
            continue
        print("     %s: Reset_Handler x%d, main x%d, SYSRESETREQ x%d, unmapped accesses %d" %
              (name, r["reset_handler"], r["main"], r["sysresetreq"], len(r["unmapped"])))
    n = got.get("never-ready")
    if n is not None:
        check(n["main"] == 0, "never-ready: main() is never reached")
        check(n["reset_handler"] >= 3 and n["sysresetreq"] >= 2, "never-ready: the core resets itself repeatedly (bounded wait)")
        check(len(n["unmapped"]) == 0, "never-ready: no peripheral but PWR is touched (no clock bring-up)")
    s = got.get("ready-at-start")
    if s is not None:
        check(s["main"] == 1 and s["reset_handler"] == 1 and s["sysresetreq"] == 0, "ready-at-start: one boot, main() reached, no reset")
    d = got.get("delayed-ready")
    if d is not None:
        check(d["main"] == 1 and d["reset_handler"] == 1 and d["sysresetreq"] == 0, "delayed-ready: main() reached without a reset")
    c = got.get("recovers-after-resets")
    if c is not None:
        check(c["sysresetreq"] >= 2 and c["main"] == 1, "recovers-after-resets: reset at least twice, then main() is reached")
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Renode check of the regulator-ready wait before main (independent firmware audit, 18 Dec finding H4,
19 Dec spot-check and 19 Dec round-4 spot-check).

Scenarios on the real image (Debug or Release), with PWR_CSR1 (ACTVOSRDY, bit 13) under the test's control and the
RAM regions UNMAPPED until the flag is set, so that a RAM write before ACTVOSRDY, which RM0468 section 6.4.1 forbids
in Run* mode, is logged by Renode and fails the check. The retry count lives in RTC_BKP0R (0x58004050) and the
reset flags in RCC_RSR (0x580244D0), both plain memory that survives a machine reset; a hook at Reset_Handler sets
SFTRSTF in RCC_RSR at every entry but the first, as the silicon does after SYSRESETREQ (RM0468 Table 52).

  never-ready            the flag never comes: 3 failed waits, each ended by a reset, then the 4th entry PARKS: main()
                         is never reached, no RAM is written, no peripheral but PWR, RCC_RSR and RTC_BKP0R is
                         touched, and the machine does not reset again
  ready-at-start, delayed-ready    boot goes on to main() once, the count stays clear
  recovers-on-attempt-2/3          the flag comes during the 2nd (3rd) wait: main() is reached, the count is cleared
  parked-on-entry        the count is already 3 and the reset was a software one: park at once, without touching
                         PWR_CR3 and without looking at the flag
  external-reset-after-park        the same count, but the reset flags say pin reset (NRST or a power cycle): a
                         fresh sequence of 3 attempts, then park again
  pin-reset-clears-a-stale-count   a stale count and a ready regulator: main() is reached and the count is cleared
  garbage-in-the-count-register    the register holds a value that is not a count: it counts as 0
  count-register-not-writable      the register does not hold what is written (here: no RTC block at all): the loop
                         cannot be bounded by a count, so the first failed wait parks instead of resetting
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
RSR = 0x580244D0
BKP0R = 0x58004050
BOOT_COUNTER = 0x58024BF0   # a word of the PWR model block the test itself uses: boots seen so far
SFT = 0x01000000
PIN = 0x00400000
POR = 0x00800000
BOR = 0x00200000
RMVF = 0x00010000
MAGIC = 0x4F410000
GARBAGE = 0xDEADBEEF

# name, RAM mapped from the start, virtual time before the flag is set (None: never, "0": at start), virtual seconds
# of the run after it, initial RCC_RSR, initial RTC_BKP0R, RTC block present
Scenario = dict
SCENARIOS = [
    dict(name="never-ready", ram_first=False, ready_after=None, run="0.3", rsr=POR | PIN | BOR, bkp=0, rtc=True),
    dict(name="ready-at-start", ram_first=True, ready_after="0", run="0.02", rsr=POR | PIN | BOR, bkp=0, rtc=True),
    dict(name="delayed-ready", ram_first=False, ready_after="0.0005", run="0.02", rsr=POR | PIN | BOR, bkp=0, rtc=True),
    dict(name="recovers-on-attempt-2", ram_first=False, ready_after="0.045", run="0.02", rsr=POR | PIN | BOR, bkp=0, rtc=True),
    dict(name="recovers-on-attempt-3", ram_first=False, ready_after="0.075", run="0.02", rsr=POR | PIN | BOR, bkp=0, rtc=True),
    dict(name="parked-on-entry", ram_first=True, ready_after="0", run="0.1", rsr=SFT | PIN, bkp=MAGIC | 3, rtc=True),
    dict(name="external-reset-after-park", ram_first=False, ready_after=None, run="0.3", rsr=PIN, bkp=MAGIC | 3, rtc=True),
    dict(name="pin-reset-clears-a-stale-count", ram_first=True, ready_after="0", run="0.02", rsr=PIN, bkp=MAGIC | 3, rtc=True),
    dict(name="garbage-in-the-count-register", ram_first=False, ready_after=None, run="0.3", rsr=SFT | PIN, bkp=GARBAGE, rtc=True),
    dict(name="count-register-not-writable", ram_first=False, ready_after=None, run="0.15", rsr=POR | PIN | BOR, bkp=0, rtc=False),
]
NAMES = [s["name"] for s in SCENARIOS]

# The memory regions of STM32H723xG_flash.ld: ITCM, DTCM, RAM_D1 (AXI), SRAM1, SRAM2, RAM_D3 (SRAM4).
RAM_REGIONS = [(0x00000000, 0x10000), (0x20000000, 0x20000), (0x24000000, 0x50000),
               (0x30000000, 0x4000), (0x30004000, 0x4000), (0x38000000, 0x4000)]

# Words of the register blocks that the early path may change; every other word must still be zero after a run
# that never reached main() (SystemInit does write RCC).
PWR_ALLOWED = {0x000: "PWR_CR1 (DBP)", 0x004: "PWR_CSR1 (the test's flag)", 0x00C: "PWR_CR3 (LDOEN)", BOOT_COUNTER - 0x58024800: "the test's boot counter"}
RCC_ALLOWED = {RSR - 0x58024400: "RCC_RSR"}
RTC_ALLOWED = {BKP0R - 0x58004000: "RTC_BKP0R"}

# One entry of the Renode log. Renode may write one in the middle of a line printed by a hook or by the final dump
# ("H[12:07:35.5979] [INFO] m: Machine resumed.\nOOK m Reset_Handler"), so the printed markers are read from the
# output with the log entries taken out.
LOG_ENTRY_RE = re.compile(r"\[\d{2}:\d{2}:\d{2}\.\d+\] \[[A-Z]+\] [^\n]*\n?")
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


def reset_hook(mach):
    # Emulates what the silicon does at a system reset that the CPU requested: SFTRSTF is set (RM0468 Table 52). The
    # first entry is the power-on or pin reset the scenario starts from, whose flags the scenario has set itself.
    return ("print 'HOOK %s Reset_Handler'; b = machine.SystemBus; n = b.ReadDoubleWord(%d); "
            "b.WriteDoubleWord(%d, n + 1); "
            "(b.WriteDoubleWord(%d, b.ReadDoubleWord(%d) | %d) if n > 0 else None)"
            % (mach, BOOT_COUNTER, BOOT_COUNTER, RSR, RSR, SFT))


def dump_script(name, rtc):
    """One line of Python for the Monitor: prints the hook's boot counter, the count register, RCC_RSR and the offsets of
    every non-zero word of the PWR, RCC and RTC blocks, which is what the checks read back."""
    def nonzero(var, base):
        return "%s = ['%%X' %% (4 * i) for i in range(256) if b.ReadDoubleWord(0x%08X + 4 * i) != 0]" % (var, base)
    parts = ["b = monitor.Machine.SystemBus", nonzero("pwr", 0x58024800), nonzero("rcc", 0x58024400)]
    if rtc:
        parts += [nonzero("rtc", 0x58004000),
                  "print 'FINAL %s boots=0x%%08X bkp=0x%%08X rsr=0x%%08X pwr=%%s rcc=%%s rtc=%%s' %% (b.ReadDoubleWord(%d), b.ReadDoubleWord(%d), b.ReadDoubleWord(%d), ','.join(pwr), ','.join(rcc), ','.join(rtc))" % (name, BOOT_COUNTER, BKP0R, RSR)]
    else:
        parts += ["print 'FINAL %s boots=0x%%08X bkp=none rsr=0x%%08X pwr=%%s rcc=%%s rtc=none' %% (b.ReadDoubleWord(%d), b.ReadDoubleWord(%d), ','.join(pwr), ','.join(rcc))" % (name, BOOT_COUNTER, RSR)]
    return "; ".join(parts)


def build_script(elf, base_repl, ram_repl, reset_addr, main_addr, rtc_repl=None):
    rtc_repl = rtc_repl or os.path.join(os.path.dirname(base_repl), "h723_rtc_bkp.repl")
    lines = ["using sysbus"]
    for s in SCENARIOS:
        name = s["name"]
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
        if s["rtc"]:
            lines.append("machine LoadPlatformDescription @" + rtc_repl)
        if s["ram_first"]:
            lines.append("machine LoadPlatformDescription @" + ram_repl)
        lines += [
            "sysbus LoadELF @" + elf,
            "sysbus WriteDoubleWord 0x%08X 0x%08X" % (RSR, s["rsr"]),
        ]
        if s["rtc"]:
            lines.append("sysbus WriteDoubleWord 0x%08X 0x%08X" % (BKP0R, s["bkp"]))
        lines += [
            "sysbus.cpu AddHook %s \"%s\"" % (reset_addr, reset_hook(mach)),
            "sysbus.cpu AddHook %s \"print 'HOOK %s main'\"" % (main_addr, mach),
            'log "SCENARIO %s"' % name,
        ]
        if s["ready_after"] is not None:
            if s["ready_after"] != "0":
                lines.append('emulation RunFor "%s"' % s["ready_after"])
                lines.append("machine LoadPlatformDescription @" + ram_repl)
            lines.append("sysbus WriteDoubleWord " + CSR1 + " " + READY)
        # The machine is removed so that it does not keep running while the next one is measured.
        lines += ['emulation RunFor "%s"' % s["run"], 'python "%s"' % dump_script(name, s["rtc"]),
                  'log "END %s"' % name, 'mach rem "%s"' % mach]
    lines.append("quit")
    return "\n".join(lines) + "\n"


def parse_words(text):
    return [int(w, 16) for w in text.split(",") if w]


def parse(log):
    """Each scenario runs alone (its machine is removed at the end). Renode names the machine in a log line
    only while several exist, so an event is attributed to the machine named in the line if there is one and
    otherwise to the scenario that is running. The Reset_Handler count is the boot counter that the reset hook keeps
    in the PWR model block, read in the final dump; the hook and dump lines are read with the log entries taken out."""
    result = {}
    for name in NAMES:
        result[name] = {"reset_handler": 0, "main": 0, "ram_writes": [], "other_unmapped": [],
                        "sysresetreq": 0, "ran": False, "final": None}
    by_machine = {name.replace("-", "_"): name for name in NAMES}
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
        if re.search(r"HOOK \w+ (Reset_Handler|main)|FINAL \S+ boots=", line):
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
                result[owner]["other_unmapped"].append((address, line.strip()))
        elif "SYSRESETREQ" in line:
            result[owner]["sysresetreq"] += 1
    printed = LOG_ENTRY_RE.sub("", log)
    for m in re.finditer(r"HOOK (\w+) (Reset_Handler|main)\b", printed):
        if m.group(1) in by_machine:
            result[by_machine[m.group(1)]]["reset_handler" if m.group(2) == "Reset_Handler" else "main"] += 1
    for m in re.finditer(r"FINAL (\S+) boots=0x([0-9A-Fa-f]+) bkp=(0x[0-9A-Fa-f]+|none) rsr=0x([0-9A-Fa-f]+) pwr=(\S*) rcc=(\S*) rtc=(\S*)", printed):
        if m.group(1) in result:
            result[m.group(1)]["final"] = {
                "boots": int(m.group(2), 16),
                "bkp": None if m.group(3) == "none" else int(m.group(3), 16),
                "rsr": int(m.group(4), 16),
                "pwr": parse_words(m.group(5)),
                "rcc": parse_words(m.group(6)),
                "rtc": None if m.group(7) == "none" else parse_words(m.group(7)),
            }
            result[m.group(1)]["reset_handler"] = int(m.group(2), 16)
    return result


def unexpected_words(words, allowed):
    return sorted(w for w in words if w not in allowed)


def evaluate(got, say):
    """Applies the expectations of every scenario to what parse() found; say(ok, text) reports one check."""
    for name in NAMES:
        r = got.get(name)
        say(r is not None and r["ran"], name + ": scenario ran")
        if r is None or not r["ran"]:
            continue
        f = r["final"] or {}
        print("     %s: Reset_Handler x%d, main x%d, SYSRESETREQ x%d, RAM writes before ready %d, unmapped accesses %d, count register %s, RCC_RSR %s" %
              (name, r["reset_handler"], r["main"], r["sysresetreq"], len(r["ram_writes"]), len(r["other_unmapped"]),
               "?" if not f else ("absent" if f["bkp"] is None else "0x%08X" % f["bkp"]),
               "?" if not f else "0x%08X" % f["rsr"]))
        say(r["final"] is not None, name + ": the final state of the registers was read")
        say(len(r["ram_writes"]) == 0, "%s: no pre-ready RAM write (RM0468 6.4.1)%s" % (
            name, "" if not r["ram_writes"] else ": " + r["ram_writes"][0][-110:]))

    def final(name):
        r = got.get(name)
        return r["final"] if r is not None and r["ran"] and r["final"] is not None else None

    def parked_after(name, resets):
        r = got[name]
        f = final(name)
        say(r["main"] == 0, "%s: main() is never reached" % name)
        say(r["reset_handler"] == resets + 1 and r["sysresetreq"] == resets,
            "%s: exactly %d resets, then the machine parks (Reset_Handler x%d, SYSRESETREQ x%d)" % (name, resets, r["reset_handler"], r["sysresetreq"]))
        if f:
            say(f["rsr"] & RMVF != 0, "%s: the park clears the reset flags (RMVF written to RCC_RSR)" % name)

    def quiet(name, rtc_present=True):
        r = got[name]
        f = final(name)
        allowed_unmapped = set() if rtc_present else {BKP0R}
        stray = [a for a, _l in r["other_unmapped"] if a not in allowed_unmapped]
        say(len(stray) == 0, "%s: no peripheral but PWR, RCC_RSR and RTC_BKP0R is touched%s" % (name, "" if not stray else ": 0x%X" % stray[0]))
        if f:
            say(unexpected_words(f["pwr"], PWR_ALLOWED) == [], "%s: only PWR_CR1, PWR_CR3 are written in PWR%s" % (name, "" if not unexpected_words(f["pwr"], PWR_ALLOWED) else ": " + ",".join("%X" % w for w in unexpected_words(f["pwr"], PWR_ALLOWED))))
            say(unexpected_words(f["rcc"], RCC_ALLOWED) == [], "%s: no RCC register but RCC_RSR is written (no clock bring-up)%s" % (name, "" if not unexpected_words(f["rcc"], RCC_ALLOWED) else ": " + ",".join("%X" % w for w in unexpected_words(f["rcc"], RCC_ALLOWED))))
            if f["rtc"] is not None:
                say(unexpected_words(f["rtc"], RTC_ALLOWED) == [], "%s: no RTC register but RTC_BKP0R is written" % name)

    def booted_once(name, bkp_after):
        r = got[name]
        f = final(name)
        say(r["main"] == 1 and r["reset_handler"] == 1 and r["sysresetreq"] == 0, "%s: one boot, main() reached, no reset" % name)
        if f:
            say(f["bkp"] == bkp_after, "%s: the count register ends at 0x%08X" % (name, bkp_after))

    def recovered(name, resets):
        r = got[name]
        f = final(name)
        say(r["main"] == 1 and r["reset_handler"] == resets + 1 and r["sysresetreq"] == resets,
            "%s: %d reset(s), then main() is reached once (Reset_Handler x%d, SYSRESETREQ x%d, main x%d)" % (name, resets, r["reset_handler"], r["sysresetreq"], r["main"]))
        if f:
            say(f["bkp"] == 0, "%s: the count is cleared after the successful wait" % name)

    if final("never-ready"):
        parked_after("never-ready", 3)
        quiet("never-ready")
        say(final("never-ready")["bkp"] == (MAGIC | 3), "never-ready: the count register holds 3 failed waits")
    if final("ready-at-start"):
        booted_once("ready-at-start", 0)
    if final("delayed-ready"):
        booted_once("delayed-ready", 0)
    if final("recovers-on-attempt-2"):
        recovered("recovers-on-attempt-2", 1)
    if final("recovers-on-attempt-3"):
        recovered("recovers-on-attempt-3", 2)
    if final("parked-on-entry"):
        r = got["parked-on-entry"]
        f = final("parked-on-entry")
        say(r["main"] == 0 and r["reset_handler"] == 1 and r["sysresetreq"] == 0, "parked-on-entry: parks at the first entry, no reset, main() never reached")
        say(f["rsr"] & RMVF != 0, "parked-on-entry: the park clears the reset flags")
        say(0x00C not in f["pwr"], "parked-on-entry: PWR_CR3 is not written (the supply is left alone, the flag is not consulted)")
        quiet("parked-on-entry")
    if final("external-reset-after-park"):
        parked_after("external-reset-after-park", 3)
        quiet("external-reset-after-park")
    if final("pin-reset-clears-a-stale-count"):
        booted_once("pin-reset-clears-a-stale-count", 0)
    if final("garbage-in-the-count-register"):
        parked_after("garbage-in-the-count-register", 3)
        quiet("garbage-in-the-count-register")
    if final("count-register-not-writable"):
        r = got["count-register-not-writable"]
        say(r["main"] == 0 and r["reset_handler"] == 1 and r["sysresetreq"] == 0,
            "count-register-not-writable: the first failed wait parks, there is no reset loop (Reset_Handler x%d, SYSRESETREQ x%d)" % (r["reset_handler"], r["sysresetreq"]))
        say(final("count-register-not-writable")["rsr"] & RMVF != 0, "count-register-not-writable: the park clears the reset flags")
        quiet("count-register-not-writable", rtc_present=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode", required=True)
    ap.add_argument("--elf", required=True)
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--timeout", type=int, default=1500)
    ap.add_argument("--keep", help="write the Renode log to this file")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    elf = os.path.abspath(args.elf)
    script = build_script(elf, os.path.join(here, "h723_pwr_model.repl"), os.path.join(here, "h723_ram.repl"),
                          symbol(args.nm, elf, "Reset_Handler"), symbol(args.nm, elf, "main"),
                          os.path.join(here, "h723_rtc_bkp.repl"))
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

    evaluate(got, check)
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

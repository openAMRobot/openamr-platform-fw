#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Renode check of the board's stdio policy on the target C library (independent firmware audit,
18 Dec, finding H7).

Builds a small smoke image twice, with the project's own startup, linker script, system_stm32h7xx.c,
syscalls.c and sysmem.c and the newlib-nano of the Arm GNU Toolchain:
  without  the CubeMX weak _read/_write only: the negative control, what the shipped code did when a
           library routine pulled them in (the call of the missing __io_putchar/__io_getchar is
           resolved to a no-op: the write is reported as done, the read as done with no data)
  with     App/Src/board_stdio.c added: every transfer fails with -1 and errno = ENOSYS
and runs both in one Renode session (the PWR registers are plain memory and the RAM is mapped, see
../early_boot/h723_pwr_model.repl and h723_ram.repl), then reads the result block of smoke_main.c. Exit status 0 only
if "with" fails every transfer with ENOSYS and "without" shows the defect (so that the check itself
is known to see it).
"""
import argparse
import os
import re
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
BOARD = os.path.join(ROOT, "boards", "stm32", "OpenAMRobot")
FIELDS = ["magic", "write_ret", "write_errno", "read_ret", "read_errno", "read_byte_untouched",
          "printf_ret", "printf_errno", "fputs_ret", "fputs_errno", "fflush_ret", "fflush_errno",
          "fgetc_ret", "fgetc_errno", "done"]
ENOSYS = 88  # newlib errno.h


def build(gcc, out, with_board_stdio):
    src = [os.path.join(BOARD, "startup_stm32h723xx.s"),
           os.path.join(BOARD, "Core", "Src", "system_stm32h7xx.c"),
           os.path.join(BOARD, "Core", "Src", "syscalls.c"),
           os.path.join(BOARD, "Core", "Src", "sysmem.c"),
           os.path.join(HERE, "smoke_main.c")]
    if with_board_stdio:
        src.append(os.path.join(BOARD, "App", "Src", "board_stdio.c"))
    cmd = [gcc, "-mcpu=cortex-m7", "-mfpu=fpv5-d16", "-mfloat-abi=hard", "-Os", "-std=gnu11",
           "-ffunction-sections", "-fdata-sections", "-DSTM32H723xx", "-DUSE_PWR_LDO_SUPPLY",
           "-I" + os.path.join(BOARD, "Core", "Inc"),
           "-I" + os.path.join(BOARD, "Drivers", "CMSIS", "Device", "ST", "STM32H7xx", "Include"),
           "-I" + os.path.join(BOARD, "Drivers", "CMSIS", "Include"),
           "-I" + os.path.join(BOARD, "Config"), "-I" + os.path.join(BOARD, "App", "Inc"),
           "-I" + os.path.join(ROOT, "firmware", "safety_io", "include")] + src + [
           "-T", os.path.join(BOARD, "STM32H723xG_flash.ld"), "--specs=nano.specs",
           "-Wl,--gc-sections", "-Wl,-Map=" + out + ".map", "-lm", "-o", out + ".elf"]
    subprocess.run(cmd, check=True, capture_output=True, text=True)


def symbol(nm, elf, name):
    for line in subprocess.run([nm, elf], capture_output=True, text=True, check=True).stdout.splitlines():
        p = line.split()
        if len(p) == 3 and p[2] == name:
            return int(p[0], 16)
    return None


def run_renode(renode, images, repls, timeout):
    """images: list of (name, elf, address of smoke_result). One Renode session, one machine at a time."""
    lines = ["using sysbus"]
    for name, elf, addr in images:
        lines += ['mach create "%s"' % name] + ["machine LoadPlatformDescription @" + r for r in repls]
        lines += ["sysbus LoadELF @" + elf, "sysbus WriteDoubleWord 0x58024804 0x2000",
                  'emulation RunFor "0.05"', 'log "FIELDS %s"' % name]
        lines += ["sysbus ReadDoubleWord 0x%X" % (addr + 4 * i) for i in range(len(FIELDS))]
        lines += ['log "ENDFIELDS %s"' % name, 'mach rem "%s"' % name]
    lines.append("quit")
    with tempfile.TemporaryDirectory() as tmp:
        resc = os.path.join(tmp, "smoke.resc")
        open(resc, "w").write("\n".join(lines) + "\n")
        p = subprocess.run([renode, "--disable-xwt", "--plain", "--console", resc], capture_output=True,
                           text=True, timeout=timeout)
    text = p.stdout + p.stderr
    # The values of the monitor's ReadDoubleWord commands come out in order but not in step with the
    # log lines, so the blocks are found by the magic number that starts each result block.
    values = [int(v, 16) for v in re.findall(r"^\s*0x([0-9A-Fa-f]{8})", text, flags=re.M)]
    starts = [k for k, v in enumerate(values) if v == 0x534D4F4B]
    results = {}
    if len(starts) != len(images):
        sys.exit("expected %d result blocks, found %d: %s" % (len(images), len(starts), text[-800:]))
    for (name, _elf, _addr), k in zip(images, starts):
        block = values[k:k + len(FIELDS)]
        if len(block) != len(FIELDS):
            sys.exit("short result block of %s: %s" % (name, text[-800:]))
        results[name] = {f: (v - (1 << 32) if v >= (1 << 31) and f not in ("magic", "done") else v)
                         for f, v in zip(FIELDS, block)}
    return results


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--renode", required=True)
    ap.add_argument("--gcc", default="arm-none-eabi-gcc")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--timeout", type=int, default=600)
    ap.add_argument("--keep", help="directory in which to keep the two smoke images and maps")
    a = ap.parse_args()
    model = os.path.join(HERE, "..", "early_boot")
    repls = [os.path.abspath(os.path.join(model, "h723_pwr_model.repl")), os.path.abspath(os.path.join(model, "h723_ram.repl"))]
    ok = True
    with tempfile.TemporaryDirectory() as tmp:
        outdir = a.keep or tmp
        os.makedirs(outdir, exist_ok=True)
        images = []
        for name, flag in (("without", False), ("with", True)):
            base = os.path.join(outdir, "smoke-" + name)
            build(a.gcc, base, flag)
            images.append((name, base + ".elf", symbol(a.nm, base + ".elf", "smoke_result")))
            syms = {s: symbol(a.nm, base + ".elf", s) for s in ("__io_putchar", "__io_getchar", "board_stdio_unsupported")}
            print(name, "symbols:", {k: (hex(v) if v is not None else "absent") for k, v in syms.items()})
        results = run_renode(a.renode, images, repls, a.timeout)
    for name in ("without", "with"):
        print(name, results[name])

    def check(cond, text):
        nonlocal ok
        print(("PASS " if cond else "FAIL ") + text)
        ok = ok and cond

    w = results["with"]
    check(w["magic"] == 0x534D4F4B and w["done"] == 0xD0E5, "with board_stdio.c: the smoke program ran to the end")
    check(w["write_ret"] == -1 and w["write_errno"] == ENOSYS, "with: write() returns -1, errno ENOSYS")
    check(w["read_ret"] == -1 and w["read_errno"] == ENOSYS and w["read_byte_untouched"] == 1, "with: read() returns -1, errno ENOSYS, buffer untouched")
    check(w["printf_ret"] < 0 and w["printf_errno"] == ENOSYS, "with: printf() fails (negative), errno ENOSYS")
    check(w["fflush_ret"] == -1 and w["fflush_errno"] == ENOSYS, "with: fflush() after fputs() fails (EOF), errno ENOSYS (fputs itself only buffers)")
    check(w["fgetc_ret"] == -1 and w["fgetc_errno"] == ENOSYS, "with: fgetc() returns EOF, errno ENOSYS")
    wo = results["without"]
    check(wo["done"] == 0xD0E5, "without board_stdio.c: the smoke program ran to the end (no fault)")
    check(wo["write_ret"] == 1, "without (control): write() reports 1 byte written that was written nowhere")
    check(wo["read_ret"] == 1 and wo["read_byte_untouched"] == 0, "without (control): read() reports 1 byte read and overwrites the buffer with a meaningless byte")
    check(wo["printf_ret"] > 0, "without (control): printf() reports success while discarding the text")
    check(wo["fflush_ret"] == 0, "without (control): fflush() reports success while discarding the text")
    print("RESULT: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""fix3.2 item 2, CI only: the linked per-pin safe-level table of the Teensy
portable image, and the two users that must share it.

usage: check_teensy_safe_levels.py NM OBJDUMP ELF LEVELS
  LEVELS: expected OAMR_SAFE_* per table row (FWD/REV left, FWD/REV right,
  PWM left, right), comma-separated, e.g. 2,2,2,2,0,0 for the default build
  (FWD/REV HIGH-Z, direct ZBLD.C20 wiring; PWM LOW).

Checks, from the ELF alone:
  - oamr_motor_safe_outputs holds pins 20,21,6,8,1,5 with LEVELS;
  - teensy_zd_board_early_neutral (the boot hook body) and
    oamr_fault_rows_build (the T1 kill-row builder) both load the address of
    that one table (literal pool word or movw/movt pair);
  - startup_middle_hook branches to teensy_zd_board_early_neutral;
  - oamr_fault_kill_table is 6 rows x 32 bytes.
"""
import re
import struct
import subprocess
import sys

PINS = [20, 21, 6, 8, 1, 5]  # README board configuration
NAMES = ["L FWD", "L REV", "R FWD", "R REV", "L PWM", "R PWM"]
LEVEL = {0: "LOW", 1: "HIGH", 2: "HIGH-Z"}


def fail(msg):
    print("::error::" + msg)
    sys.exit(1)


def main():
    nm, objdump, elf, want = sys.argv[1:5]
    want = [int(x) for x in want.split(",")]
    sym = {}
    for line in subprocess.check_output([nm, "-S", elf]).decode().splitlines():
        p = line.split()
        if len(p) == 4:
            sym[p[3]] = (int(p[0], 16), int(p[1], 16))
        elif len(p) == 3:
            sym.setdefault(p[2], (int(p[0], 16), None))
    for n in ("oamr_motor_safe_outputs", "teensy_zd_board_early_neutral",
              "oamr_fault_rows_build", "startup_middle_hook", "oamr_fault_kill_table"):
        if n not in sym:
            fail("%s missing from ELF" % n)
    data = open(elf, "rb").read()
    if data[:4] != b"\x7fELF" or data[4] != 1:
        fail("not an ELF32 file")
    shoff = struct.unpack_from("<I", data, 32)[0]
    shentsize, shnum = struct.unpack_from("<HH", data, 46)
    segs = []  # allocated PROGBITS sections: (address, file offset, size)
    for i in range(shnum):
        _, sh_type, sh_flags, sh_addr, sh_offset, sh_size = struct.unpack_from(
            "<IIIIII", data, shoff + i * shentsize)
        if sh_type == 1 and sh_flags & 2 and sh_size:
            segs.append((sh_addr, sh_offset, sh_size))

    def read(addr, n):
        for base, off, size in segs:
            if base <= addr and addr + n <= base + size:
                return data[off + addr - base:off + addr - base + n]
        fail("address %#x is not initialised data of a loaded segment" % addr)

    t_addr, t_size = sym["oamr_motor_safe_outputs"]
    if t_size != 12:
        fail("oamr_motor_safe_outputs is %s bytes, expected 6 x {pin, level}" % t_size)
    raw = read(t_addr, 12)
    pins, levels = list(raw[0::2]), list(raw[1::2])
    for i in range(6):
        print("%-5s pin %2d safe level %s" % (NAMES[i], pins[i], LEVEL.get(levels[i], levels[i])))
    if pins != PINS:
        fail("safe-level table pins %s, expected %s" % (pins, PINS))
    if levels != want:
        fail("safe-level table levels %s, expected %s for this build" % (levels, want))

    word = struct.pack("<I", t_addr)

    def loads_table(fn):
        a, s = sym[fn]
        a &= ~1
        if not s:
            fail("%s has no size" % fn)
        b = read(a, s)
        if any(b[i:i + 4] == word for i in range(0, len(b) - 3, 2)):
            return True
        hw = [struct.unpack_from("<H", b, i)[0] for i in range(0, len(b) - 1, 2)]
        lo, hi = {}, {}
        for i in range(len(hw) - 1):
            h1, h2 = hw[i], hw[i + 1]
            if (h1 & 0xFB70) == 0xF240 and not h2 & 0x8000:  # movw / movt (T3)
                imm = ((h1 & 0xF) << 12) | (((h1 >> 10) & 1) << 11) | (((h2 >> 12) & 7) << 8) | (h2 & 0xFF)
                rd = (h2 >> 8) & 0xF
                (hi if h1 & 0x0080 else lo).setdefault(rd, set()).add(imm)
        return any((t_addr & 0xFFFF) in lo.get(r, ()) and (t_addr >> 16) in hi.get(r, ()) for r in lo)

    for fn in ("teensy_zd_board_early_neutral", "oamr_fault_rows_build"):
        if not loads_table(fn):
            fail("%s does not load oamr_motor_safe_outputs: boot hook and fault kill rows "
                 "must use the same per-pin table" % fn)
        print("OK: %s loads oamr_motor_safe_outputs @ %#x" % (fn, t_addr))

    a, s = sym["startup_middle_hook"]
    dis = subprocess.check_output([objdump, "-d", "--start-address=%#x" % (a & ~1),
                                   "--stop-address=%#x" % ((a & ~1) + s), elf]).decode()
    if not re.search(r"\tb(l|\.w|\.n)?\s+[0-9a-f]+ <teensy_zd_board_early_neutral>", dis):
        print(dis)
        fail("startup_middle_hook does not branch to teensy_zd_board_early_neutral")
    print("OK: startup_middle_hook -> teensy_zd_board_early_neutral")
    if sym["oamr_fault_kill_table"][1] != 6 * 32:
        fail("oamr_fault_kill_table is %s bytes, expected 6 rows x 32" % sym["oamr_fault_kill_table"][1])
    print("OK: one per-pin safe-level table for the boot hook and the fault kill rows")


if __name__ == "__main__":
    main()

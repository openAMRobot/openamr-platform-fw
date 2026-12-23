#!/usr/bin/env python3
"""fix3.3 item 2, CI: the I2C (Wire) bus recovery and restart path of the
Teensy portable image cannot write a motor pin's mux, GDIR or DR.

usage: check_teensy_wire_recovery.py NM OBJDUMP ELF [PATCHED_WireIMXRT.cpp]

PJRC Wire 1.60 TwoWire::force_clock() did unmasked whole-port GDIR
read/modify/writes for SDA/SCL; GPIO6 also holds motor pins 20, 21 and 1.
build.sh patches it to call the board's oamr_wire_force_clock(). Checks:
  - source (if given): the patched WireIMXRT.cpp has no GPIO latch/direction
    access at all (portSet/Clear/Mode/Toggle register, pinMode, digitalWrite)
    and force_clock() only forwards the pins of its hardware table; every
    remaining pad/mux write names hardware.sda_pins/scl_pins;
  - ELF data: no SDA/SCL pin of any linked I2C hardware table is one of the
    six pins of oamr_motor_safe_outputs;
  - ELF code: wait_idle() calls TwoWire::force_clock(), which stores nothing
    except on the stack and calls only oamr_wire_force_clock(); that function
    calls only oamr_wire_gdir_output() and teensy_zd_wire_restarted() (the
    re-application of the safe levels) and has no GDIR-offset store; the one
    GDIR writer, oamr_wire_gdir_output(), does its load/orr/store with
    interrupts masked (mrs primask; cpsid i ... msr primask) and stores
    nothing else.
Works with GNU objdump (CI) and llvm-objdump.
"""
import re
import struct
import subprocess
import sys

FORCE = "_ZN7TwoWire11force_clockEv"
WAIT = "_ZN7TwoWire9wait_idleEv"
REC = "oamr_wire_force_clock"
GDIR = "oamr_wire_gdir_output"
REAPPLY = "teensy_zd_wire_restarted"
INSN = re.compile(r"^\s*([0-9a-f]+):\s+(?:(?:[0-9a-f]{2,8} ?)+\s+)?([a-z][\w.]*)\s*(.*)$", re.I)
TARGET = re.compile(r"(?:0x)?[0-9a-f]+ <([^>+]+)(\+0x[0-9a-f]+)?>")
MEM = re.compile(r"\[(\w+)(?:,\s*#(-?(?:0x)?[0-9a-f]+))?\]", re.I)


def fail(msg):
    print("::error::" + msg)
    sys.exit(1)


def symbols(nm, elf):
    sym = {}
    for line in subprocess.check_output([nm, "-S", elf]).decode().splitlines():
        p = line.split()
        if len(p) == 4:
            sym[p[3]] = (int(p[0], 16), int(p[1], 16))
        elif len(p) == 3:
            sym.setdefault(p[2], (int(p[0], 16), None))
    return sym


def loader(elf):
    data = open(elf, "rb").read()
    if data[:4] != b"\x7fELF" or data[4] != 1:
        fail("not an ELF32 file")
    shoff = struct.unpack_from("<I", data, 32)[0]
    shentsize, shnum = struct.unpack_from("<HH", data, 46)
    segs = []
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
    return read


def disasm(objdump, elf, sym, fn):
    if fn not in sym or not sym[fn][1]:
        fail("%s missing from the ELF (or has no size)" % fn)
    a, s = sym[fn]
    a &= ~1
    out = subprocess.check_output([objdump, "-d", "--start-address=%#x" % a,
                                   "--stop-address=%#x" % (a + s), elf]).decode()
    ins = []
    for line in out.splitlines():
        m = INSN.match(line)
        if m and not line.rstrip().endswith(">:"):
            mn, ops = m.group(2).lower(), m.group(3).split("@")[0].split(";")[0].strip()
            if mn.startswith("."):
                continue
            ins.append((mn, ops))
    if not ins:
        fail("no instructions decoded for %s" % fn)
    return ins


def calls(ins, fn):
    out = set()
    for mn, ops in ins:
        if re.match(r"^(b|bl|blx)(\.[wn])?$", mn) or re.match(r"^b[a-z]{2}(\.[wn])?$", mn):
            t = TARGET.search(ops)
            if t and t.group(1) != fn:
                out.add(t.group(1))
        elif mn in ("blx", "bx") and not ops.startswith("lr"):
            out.add("<indirect %s %s>" % (mn, ops))
    return out


def stores(ins):
    out = []
    for mn, ops in ins:
        if mn.startswith("str") or mn.startswith("stm") or mn == "push" or mn.startswith("push"):
            if mn.startswith("push") or mn.startswith("stmdb") and ops.startswith("sp"):
                continue
            m = MEM.search(ops)
            base = m.group(1).lower() if m else ops.split(",")[0].strip("! ").lower()
            if base == "sp":
                continue
            off = int(m.group(2), 0) if m and m.group(2) else 0
            out.append((mn, ops, base, off))
    return out


def check_source(path):
    s = open(path).read()
    bad = re.findall(r"port(?:Set|Clear|Mode|Toggle)Register|pinMode\s*\(|digitalWrite\s*\(", s)
    if bad:
        fail("patched WireIMXRT.cpp still accesses GPIO latch/direction: %s" % sorted(set(bad)))
    m = re.search(r"bool TwoWire::force_clock\(\)\s*\{(.*?)\n\}", s, re.S)
    if not m:
        fail("TwoWire::force_clock() not found in %s" % path)
    body = re.sub(r"\s+", "", m.group(1))
    want = ("returnoamr_wire_force_clock(hardware.sda_pins[sda_pin_index_].pin,"
            "hardware.scl_pins[scl_pin_index_].pin,hardware.sda_pins[sda_pin_index_].mux_val,"
            "hardware.scl_pins[scl_pin_index_].mux_val);")
    if body != want:
        fail("patched TwoWire::force_clock() is not the forwarding call: %s" % m.group(1))
    pads = re.findall(r"port(?:Config|Control)Register\(([^;]*?)\)\)?\s*=", s)
    if not pads:
        fail("no pad/mux write found in %s: unexpected source" % path)
    for arg in pads:
        if "hardware.sda_pins" not in arg and "hardware.scl_pins" not in arg:
            fail("WireIMXRT.cpp writes a pad/mux of a pin outside its hardware table: %s" % arg)
    print("OK: patched WireIMXRT.cpp: no GPIO latch/direction access; force_clock() forwards "
          "its SDA/SCL pins to oamr_wire_force_clock()")


def main():
    nm, objdump, elf = sys.argv[1:4]
    if len(sys.argv) > 4:
        check_source(sys.argv[4])
    sym = symbols(nm, elf)
    read = loader(elf)

    t = sym.get("oamr_motor_safe_outputs")
    if not t:
        fail("oamr_motor_safe_outputs missing from ELF")
    motor = set(read(t[0], 12)[0::2])
    tables = sorted(n for n in sym if re.match(r"^_ZN7TwoWire\d+i2c\d_hardwareE$", n))
    if not tables:
        fail("no TwoWire I2C hardware table in the ELF")
    for n in tables:
        raw = read(sym[n][0], 72)
        pins = [raw[o] for o in (8, 24, 40, 56)]
        used = [p for p in pins if p != 0xFF]
        print("%s SDA/SCL pins %s" % (n, used))
        if motor & set(used):
            fail("%s uses motor pin(s) %s" % (n, sorted(motor & set(used))))
    print("OK: no I2C SDA/SCL pin is a motor pin %s" % sorted(motor))

    for fn in (WAIT, FORCE, REC, GDIR):
        if fn in sym and sym[fn][1]:
            print("--- %s" % fn)
            for mn, ops in disasm(objdump, elf, sym, fn):
                print("    %s %s" % (mn, ops))
    w = disasm(objdump, elf, sym, WAIT)
    wc = calls(w, WAIT)
    print("wait_idle calls %s" % sorted(wc))
    if not wc & {FORCE, REC} or not wc <= {FORCE, REC}:
        fail("TwoWire::wait_idle() calls %s: expected only the (patched) force_clock()" % sorted(wc))
    if any(off in (4, 0x84, 0x88) for _, _, _, off in stores(w)):
        fail("TwoWire::wait_idle() stores at a GPIO GDIR/DR_SET/DR_CLEAR offset: %s" % stores(w))
    if FORCE in wc or (FORCE in sym and sym[FORCE][1]):
        f = disasm(objdump, elf, sym, FORCE)
        fc, fs = calls(f, FORCE), stores(f)
        print("force_clock calls %s, non-stack stores %s" % (sorted(fc), fs))
        if fc != {REC} or fs:
            fail("linked TwoWire::force_clock() is not the patched forwarder (PJRC's own GPIO "
                 "recovery would do unmasked GDIR read/modify/writes on the motor pins' port)")
    else:
        print("force_clock() is inlined into wait_idle(), which calls %s directly" % REC)
    r = disasm(objdump, elf, sym, REC)
    rc, rs = calls(r, REC), stores(r)
    print("%s calls %s" % (REC, sorted(rc)))
    if not rc <= {GDIR, REAPPLY} or GDIR not in rc or REAPPLY not in rc:
        fail("%s calls %s; allowed only %s and %s" % (REC, sorted(rc), GDIR, REAPPLY))
    if any(off == 4 for _, _, _, off in rs):
        fail("%s stores at a GDIR offset itself: %s" % (REC, rs))
    g = disasm(objdump, elf, sym, GDIR)
    mn = [m for m, _ in g]
    try:
        i_mrs = next(i for i, (m, o) in enumerate(g) if m == "mrs" and "primask" in o.lower())
        i_cps = next(i for i, (m, o) in enumerate(g) if m.startswith("cpsid") and o.strip().lower() == "i")
        i_msr = next(i for i, (m, o) in enumerate(g) if m == "msr" and "primask" in o.lower())
    except StopIteration:
        fail("%s does not mask interrupts around the GDIR write: %s" % (GDIR, mn))
    gs = [i for i, (m, _) in enumerate(g) if m.startswith("str")]
    window = g[i_cps + 1:i_msr]
    if not (i_mrs < i_cps < i_msr) or len(gs) != 1 or not (i_cps < gs[0] < i_msr) \
            or not any(m.startswith("orr") for m, _ in window) \
            or not any(m.startswith("ldr") for m, _ in window) \
            or any(m.startswith("b") and not m.startswith("bic") for m, _ in window) \
            or calls(g, GDIR):
        fail("%s: the GDIR load/orr/store is not one masked sequence: %s" % (GDIR, g))
    print("OK: Wire recovery: force_clock() -> %s; GDIR only via %s under cpsid i; "
          "safe levels re-applied by %s" % (REC, GDIR, REAPPLY))


if __name__ == "__main__":
    main()

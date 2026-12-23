#!/usr/bin/env python3
"""fix3.3 item 2 (build.sh): replace PJRC Wire 1.60 TwoWire::force_clock()
in a copy of WireIMXRT.cpp by a call to the board's oamr_wire_force_clock()
(teensy_zd_board.cpp). Refuses any file that is not the expected original."""
import hashlib
import re
import sys
from pathlib import Path

p = Path(sys.argv[1])
s = p.read_text()
# fix3.4 (Astra fix3.3 re-check section 2): the whole upstream file, not only
# force_clock(), must be the reviewed PJRC original of framework-arduinoteensy
# 1.160.0 (Teensyduino 1.60).
WANT = "afa6221d7d7af8e87930e1f75c4495e634dddfe07c28763c8721de76dba445e1"
got = hashlib.sha256(p.read_bytes()).hexdigest()
if got != WANT:
    raise SystemExit("%s: SHA-256 %s is not the reviewed PJRC 1.60 WireIMXRT.cpp (%s)" % (p, got, WANT))
if s.count("bool TwoWire::force_clock()") != 1:
    raise SystemExit("%s: expected exactly one TwoWire::force_clock() definition" % p)
m = re.search(r"bool TwoWire::force_clock\(\)\s*\{.*?\n\}[ \t]*\r?\n", s, re.S)
if not m:
    raise SystemExit("%s: cannot delimit TwoWire::force_clock()" % p)
body = m.group(0)
for must in ("*portModeRegister(sda_pin) |= sda_mask;", "*portModeRegister(scl_pin) |= scl_mask;",
             "hardware.sda_pins[sda_pin_index_].mux_val", "return ret;"):
    if must not in body:
        raise SystemExit("%s: force_clock() is not the PJRC 1.60 original (missing %r)" % (p, must))
new = (
    "// OpenAMRobot fix3.3 (boards/teensy_4_0/portable_zd/build.sh): the bus recovery\n"
    "// is the board's oamr_wire_force_clock(), which drives only SDA/SCL and masks\n"
    "// interrupts around each GDIR read/modify/write (motor pins share the port).\n"
    "// Licence and attribution of this modified PJRC file: THIRD_PARTY_NOTICES.md.\n"
    "extern \"C\" bool oamr_wire_force_clock(uint8_t sda_pin, uint8_t scl_pin, uint32_t sda_mux,\n"
    "                                      uint32_t scl_mux);\n"
    "bool TwoWire::force_clock()\n"
    "{\n"
    "\treturn oamr_wire_force_clock(hardware.sda_pins[sda_pin_index_].pin,\n"
    "\t\thardware.scl_pins[scl_pin_index_].pin,\n"
    "\t\thardware.sda_pins[sda_pin_index_].mux_val,\n"
    "\t\thardware.scl_pins[scl_pin_index_].mux_val);\n"
    "}\n"
)
# fix3.4 item 3: the PJRC file carries no banner of its own; its terms are
# those of WireIMXRT.h (MIT-style, PJRC funding notice), copied alongside.
header = (
    "// Wire library for Teensy 4 (WireIMXRT.cpp), PJRC Teensyduino 1.60\n"
    "// (PlatformIO framework-arduinoteensy 1.160.0). Copyright (c) 2014-2017, Paul\n"
    "// Stoffregen, paul@pjrc.com; terms and funding notice in WireIMXRT.h.\n"
    "// MODIFIED by OpenAMRobot (2026, fix3.3): TwoWire::force_clock() replaced by a\n"
    "// call to oamr_wire_force_clock() (boards/teensy_4_0/portable_zd). See\n"
    "// THIRD_PARTY_NOTICES.md of openAMRobot/openamr-platform-fw.\n"
)
p.write_text(header + s[:m.start()] + new + s[m.end():])
print("patched %s: TwoWire::force_clock() -> oamr_wire_force_clock()" % p)

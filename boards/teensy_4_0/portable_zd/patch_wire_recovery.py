#!/usr/bin/env python3
"""fix3.3 item 2 (build.sh): replace PJRC Wire 1.60 TwoWire::force_clock()
in a copy of WireIMXRT.cpp by a call to the board's oamr_wire_force_clock()
(teensy_zd_board.cpp). Refuses any file that is not the expected original."""
import re
import sys
from pathlib import Path

p = Path(sys.argv[1])
s = p.read_text()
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
p.write_text(s[:m.start()] + new + s[m.end():])
print("patched %s: TwoWire::force_clock() -> oamr_wire_force_clock()" % p)

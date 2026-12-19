# SPDX-License-Identifier: MIT
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_early_boot as c  # noqa: E402

LOG = """[10:00:00.0000] [INFO] Script: SCENARIO never-ready
HOOK never_ready Reset_Handler
[10:00:00.1000] [INFO] nvic: Resetting platform with SYSRESETREQ
[10:00:00.1010] [WARNING] sysbus: [cpu: 0x8000A4C] WriteDoubleWord to non existing peripheral at 0x2001FFF8, value 0x0.
[10:00:00.1011] [WARNING] sysbus: [cpu: 0x8000A4C] WriteDoubleWord to non existing peripheral at 0x2001FFFC, value 0x8000A5F.
[10:00:00.1012] [WARNING] sysbus: [cpu: 0x8000A4C] ReadDoubleWord from non existing peripheral at 0x2001FFF0.
[10:00:00.1013] [WARNING] sysbus: [cpu: 0x8000A4C] ReadDoubleWord from non existing peripheral at 0x58024400.
HOOK never_ready Reset_Handler
[10:00:00.2000] [INFO] Script: END never-ready
[10:00:00.3000] [INFO] Script: SCENARIO delayed-ready
HOOK delayed_ready Reset_Handler
HOOK delayed_ready main
[10:00:00.4000] [WARNING] sysbus: [cpu: 0x800039C] WriteDoubleWord to non existing peripheral at 0x52002000, value 0x7.
[10:00:00.5000] [INFO] Script: END delayed-ready
"""


class ParseTest(unittest.TestCase):
    def test_ram_writes_before_ready_are_counted_and_reads_are_not(self):
        got = c.parse(LOG)
        n = got["never-ready"]
        self.assertTrue(n["ran"])
        self.assertEqual(len(n["ram_writes"]), 2)
        self.assertEqual(n["reset_handler"], 2)
        self.assertEqual(n["sysresetreq"], 1)
        self.assertEqual(len(n["other_unmapped"]), 1)  # the read of RCC (0x58024400)

    def test_other_peripherals_are_not_ram(self):
        d = c.parse(LOG)["delayed-ready"]
        self.assertEqual(len(d["ram_writes"]), 0)
        self.assertEqual(len(d["other_unmapped"]), 1)
        self.assertEqual(d["main"], 1)

    def test_every_ram_region_of_the_linker_script_is_covered(self):
        for address in (0x0, 0xFFFF, 0x20000000, 0x2001FFFF, 0x24000000, 0x2404FFFF, 0x30000000, 0x30007FFF, 0x38000000, 0x38003FFF):
            self.assertTrue(c.in_ram(address), hex(address))
        for address in (0x10000, 0x08000000, 0x20020000, 0x24050000, 0x30008000, 0x38004000, 0x58024800):
            self.assertFalse(c.in_ram(address), hex(address))

    def test_every_machine_reloads_the_image_on_reset(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2")
        self.assertEqual(script.count("macro reset"), len(c.SCENARIOS))
        self.assertEqual(script.count('"""'), 2 * len(c.SCENARIOS))
        self.assertIn('macro reset\n"""\nsysbus LoadELF @/e.elf\n"""', script)

    def test_script_unmaps_ram_until_the_flag_is_set(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2")
        never = script.split("SCENARIO never-ready")[1].split("mach rem")[0]
        self.assertNotIn("/r.repl", never)
        delayed = script.split("SCENARIO delayed-ready")[1].split("mach rem")[0]
        self.assertLess(delayed.index("/r.repl"), delayed.index("WriteDoubleWord"))
        ready = script.split('mach create "ready_at_start"')[1].split("SCENARIO")[0]
        self.assertIn("/r.repl", ready)


if __name__ == "__main__":
    unittest.main()

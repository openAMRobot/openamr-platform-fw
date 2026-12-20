# SPDX-License-Identifier: MIT
import contextlib
import io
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
[10:00:00.1013] [WARNING] sysbus: [cpu: 0x8000A4C] ReadDoubleWord from non existing peripheral at 0x58000000.
HOOK never_ready Reset_Handler
FINAL never-ready bkp=0x4F410001 rsr=0x01410000 pwr=4,C,3F0 rcc=D0 rtc=50
[10:00:00.2000] [INFO] Script: END never-ready
[10:00:00.3000] [INFO] Script: SCENARIO delayed-ready
HOOK delayed_ready Reset_Handler
HOOK delayed_ready main
[10:00:00.4000] [WARNING] sysbus: [cpu: 0x800039C] WriteDoubleWord to non existing peripheral at 0x52002000, value 0x7.
FINAL delayed-ready bkp=0x00000000 rsr=0x00E00000 pwr=4,C rcc=D0,0,10 rtc=
[10:00:00.5000] [INFO] Script: END delayed-ready
[10:00:00.6000] [INFO] Script: SCENARIO count-register-not-writable
FINAL count-register-not-writable bkp=none rsr=0x01410000 pwr=C rcc=D0 rtc=none
[10:00:00.7000] [INFO] Script: END count-register-not-writable
"""


def good():
    """What the firmware is meant to do, per scenario, in the shape parse() returns."""
    def r(rh, main, sysreset, bkp, rsr, pwr=(0x0, 0x4, 0xC, 0x3F0), rtc=(0x50,)):
        return {"reset_handler": rh, "main": main, "ram_writes": [], "other_unmapped": [], "sysresetreq": sysreset,
                "ran": True, "final": {"bkp": bkp, "rsr": rsr, "pwr": list(pwr), "rcc": [0xD0], "rtc": None if rtc is None else list(rtc)}}
    parked = c.MAGIC | 3
    flags = 0x00E00000
    got = {
        "never-ready": r(4, 0, 3, parked, c.RMVF | c.SFT | c.PIN),
        "ready-at-start": r(1, 1, 0, 0, flags),
        "delayed-ready": r(1, 1, 0, 0, flags),
        "recovers-on-attempt-2": r(2, 1, 1, 0, flags | c.SFT),
        "recovers-on-attempt-3": r(3, 1, 2, 0, flags | c.SFT),
        "parked-on-entry": r(1, 0, 0, parked, c.RMVF | c.SFT | c.PIN, pwr=(0x4, 0x3F0)),
        "external-reset-after-park": r(4, 0, 3, parked, c.RMVF | c.SFT | c.PIN),
        "pin-reset-clears-a-stale-count": r(1, 1, 0, 0, c.PIN),
        "garbage-in-the-count-register": r(4, 0, 3, parked, c.RMVF | c.SFT | c.PIN),
        "count-register-not-writable": r(1, 0, 0, None, c.RMVF | flags, rtc=None),
    }
    got["count-register-not-writable"]["other_unmapped"] = [(c.BKP0R, "read"), (c.BKP0R, "write")]
    return got


def run(got):
    results = []
    with contextlib.redirect_stdout(io.StringIO()):
        c.evaluate(got, lambda ok, text: results.append((ok, text)))
    return results


def failures(got):
    return [text for ok, text in run(got) if not ok]


class ParseTest(unittest.TestCase):
    def test_ram_writes_before_ready_are_counted_and_reads_are_not(self):
        got = c.parse(LOG)
        n = got["never-ready"]
        self.assertTrue(n["ran"])
        self.assertEqual(len(n["ram_writes"]), 2)
        self.assertEqual(n["reset_handler"], 2)
        self.assertEqual(n["sysresetreq"], 1)
        self.assertEqual([a for a, _l in n["other_unmapped"]], [0x58000000])

    def test_the_final_state_is_read(self):
        got = c.parse(LOG)
        f = got["never-ready"]["final"]
        self.assertEqual(f["bkp"], 0x4F410001)
        self.assertEqual(f["rsr"], 0x01410000)
        self.assertEqual(f["pwr"], [0x4, 0xC, 0x3F0])
        self.assertEqual(f["rcc"], [0xD0])
        self.assertEqual(f["rtc"], [0x50])
        d = got["delayed-ready"]["final"]
        self.assertEqual(d["rcc"], [0xD0, 0x0, 0x10])
        self.assertEqual(d["rtc"], [])
        u = got["count-register-not-writable"]["final"]
        self.assertIsNone(u["bkp"])
        self.assertIsNone(u["rtc"])

    def test_other_peripherals_are_not_ram(self):
        d = c.parse(LOG)["delayed-ready"]
        self.assertEqual(len(d["ram_writes"]), 0)
        self.assertEqual([a for a, _l in d["other_unmapped"]], [0x52002000])
        self.assertEqual(d["main"], 1)

    def test_every_ram_region_of_the_linker_script_is_covered(self):
        for address in (0x0, 0xFFFF, 0x20000000, 0x2001FFFF, 0x24000000, 0x2404FFFF, 0x30000000, 0x30007FFF, 0x38000000, 0x38003FFF):
            self.assertTrue(c.in_ram(address), hex(address))
        for address in (0x10000, 0x08000000, 0x20020000, 0x24050000, 0x30008000, 0x38004000, 0x58024800):
            self.assertFalse(c.in_ram(address), hex(address))

    def test_every_machine_reloads_the_image_on_reset(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2", "/t.repl")
        self.assertEqual(script.count("macro reset"), len(c.SCENARIOS))
        self.assertEqual(script.count('"""'), 2 * len(c.SCENARIOS))
        self.assertIn('macro reset\n"""\nsysbus LoadELF @/e.elf\n"""', script)

    def test_script_unmaps_ram_until_the_flag_is_set(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2", "/t.repl")
        never = script.split("SCENARIO never-ready")[1].split("mach rem")[0]
        self.assertNotIn("/r.repl", never)
        delayed = script.split("SCENARIO delayed-ready")[1].split("mach rem")[0]
        self.assertLess(delayed.index("/r.repl"), delayed.index("WriteDoubleWord"))
        ready = script.split('mach create "ready_at_start"')[1].split("SCENARIO")[0]
        self.assertIn("/r.repl", ready)

    def test_the_rtc_block_is_absent_only_where_the_scenario_says_so(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2", "/t.repl")
        absent = script.split('mach create "count_register_not_writable"')[1]
        self.assertNotIn("/t.repl", absent)
        present = script.split('mach create "never_ready"')[1].split("mach rem")[0]
        self.assertIn("/t.repl", present)

    def test_the_reset_hook_sets_the_software_reset_flag_from_the_second_entry(self):
        hook = c.reset_hook("m")
        self.assertIn("if n > 0 else None", hook)
        self.assertIn(str(c.SFT), hook)

    def test_the_initial_flags_and_count_are_written_after_the_platform_is_loaded(self):
        script = c.build_script("/e.elf", "/b.repl", "/r.repl", "0x1", "0x2", "/t.repl")
        park = script.split('mach create "parked_on_entry"')[1].split("mach rem")[0]
        self.assertLess(park.index("/t.repl"), park.index("WriteDoubleWord 0x%08X" % c.RSR))
        self.assertIn("WriteDoubleWord 0x%08X 0x%08X" % (c.BKP0R, c.MAGIC | 3), park)


class EvaluateTest(unittest.TestCase):
    def test_the_intended_behaviour_passes_every_check(self):
        self.assertEqual(failures(good()), [])
        self.assertGreater(len(run(good())), 60)

    def test_an_endless_reset_loop_fails_the_park_check(self):
        got = good()
        got["never-ready"].update(reset_handler=9, sysresetreq=8)
        f = failures(got)
        self.assertTrue(any("never-ready: exactly 3 resets" in t for t in f), f)

    def test_a_park_after_two_resets_fails(self):
        got = good()
        got["never-ready"].update(reset_handler=3, sysresetreq=2)
        self.assertTrue(any("never-ready: exactly 3 resets" in t for t in failures(got)))

    def test_reaching_main_after_a_failed_wait_fails(self):
        got = good()
        got["never-ready"]["main"] = 1
        self.assertTrue(any("never-ready: main() is never reached" in t for t in failures(got)))

    def test_a_ram_write_before_ready_fails(self):
        got = good()
        got["recovers-on-attempt-2"]["ram_writes"] = ["WriteDoubleWord to non existing peripheral at 0x2001FFF8"]
        self.assertTrue(any("recovers-on-attempt-2: no pre-ready RAM write" in t for t in failures(got)))

    def test_a_clock_bring_up_in_the_park_fails(self):
        got = good()
        got["never-ready"]["final"]["rcc"] = [0xD0, 0x0]
        self.assertTrue(any("never-ready: no RCC register but RCC_RSR" in t for t in failures(got)))

    def test_a_stray_peripheral_access_fails(self):
        got = good()
        got["never-ready"]["other_unmapped"] = [(0x58020000, "write")]
        self.assertTrue(any("never-ready: no peripheral but PWR" in t for t in failures(got)))

    def test_a_count_that_is_not_cleared_after_a_recovery_fails(self):
        got = good()
        got["recovers-on-attempt-3"]["final"]["bkp"] = c.MAGIC | 2
        self.assertTrue(any("recovers-on-attempt-3: the count is cleared" in t for t in failures(got)))

    def test_a_park_that_waits_for_the_regulator_first_fails(self):
        got = good()
        got["parked-on-entry"]["final"]["pwr"] = [0x4, 0xC, 0x3F0]
        self.assertTrue(any("parked-on-entry: PWR_CR3 is not written" in t for t in failures(got)))

    def test_a_park_that_leaves_the_flags_fails(self):
        got = good()
        got["external-reset-after-park"]["final"]["rsr"] = c.SFT | c.PIN
        self.assertTrue(any("external-reset-after-park: the park clears the reset flags" in t for t in failures(got)))

    def test_an_unwritable_count_register_that_loops_fails(self):
        got = good()
        got["count-register-not-writable"].update(reset_handler=7, sysresetreq=6)
        self.assertTrue(any("count-register-not-writable: the first failed wait parks" in t for t in failures(got)))

    def test_a_scenario_that_did_not_run_fails(self):
        got = good()
        got["delayed-ready"]["ran"] = False
        self.assertTrue(any("delayed-ready: scenario ran" in t for t in failures(got)))

    def test_a_missing_final_state_fails(self):
        got = good()
        got["never-ready"]["final"] = None
        self.assertTrue(any("never-ready: the final state of the registers was read" in t for t in failures(got)))


if __name__ == "__main__":
    unittest.main()

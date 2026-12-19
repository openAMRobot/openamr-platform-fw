# SPDX-License-Identifier: MIT
import os
import unittest

import check_h723_map as m


class MapCheck(unittest.TestCase):
    def test_platform_agrees_with_rm0468(self):
        rows, irq_rows, bad = m.check(m.parse_repl(m.REPL), None)
        self.assertEqual(bad, [])
        self.assertGreaterEqual(len(rows), 40)
        self.assertGreater(len(irq_rows), 20)

    def test_a_wrong_address_is_reported(self):
        entries = m.parse_repl(m.REPL)
        entries["fdcan3"]["base"] = 0x4000D000
        _, _, bad = m.check(entries, None)
        self.assertTrue(any(b.startswith("fdcan3") for b in bad))

    def test_a_wrong_irq_is_reported(self):
        entries = m.parse_repl(m.REPL)
        entries["fdcan3"]["irqs"] = {19, 21}
        _, _, bad = m.check(entries, None)
        self.assertTrue(any("FDCAN3_IT0" in b for b in bad))

    def test_no_sram3_and_one_flash_bank(self):
        entries = m.parse_repl(m.REPL)
        self.assertNotIn("sram3", entries)
        self.assertNotIn("flashBank2", entries)
        self.assertEqual(entries["axiSram"]["size"], 0x50000)
        self.assertEqual(entries["itcm"]["size"], 0x10000)
        self.assertEqual(entries["dtcm"]["size"], 0x20000)


if __name__ == "__main__":
    unittest.main()

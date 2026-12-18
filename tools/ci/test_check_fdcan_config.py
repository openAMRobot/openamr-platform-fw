#!/usr/bin/env python3
"""Regression fixtures for the H723 FDCAN source-contract check."""
import unittest

from check_fdcan_config import IOC, MAIN, check


class FdcanConfigTest(unittest.TestCase):
    def setUp(self):
        self.main = MAIN.read_text(encoding="utf-8")
        self.ioc = IOC.read_text(encoding="utf-8")

    def test_board_ranges(self):
        self.assertEqual(check(self.main, self.ioc), ([(0, 81, 1), (512, 610, 2), (1024, 1105, 3)], []))

    def test_outside_message_ram(self):
        source = self.main.replace("hfdcan3.Init.MessageRAMOffset = 1024;", "hfdcan3.Init.MessageRAMOffset = 2540;")
        _, errors = check(source, self.ioc)
        self.assertTrue(any("exceeds HAL limit" in error for error in errors), errors)

    def test_overlapping_message_ram(self):
        source = self.main.replace("hfdcan3.Init.MessageRAMOffset = 1024;", "hfdcan3.Init.MessageRAMOffset = 550;")
        _, errors = check(source, self.ioc)
        self.assertTrue(any("overlaps FDCAN2" in error for error in errors), errors)

    def test_mismatch_and_actual_64_byte_allocation(self):
        source = self.main.replace("hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_8;", "hfdcan3.Init.TxElmtSize = FDCAN_DATA_BYTES_64;")
        ranges, errors = check(source, self.ioc)
        self.assertIn((1024, 1161, 3), ranges)
        self.assertTrue(any("TxElmtSize .ioc/C mismatch" in error for error in errors), errors)


if __name__ == "__main__":
    unittest.main()

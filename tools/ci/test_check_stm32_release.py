#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
import unittest

from check_stm32_release import check, check_qualification


class ReleaseGuardTest(unittest.TestCase):
    def test_detects_optimized_away_fake_counters_definition(self):
        commands = [
            {"file": "app_drive.c", "arguments": ["cc", "-c", "app_drive.c"]},
            {"file": "zlac_backend.c", "arguments": ["cc", "-c", "zlac_backend.c"]},
        ]
        link_map = "app_drive.c.obj\nzlac_backend.c.obj\n"
        symbols = "1234 T oamr_zlac_backend_ops\n"
        self.assertEqual(check("zltech_canopen", commands, link_map, symbols), [])
        commands[0]["arguments"].insert(1, "-DOAMR_ZD_FAKE_COUNTERS=1")
        self.assertIn(
            "test behavior in build inputs: -DOAMR_ZD_FAKE_COUNTERS=1",
            check("zltech_canopen", commands, link_map, symbols),
        )

    def test_refuses_production_with_unconfirmed_calibration(self):
        manifest = {
            "drive_profile": "zltech_canopen",
            "build_mode": "production_qualified",
            "unconfirmed_required": ["track", "encoder_scale_and_gear"],
        }
        self.assertEqual(
            check_qualification("zltech_canopen", manifest),
            ["unconfirmed required calibration: track, encoder_scale_and_gear"],
        )


if __name__ == "__main__":
    unittest.main()

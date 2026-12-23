# SPDX-License-Identifier: MIT
import os
import unittest

import check_uros_rmw_config as c

GOOD_CONFIG = """#define RMW_UXRCE_MAX_NODES 1
#define RMW_UXRCE_ENTITY_CREATION_TIMEOUT 1000
#define RMW_UXRCE_ENTITY_DESTROY_TIMEOUT 1000
#define RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT 1000
"""


class UrosRmwConfig(unittest.TestCase):
    def repo_values(self):
        with open(os.path.join(c.REPO, "tools", "uros", "colcon.meta")) as f:
            colcon = c.colcon_values(f.read())
        with open(os.path.join(c.REPO, "boards", "stm32", "OpenAMRobot", "Config", "oamr_base_config.h")) as f:
            firmware = c.firmware_values(f.read())
        return colcon, firmware

    def test_the_repository_agrees_with_itself_and_with_a_generated_config(self):
        colcon, firmware = self.repo_values()
        self.assertEqual(set(c.KEYS) - set(colcon), set())
        self.assertEqual(c.problems(colcon, None, firmware), [])
        self.assertEqual(c.problems(colcon, c.config_values(GOOD_CONFIG), firmware), [])

    def test_a_key_that_the_library_ignored_is_found_in_the_generated_file(self):
        colcon, firmware = self.repo_values()
        built_with_defaults = c.config_values(GOOD_CONFIG.replace("ENTITY_CREATION_TIMEOUT 1000", "ENTITY_CREATION_TIMEOUT 500"))
        found = c.problems(colcon, built_with_defaults, firmware)
        self.assertEqual(len(found), 1)
        self.assertIn("ENTITY_CREATION_TIMEOUT", found[0])

    def test_a_missing_define_and_a_missing_key_are_found(self):
        colcon, firmware = self.repo_values()
        self.assertEqual(len(c.problems(colcon, c.config_values("#define RMW_UXRCE_MAX_NODES 1\n"), firmware)), 3)
        without_key = dict(colcon)
        del without_key["ENTITY_DESTROY_TIMEOUT"]
        self.assertTrue(any("does not name" in p for p in c.problems(without_key, None, firmware)))

    def test_the_firmware_header_must_say_what_colcon_meta_says(self):
        colcon, firmware = self.repo_values()
        other = dict(firmware, ENTITY_CREATION_TIMEOUT=200)
        found = c.problems(colcon, None, other)
        self.assertEqual(len(found), 1)
        self.assertIn("oamr_base_config.h", found[0])
        self.assertTrue(c.problems(colcon, None, {}))


if __name__ == "__main__":
    unittest.main()

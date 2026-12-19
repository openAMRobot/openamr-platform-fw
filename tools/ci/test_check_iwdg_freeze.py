# SPDX-License-Identifier: MIT
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_iwdg_freeze as c  # noqa: E402

DEBUG = """08001000 <board_watchdog_configure_debug_halt>:
 8001000:	push	{r7}
 8001002:	add	r7, sp, #0
 8001004:	ldr	r3, [pc, #16]	@ (8001018 <board_watchdog_configure_debug_halt+0x18>)
 8001006:	ldr	r3, [r3, #84]	@ 0x54
 8001008:	ldr	r2, [pc, #12]	@ (8001018 <board_watchdog_configure_debug_halt+0x18>)
 800100a:	orr.w	r3, r3, #262144	@ 0x40000
 800100e:	str	r3, [r2, #84]	@ 0x54
 8001010:	nop
 8001012:	pop	{r7}
 8001014:	bx	lr
 8001018:	.word	0x5c001000

"""

RELEASE = """08001000 <board_watchdog_configure_debug_halt>:
 8001000:	ldr	r2, [pc, #8]	@ (800100c <board_watchdog_configure_debug_halt+0xc>)
 8001002:	ldr	r3, [r2, #84]	@ 0x54
 8001004:	bic.w	r3, r3, #262144	@ 0x40000
 8001008:	str	r3, [r2, #84]	@ 0x54
 800100a:	bx	lr
 800100c:	.word	0x5c001000

"""


class IwdgFreeze(unittest.TestCase):
    def test_debug_freezes_and_release_unfreezes(self):
        self.assertEqual(c.check(DEBUG, "Debug"), [])
        self.assertEqual(c.check(RELEASE, "Release"), [])

    def test_a_release_image_that_freezes_fails(self):
        errors = c.check(DEBUG, "Release")
        self.assertTrue(any("no BIC" in e for e in errors))
        self.assertTrue(any("an ORR" in e for e in errors))

    def test_a_debug_image_that_unfreezes_fails(self):
        errors = c.check(RELEASE, "Debug")
        self.assertTrue(any("no ORR" in e for e in errors))
        self.assertTrue(any("a BIC" in e for e in errors))

    def test_other_bit_does_not_count(self):
        self.assertTrue(c.check(RELEASE.replace("#262144", "#131072"), "Release"))

    def test_missing_function_fails(self):
        self.assertTrue(any("not found" in e for e in c.check("", "Debug")))


if __name__ == "__main__":
    unittest.main()

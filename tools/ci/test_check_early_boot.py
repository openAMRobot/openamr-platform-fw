# SPDX-License-Identifier: MIT
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_early_boot as c  # noqa: E402

RESET = """08006710 <Reset_Handler>:
 8006710:	ldr.w	sp, [pc, #56]	@ 800674c <LoopForever+0x2>
 8006714:	bl	8000450 <ExitRun0Mode>
 8006718:	bl	800038c <SystemInit>

0800674a <LoopForever>:
 800674a:	b.n	800674a <LoopForever>
 800674c:	.word	0x20020000
"""

GOOD = """08000450 <ExitRun0Mode>:
 8000450:	ldr	r2, [pc, #36]	@ (8000478 <ExitRun0Mode+0x28>)
 8000452:	ldr	r3, [r2, #12]
 8000454:	orr.w	r3, r3, #2
 8000458:	str	r3, [r2, #12]
 800045a:	ldr	r3, [pc, #32]	@ (800047c <ExitRun0Mode+0x2c>)
 800045c:	ldr	r1, [r2, #4]
 800045e:	tst.w	r1, #8192	@ 0x2000
 8000462:	bne.n	8000474 <ExitRun0Mode+0x24>
 8000464:	subs	r3, #1
 8000466:	bne.n	800045c <ExitRun0Mode+0xc>
 8000468:	ldr	r1, [pc, #20]	@ (8000480 <ExitRun0Mode+0x30>)
 800046a:	ldr	r2, [pc, #24]	@ (8000484 <ExitRun0Mode+0x34>)
 800046c:	str	r2, [r1, #0]
 800046e:	dsb	sy
 8000472:	b.n	8000472 <ExitRun0Mode+0x22>
 8000474:	bx	lr
 8000476:	.short	0x0000
 8000478:	.word	0x58024800
 800047c:	.word	0x0009cfb8
 8000480:	.word	0xe000ed0c
 8000484:	.word	0x05fa0004

"""

# The shape of the Debug image of the earlier C version: a call into a helper that pushes LR.
BAD_DEBUG = """08000a4c <ExitRun0Mode>:
 8000a4c:	push	{r7, lr}
 8000a4e:	add	r7, sp, #0
 8000a50:	ldr	r2, [pc, #28]	@ (8000a70 <ExitRun0Mode+0x24>)
 8000a52:	ldr	r3, [r2, #12]
 8000a54:	orr.w	r3, r3, #2
 8000a58:	str	r3, [r2, #12]
 8000a5a:	bl	8000a20 <oamr_wait_actvosrdy_or_reset>
 8000a5e:	nop
 8000a60:	pop	{r7, pc}
 8000a70:	.word	0x58024800

"""


class CheckEarlyBoot(unittest.TestCase):
    def test_register_only_listing_passes(self):
        self.assertEqual(c.check_listing(RESET + "\n" + GOOD, 643000), [])

    def test_the_old_debug_shape_fails_on_push_pop_call_and_stores(self):
        errors = c.check_listing(RESET + "\n" + BAD_DEBUG)
        text = "\n".join(errors)
        self.assertIn("must not use the stack", text)
        self.assertIn("must not call", text)
        self.assertIn("fall off", text)

    def test_a_tail_call_into_a_helper_that_pushes_fails(self):
        # The Debug image of the first bounded version: ExitRun0Mode branches to a helper.
        tail = """0800056c <ExitRun0Mode>:
 800056c:	ldr	r2, [pc, #12]	@ (800057c <ExitRun0Mode+0x10>)
 800056e:	ldr	r3, [r2, #12]
 8000570:	orr.w	r3, r3, #2
 8000574:	str	r3, [r2, #12]
 8000576:	b.w	8000540 <oamr_wait_actvosrdy_or_reset>
 800057a:	nop
 800057c:	.word	0x58024800

"""
        errors = c.check_listing(RESET + "\n" + tail)
        self.assertTrue(any("tail call" in e for e in errors), errors)

    def test_store_through_a_register_that_is_not_a_literal_fails(self):
        bad = GOOD.replace("str	r3, [r2, #12]", "str	r3, [r4, #12]")
        self.assertTrue(any("not a flash literal" in e for e in c.check_listing(RESET + "\n" + bad)))

    def test_store_to_the_wrong_register_fails(self):
        bad = GOOD.replace("str	r3, [r2, #12]", "str	r3, [r2, #16]")
        self.assertTrue(any("not an allowed early-boot register" in e for e in c.check_listing(RESET + "\n" + bad)))

    def test_a_register_overwritten_before_the_store_is_no_longer_known(self):
        bad = GOOD.replace("orr.w	r3, r3, #2", "mov	r2, r3")
        self.assertTrue(any("not a flash literal" in e for e in c.check_listing(RESET + "\n" + bad)))

    def test_wrong_read_count_literal_fails(self):
        self.assertTrue(any("read count" in e for e in c.check_listing(RESET + "\n" + GOOD, 640001)))

    def test_missing_functions_fail(self):
        self.assertIn("ExitRun0Mode not found", c.check_listing(RESET))
        self.assertIn("Reset_Handler not found", c.check_listing(GOOD))

    def test_reset_handler_that_stores_before_the_call_fails(self):
        bad = RESET.replace(" 8006714:", " 8006712:	push	{r4, lr}\n 8006714:")
        self.assertTrue(any("must be bl ExitRun0Mode" in e for e in c.check_listing(bad + "\n" + GOOD)))

    def test_reset_handler_without_the_call_fails(self):
        bad = RESET.replace("bl	8000450 <ExitRun0Mode>", "nop")
        self.assertTrue(any("does not call ExitRun0Mode" in e for e in c.check_listing(bad + "\n" + GOOD)))

    # The four ways a listing check that only looks for the known-bad patterns lets a bad image through (independent
    # firmware audit, 19 Dec round-4 spot-check). The checker must fail closed: each of these must be an error.
    def test_an_earlier_call_in_reset_handler_fails(self):
        bad = RESET.replace(" 8006714:\tbl\t8000450 <ExitRun0Mode>",
                            " 8006712:\tbl\t8000999 <helper>\n 8006714:\tbl\t8000450 <ExitRun0Mode>")
        self.assertNotEqual(bad, RESET)
        self.assertTrue(c.check_listing(bad + "\n" + GOOD, 643000), "an earlier bl in Reset_Handler was accepted")

    def test_reset_handler_must_start_with_the_exact_prefix(self):
        bad = RESET.replace("ldr.w\tsp, [pc, #56]\t@ 800674c <LoopForever+0x2>", "nop")
        self.assertNotEqual(bad, RESET)
        self.assertTrue(c.check_listing(bad + "\n" + GOOD, 643000), "a Reset_Handler without the SP load first was accepted")

    def test_an_indirect_branch_in_the_early_routine_fails(self):
        bad = GOOD.replace(" 8000458:\tstr\tr3, [r2, #12]\n", " 8000458:\tstr\tr3, [r2, #12]\n 8000459:\tbx\tr4\n")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(c.check_listing(RESET + "\n" + bad, 643000), "bx r4 was accepted")

    def test_a_stack_load_in_the_early_routine_fails(self):
        bad = GOOD.replace(" 8000452:\tldr\tr3, [r2, #12]\n", " 8000452:\tldr\tr3, [r2, #12]\n 8000453:\tldr\tr5, [sp, #4]\n")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(c.check_listing(RESET + "\n" + bad, 643000), "a load through sp was accepted")

    def test_a_writeback_store_then_a_store_at_an_unintended_offset_fails(self):
        bad = GOOD.replace(" 8000458:\tstr\tr3, [r2, #12]\n",
                           " 8000458:\tstr\tr3, [r2, #12]!\n 8000459:\tstr\tr3, [r2, #12]\n")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(c.check_listing(RESET + "\n" + bad, 643000), "a writeback store followed by another store was accepted")

    def test_a_post_indexed_store_fails(self):
        bad = GOOD.replace("str\tr3, [r2, #12]", "str\tr3, [r2], #12")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(c.check_listing(RESET + "\n" + bad, 643000), "a post-indexed store was accepted")

    # Fail closed: the allow-list, the data-flow and the exact prefix (round 5, F3).
    def edit(self, old, new, listing=None):
        listing = GOOD if listing is None else listing
        self.assertIn(old, listing)
        return listing.replace(old, new)

    def errors_of(self, listing):
        return c.check_listing(RESET + "\n" + listing, 643000)

    def test_an_unknown_instruction_is_an_error(self):
        for ins in ("mrs\tr0, primask", "msr\tprimask, r0", "svc\t0", "vmov\ts0, r0", "udiv\tr0, r1, r2", "ldrex\tr0, [r2]"):
            bad = self.edit(" 8000454:\torr.w\tr3, r3, #2\n", " 8000454:\torr.w\tr3, r3, #2\n 8000455:\t%s\n" % ins)
            self.assertTrue(any("allow-list" in e or "operand" in e or "not allowed" in e for e in self.errors_of(bad)), ins)

    def test_indirect_and_stack_forms_are_errors(self):
        for ins in ("blx\tr3", "bx\tr4", "mov\tpc, r4", "ldr\tpc, [r2, #4]", "ldr\tr0, [sp]", "str\tr0, [sp, #-4]!",
                    "ldr\tr0, [r2, r3]", "ldr\tr0, [r2, #4]!", "ldr\tr0, [r2], #4", "add\tr0, sp, #4", "push\t{r4}", "pop\t{r4}"):
            bad = self.edit(" 8000454:\torr.w\tr3, r3, #2\n", " 8000454:\torr.w\tr3, r3, #2\n 8000455:\t%s\n" % ins)
            self.assertTrue(self.errors_of(bad), ins)

    def test_a_load_from_an_address_that_is_not_listed_fails(self):
        bad = self.edit("ldr\tr3, [r2, #12]", "ldr\tr3, [r2, #32]")
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

    def test_a_store_to_ram_through_a_literal_fails(self):
        bad = self.edit(" 8000474:\tbx\tlr\n", " 8000473:\tstr\tr3, [r1, #0]\n 8000474:\tbx\tlr\n")
        bad = bad.replace("\tldr\tr1, [pc, #20]\t@ (8000480 <ExitRun0Mode+0x30>)", "\tldr\tr1, [pc, #20]\t@ (8000488 <ExitRun0Mode+0x38>)")
        bad = bad.replace(" 8000484:\t.word\t0x05fa0004\n", " 8000484:\t.word\t0x05fa0004\n 8000488:\t.word\t0x2001fff8\n")
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

    def test_a_base_register_that_is_constant_on_one_path_only_fails(self):
        # r2 is the PWR literal on the fall-through path, but a second path reaches the store with r2 set to something else.
        bad = self.edit(" 800045a:\tldr\tr3, [pc, #32]\t@ (800047c <ExitRun0Mode+0x2c>)\n",
                        " 8000459:\tcbz\tr0, 800045e <ExitRun0Mode+0xe>\n 800045a:\tldr\tr3, [pc, #32]\t@ (800047c <ExitRun0Mode+0x2c>)\n 800045c:\tmov\tr2, r0\n 800045e:\tldr\tr1, [r2, #4]\n")
        self.assertTrue(any("not a flash literal on every path" in e for e in self.errors_of(bad)))

    def test_a_branch_into_the_literal_pool_or_out_of_the_function_fails(self):
        bad = self.edit("bne.n\t8000474 <ExitRun0Mode+0x24>", "bne.n\t8000478 <ExitRun0Mode+0x28>")
        self.assertTrue(any("not an instruction" in e for e in self.errors_of(bad)))
        bad = self.edit("bne.n\t8000474 <ExitRun0Mode+0x24>", "bne.w\t8000a00 <other>")
        self.assertTrue(any("tail call" in e for e in self.errors_of(bad)))

    def test_a_function_that_can_fall_off_its_end_fails(self):
        bad = self.edit(" 8000474:\tbx\tlr\n", " 8000474:\tmovs\tr0, #0\n")
        self.assertTrue(any("fall off" in e or "no return" in e for e in self.errors_of(bad)))

    def test_unreachable_code_fails(self):
        bad = self.edit(" 8000474:\tbx\tlr\n", " 8000474:\tbx\tlr\n 8000475:\tstr\tr3, [r2, #12]\n 8000476:\tbx\tlr\n")
        self.assertTrue(any("unreachable" in e for e in self.errors_of(bad)))

    def test_a_join_of_a_constant_and_an_unknown_register_is_unknown_in_either_order(self):
        # Two paths reach 8000462: one with r2 = the PWR literal, one with r2 copied from r0. Whichever the checker
        # visits last, the base of the load there is not a literal on every path.
        join = """08000450 <ExitRun0Mode>:
 8000450:\tldr\tr2, [pc, #20]\t@ (8000468 <ExitRun0Mode+0x18>)
 8000452:\tcbnz\tr0, 8000460 <ExitRun0Mode+0x10>
 8000454:\tmov\tr2, r0
 8000456:\tb.n\t8000462 <ExitRun0Mode+0x12>
 8000458:\tnop
 800045a:\tnop
 800045c:\tnop
 800045e:\tnop
 8000460:\tldr\tr2, [pc, #4]\t@ (8000468 <ExitRun0Mode+0x18>)
 8000462:\tldr\tr1, [r2, #4]
 8000464:\tbx\tlr
 8000466:\t.short\t0x0000
 8000468:\t.word\t0x58024800

"""
        self.assertTrue(any("not a flash literal on every path" in e for e in self.errors_of(join)), self.errors_of(join))

    def test_the_sp_literal_must_be_the_top_of_ram(self):
        bad = RESET.replace(".word\t0x20020000", ".word\t0x20010000")
        self.assertTrue(any("not the top of RAM" in e for e in c.check_listing(bad + "\n" + GOOD, 643000)))

    def test_the_real_shape_passes(self):
        self.assertEqual(self.errors_of(GOOD), [])

    def test_header_value_is_read(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".h", delete=False) as f:
            f.write("#define OAMR_EARLY_PWR_READY_MAX_READS 643000\n")
        self.assertEqual(c.header_reads(f.name), 643000)
        os.unlink(f.name)


if __name__ == "__main__":
    unittest.main()

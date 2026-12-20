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

# The Release image of this build: 3 attempts, then a park (see ExitRun0Mode in system_stm32h7xx.c).
GOOD = """08000450 <ExitRun0Mode>:
 8000450:	ldr	r0, [pc, #132]	@ (80004d8 <ExitRun0Mode+0x88>)
 8000452:	ldr	r1, [pc, #136]	@ (80004dc <ExitRun0Mode+0x8c>)
 8000454:	movs	r3, #0
 8000456:	ldr.w	r2, [r0, #208]	@ 0xd0
 800045a:	tst.w	r2, #16777216	@ 0x1000000
 800045e:	beq.n	8000470 <ExitRun0Mode+0x20>
 8000460:	ldr	r2, [r1, #0]
 8000462:	ldr	r0, [pc, #124]	@ (80004e0 <ExitRun0Mode+0x90>)
 8000464:	eors	r2, r0
 8000466:	cmp	r2, #3
 8000468:	bhi.n	8000470 <ExitRun0Mode+0x20>
 800046a:	mov	r3, r2
 800046c:	cmp	r3, #3
 800046e:	beq.n	80004c6 <ExitRun0Mode+0x76>
 8000470:	ldr	r2, [pc, #112]	@ (80004e4 <ExitRun0Mode+0x94>)
 8000472:	ldr	r0, [r2, #12]
 8000474:	orr.w	r0, r0, #2
 8000478:	str	r0, [r2, #12]
 800047a:	ldr	r0, [pc, #108]	@ (80004e8 <ExitRun0Mode+0x98>)
 800047c:	ldr	r1, [r2, #4]
 800047e:	tst.w	r1, #8192	@ 0x2000
 8000482:	bne.n	80004ae <ExitRun0Mode+0x5e>
 8000484:	subs	r0, #1
 8000486:	bne.n	800047c <ExitRun0Mode+0x2c>
 8000488:	adds	r3, #1
 800048a:	ldr	r0, [r2, #0]
 800048c:	orr.w	r0, r0, #256	@ 0x100
 8000490:	str	r0, [r2, #0]
 8000492:	ldr	r0, [r2, #0]
 8000494:	ldr	r0, [pc, #72]	@ (80004e0 <ExitRun0Mode+0x90>)
 8000496:	orrs	r3, r0
 8000498:	ldr	r1, [pc, #64]	@ (80004dc <ExitRun0Mode+0x8c>)
 800049a:	str	r3, [r1, #0]
 800049c:	ldr	r0, [r1, #0]
 800049e:	cmp	r0, r3
 80004a0:	bne.n	80004c6 <ExitRun0Mode+0x76>
 80004a2:	ldr	r1, [pc, #72]	@ (80004ec <ExitRun0Mode+0x9c>)
 80004a4:	ldr	r2, [pc, #72]	@ (80004f0 <ExitRun0Mode+0xa0>)
 80004a6:	str	r2, [r1, #0]
 80004a8:	dsb	sy
 80004ac:	b.n	80004ac <ExitRun0Mode+0x5c>
 80004ae:	ldr	r1, [pc, #44]	@ (80004dc <ExitRun0Mode+0x8c>)
 80004b0:	ldr	r0, [r1, #0]
 80004b2:	cmp	r0, #0
 80004b4:	beq.n	80004c4 <ExitRun0Mode+0x74>
 80004b6:	ldr	r0, [r2, #0]
 80004b8:	orr.w	r0, r0, #256	@ 0x100
 80004bc:	str	r0, [r2, #0]
 80004be:	ldr	r0, [r2, #0]
 80004c0:	movs	r0, #0
 80004c2:	str	r0, [r1, #0]
 80004c4:	bx	lr
 80004c6:	ldr	r0, [pc, #16]	@ (80004d8 <ExitRun0Mode+0x88>)
 80004c8:	mov.w	r1, #65536	@ 0x10000
 80004cc:	str.w	r1, [r0, #208]	@ 0xd0
 80004d0:	dsb	sy
 80004d4:	wfi
 80004d6:	b.n	80004d4 <ExitRun0Mode+0x84>
 80004d8:	.word	0x58024400
 80004dc:	.word	0x58004050
 80004e0:	.word	0x4f410000
 80004e4:	.word	0x58024800
 80004e8:	.word	0x0009cfb8
 80004ec:	.word	0xe000ed0c
 80004f0:	.word	0x05fa0004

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

CALL = "orr.w\tr0, r0, #2\n"      # a line of the PWR_CR3 sequence, after which an extra instruction is inserted
CR3_STORE = "\tstr\tr0, [r2, #12]\n"


def after(listing, anchor, extra):
    """The listing with one more instruction line after the first line that contains anchor."""
    out, done = [], False
    for line in listing.splitlines(keepends=True):
        out.append(line)
        if not done and anchor in line:
            out.append(" 8000fff:\t%s\n" % extra)
            done = True
    assert done, anchor
    return "".join(out)


class CheckEarlyBoot(unittest.TestCase):
    def errors_of(self, listing, reads=643000):
        return c.check_listing(RESET + "\n" + listing, reads)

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
        bad = GOOD.replace("str\tr0, [r2, #12]", "str\tr0, [r4, #12]")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(any("not a flash literal" in e for e in self.errors_of(bad)))

    def test_store_to_the_wrong_register_fails(self):
        bad = GOOD.replace("str\tr0, [r2, #12]", "str\tr0, [r2, #16]")
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

    def test_a_register_overwritten_before_the_store_is_no_longer_known(self):
        bad = GOOD.replace(" 8000474:\torr.w\tr0, r0, #2\n", " 8000474:\tmov\tr2, r0\n")
        self.assertTrue(any("not a flash literal" in e for e in self.errors_of(bad)))

    def test_wrong_read_count_literal_fails(self):
        self.assertTrue(any("read count" in e for e in self.errors_of(GOOD, 640001)))

    def test_missing_functions_fail(self):
        self.assertIn("ExitRun0Mode not found", c.check_listing(RESET))
        self.assertIn("Reset_Handler not found", c.check_listing(GOOD))

    def test_reset_handler_that_stores_before_the_call_fails(self):
        bad = RESET.replace(" 8006714:", " 8006712:	push	{r4, lr}\n 8006714:")
        self.assertTrue(any("must be bl ExitRun0Mode" in e for e in c.check_listing(bad + "\n" + GOOD)))

    def test_reset_handler_without_the_call_fails(self):
        bad = RESET.replace("bl	8000450 <ExitRun0Mode>", "nop")
        self.assertTrue(any("does not call ExitRun0Mode" in e for e in c.check_listing(bad + "\n" + GOOD)))

    # The four ways a check that only looks for known-bad patterns lets a bad image through (independent firmware audit,
    # 19 Dec round-4 spot-check). The checker fails closed: each of these is an error.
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
        bad = after(GOOD, CALL, "bx\tr4")
        self.assertTrue(self.errors_of(bad), "bx r4 was accepted")

    def test_a_stack_load_in_the_early_routine_fails(self):
        bad = after(GOOD, CALL, "ldr\tr5, [sp, #4]")
        self.assertTrue(self.errors_of(bad), "a load through sp was accepted")

    def test_a_writeback_store_then_a_store_at_an_unintended_offset_fails(self):
        bad = GOOD.replace(CR3_STORE, "\tstr\tr0, [r2, #12]!\n 8000479:\tstr\tr0, [r2, #12]\n")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(self.errors_of(bad), "a writeback store followed by another store was accepted")

    def test_a_post_indexed_store_fails(self):
        bad = GOOD.replace("str\tr0, [r2, #12]", "str\tr0, [r2], #12")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(self.errors_of(bad), "a post-indexed store was accepted")

    # Fail closed: the allow-list, the data-flow and the exact prefix (round 5, F3).
    def test_an_unknown_instruction_is_an_error(self):
        for ins in ("mrs\tr0, primask", "msr\tprimask, r0", "svc\t0", "vmov\ts0, r0", "udiv\tr0, r1, r2", "ldrex\tr0, [r2]"):
            self.assertTrue(self.errors_of(after(GOOD, CALL, ins)), ins)

    def test_indirect_and_stack_forms_are_errors(self):
        for ins in ("blx\tr3", "bx\tr4", "mov\tpc, r4", "ldr\tpc, [r2, #4]", "ldr\tr0, [sp]", "str\tr0, [sp, #-4]!",
                    "ldr\tr0, [r2, r3]", "ldr\tr0, [r2, #4]!", "ldr\tr0, [r2], #4", "add\tr0, sp, #4", "push\t{r4}", "pop\t{r4}"):
            self.assertTrue(self.errors_of(after(GOOD, CALL, ins)), ins)

    def test_a_load_from_an_address_that_is_not_listed_fails(self):
        bad = GOOD.replace("ldr\tr0, [r2, #12]", "ldr\tr0, [r2, #32]")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

    def test_a_store_to_ram_through_a_literal_fails(self):
        bad = GOOD.replace(".word\t0xe000ed0c", ".word\t0x2001fff8")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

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

    def test_a_branch_into_the_literal_pool_or_out_of_the_function_fails(self):
        bad = GOOD.replace("bne.n\t80004ae <ExitRun0Mode+0x5e>", "bne.n\t80004d8 <ExitRun0Mode+0x88>")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(any("not an instruction" in e for e in self.errors_of(bad)))
        bad = GOOD.replace("bne.n\t80004ae <ExitRun0Mode+0x5e>", "bne.w\t8000a00 <other>")
        self.assertTrue(any("tail call" in e for e in self.errors_of(bad)))

    def test_a_function_that_can_fall_off_its_end_fails(self):
        bad = GOOD.replace(" 80004d6:\tb.n\t80004d4 <ExitRun0Mode+0x84>\n", " 80004d6:\tmovs\tr0, #0\n")
        self.assertNotEqual(bad, GOOD)
        self.assertTrue(any("fall off" in e for e in self.errors_of(bad)))

    def test_unreachable_code_fails(self):
        bad = GOOD.replace(" 80004d6:\tb.n\t80004d4 <ExitRun0Mode+0x84>\n", " 80004d6:\tb.n\t80004d4 <ExitRun0Mode+0x84>\n 80004d7:\tstr\tr0, [r2, #12]\n 80004d8:\tb.n\t80004d4 <ExitRun0Mode+0x84>\n")
        self.assertTrue(any("unreachable" in e for e in self.errors_of(bad)))

    def test_the_sp_literal_must_be_the_top_of_ram(self):
        bad = RESET.replace(".word\t0x20020000", ".word\t0x20010000")
        self.assertTrue(any("not the top of RAM" in e for e in c.check_listing(bad + "\n" + GOOD, 643000)))

    # Round 5: the retry count and the park.
    def test_every_store_of_the_retry_count_and_the_park_is_required(self):
        for label, olds in (("RTC_BKP0R", ("\tstr\tr3, [r1, #0]\n", "\tstr\tr0, [r1, #0]\n")),
                            ("RCC_RSR", ("\tstr.w\tr1, [r0, #208]\t@ 0xd0\n",)),
                            ("PWR_CR1", ("\tstr\tr0, [r2, #0]\n",)),
                            ("SCB_AIRCR", ("\tstr\tr2, [r1, #0]\n",)),
                            ("PWR_CR3", (CR3_STORE,))):
            bad = GOOD
            for old in olds:
                self.assertIn(old, bad, label)
                bad = bad.replace(old, "\tnop\n")
            errors = self.errors_of(bad)
            self.assertTrue(any("expected the stores" in e and label in e.split("missing")[1].split("found")[0] for e in errors), (label, errors))

    def test_the_park_may_not_leave_the_register_set(self):
        # A park that touches a clock register (RCC_CR) instead of RCC_RSR.
        bad = GOOD.replace("str.w\tr1, [r0, #208]\t@ 0xd0", "str.w\tr1, [r0, #0]")
        self.assertTrue(any("not an allowed early-boot register" in e for e in self.errors_of(bad)))

    def test_header_value_is_read(self):
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".h", delete=False) as f:
            f.write("#define OAMR_EARLY_PWR_READY_MAX_READS 643000\n")
        self.assertEqual(c.header_reads(f.name), 643000)
        os.unlink(f.name)


if __name__ == "__main__":
    unittest.main()

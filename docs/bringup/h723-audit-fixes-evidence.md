# H723 base port: evidence for the three audit fixes (H1, H4, H7)

Build and simulation evidence for the three findings of the independent firmware audit of 18 Dec that
apply to this branch, in the order they were fixed. **Nothing here is a hardware result.** Host tests,
Renode and compilation do not prove pin, timing, watchdog or reset behaviour on the board; what only
the board can show is in [the bench checklist](h723-phase1-bench-checklist.md) (items 17 to 20). The
earlier record, [h723-phase1-build-evidence](h723-phase1-build-evidence.md), covers the commits up to
the Phase 1 round and is not changed.

Environment of the runs below: Debian 13 x86_64 sandbox, gcc 13.3.0 (Debian 13.3.0-16, the compiler
major version of the CI runners) with AddressSanitizer and UndefinedBehaviorSanitizer for the host
tests, CMake 3.31.6, Ninja 1.12.1, Arm GNU Toolchain 13.2.rel1 (`arm-none-eabi-gcc 13.2.1 20231009`,
x86_64 tarball, SHA-256 `6cd1bbc1d9ae57312bcd169ae283153a9572bd6a8e4eeae2fedfbc33b115fdbb`), Renode 1.17.1.
All builds with one job. The CI workflows install the Ubuntu 24.04 package of the same 13.2.rel1
release; the CI results are reported on the pull request, not here.

## H1: a stopped TIM13 could keep the watchdog fed

**Refined by "H1, second round" below** (independent firmware audit, 19 Dec spot-check): the window and the wrap counting described here had residual defects.

Commit `ad2d58b`. The clock compared only the last call's fine delta with the last call's HAL tick
delta and then moved both baselines, so a stopped counter with the tick advancing 1 ms per call passed
every call. It now also compares the cumulative totals over a window of 20 reference ms and latches
`OAMR_TICK_FAILED` (see `firmware/timebase/include/oamr/tick_clock.h` and the baseline, section
"Clock health").

| Check | Result |
|---|---|
| `test_tick_clock` (22 tests, 10546 checks): stopped counter with 1 ms steps (fails at the 20th step, 19 are OK), 0 or 1 ms steps (fails when 20 reference ms are complete), 1 to 60 ms steps, alternating 5 and 1 ms steps, counters at 70, 130, 200, 50 and 0 percent of their rate, the latch (time keeps following the reference, the epoch changes once, only init clears it), and healthy runs across the 16-bit and 32-bit wraps, with sub-millisecond polling, 1 s gaps and 1 percent rate errors for 300,000 steps each | pass |
| `test_board_loop_clock` (8 tests): the real `board_loop.c` with host stand-ins; the last watchdog refresh is at most 20 reference ms after the stop and none follows, in 100,000 further passes, for four step patterns; the latch survives a counter that restarts; a 3 ms reference stall that catches up is not a failure | pass |
| With the window disabled (mutation) | the stopped-counter and latch tests fail (6 of 8 loop tests, 3 unit tests) |

Image of this commit (Release / Debug, text data bss): 31400 16 7504 / 65412 16 7520; Release `.elf`
`63846b57006833ba93e244bf4bd5caba1d6c9da8c15af46970d7dd06547da7a7`, `.bin`
`41142222ec93aa1d45a121fc878f49f8b8eec51d2df5464fa850070e500c50ed`, `.hex`
`68372b5d553dd3387d7a7055504fa7a8b5635e43dcd668e5e4b31a6823908833`; Debug `.bin`
`3fec627ba9793cebde88e45b2926fa8cce3bb71493a7b1657d62b936cf8d37c7`, `.hex`
`5d6584871cc9d78d748edb2f8e1f7de3f12383be79dbdce1f2ceeec4a69974e3`. 0 compiler warnings.

## H1, second round: proof that the counter runs, separate from time

Independent firmware audit, 19 Dec spot-check. Three residual defects of the first fix (`ad2d58b`) and what changed
(see the baseline, "Clock health", for the design):

| Defect | Evidence before | Change and test |
|---|---|---|
| Inferred whole wraps counted as measured progress | a constant count sampled every 65 ms passed 10,000 / 10,000 updates | only a step with no inferred wrap proves the counter; `test_constant_count_sampled_every_65_ms_proves_nothing` (gaps 3 to 100 ms, never moving counter: usable only while the start-up proof is fresh, never failed, never proven again) and `test_the_65_ms_constant_count_of_the_audit` (the real `board_loop.c`: at most 1 refresh of 10,000; a running counter at 65 ms keeps all 10,000) |
| Window phase | 18 healthy ms then a freeze: last usable at 39 ms, failed at 40 ms, i.e. 21 ms after the freeze | the running difference is checked at every proven step; `test_detection_bound_holds_for_every_phase` (service and plain init, three step patterns, freeze after 0 to 69 healthy ms: last usable at most 5 reference ms after the freeze) and the same at the loop level for 45 phases and three patterns in `test_board_loop_clock` |
| No jump latch | a 3 ms HAL-tick stall or a counter jump was reported and then forgotten | `oamr_tick_clock_init_service` (used by `board_clock_init`) latches RESYNCED and BACKWARDS: `test_jump_latch_in_service_mode`, `test_a_jump_is_latched`, `test_a_reference_stall_of_3_ms_is_a_jump_and_is_latched`; the limit is a test too: `test_a_phase_matched_reinitialisation_is_not_detectable` |

Also: a running counter stays usable at every sampling gap up to 63 ms (`test_running_counter_sampled_slowly_stays_usable`
and the loop at periods of 10, 20, 30, 45 and 63 ms; a healthy 45 ms stall every 200 passes loses no refresh); after a healthy
stall longer than the proof age the refresh resumes exactly one window (20 passes of 1 ms) later
(`test_stall_longer_than_the_proof_age_recovers_after_one_window`, `test_the_unusable_clock_stops_the_refresh_until_a_window_completes`);
`test_the_time_guard_for_other_pollers` shows the `board_loop_time_valid()` pattern for pollers outside the loop block.
The existing wrap and long-stall tests are unchanged and pass (the statuses of time reconstruction did not change).

Mutations (each applied alone to a copy of the sources, the tests run): the proof never going stale fails 6 tests; checking the
running difference only when the window is complete (the defect above) fails 8, including the phase tests at the unit and
loop level; removing the jump latch fails 4. `test_board_config` asserts nothing new; the static asserts in
`oamr_board_config.h` keep the proof age (80 ms) below the shortest run period (95.2 ms).

Image of this commit (Release / Debug, text data bss): 31556 16 7520 / 65788 16 7536 (a few hundred bytes more than the
previous commit); Release `.elf` `ef6ac4d3a99422f089a6c2d1f029300207c54aa2c5eb2124b48a358af5aaa3be`, `.bin`
`d156e2f889ae2b278c42ddd73dfd6aabd17de193bdea55d623ab820b9f319df2`, `.hex`
`c381aa8ea842caf28844b07231c6823b218474e076d191373e18d1b99d17cfa8`; Debug `.bin`
`38b74a0ac6da6df7aa8ddf0745efa366b545f8f041f3da7c6d628333b299b106`, `.hex`
`5eb6805ca101a3f127c44bdc0fd3c9f8e98a4914c9b30d85092463e9ee768e20` (the Debug `.elf` embeds the build path). 0 compiler
warnings; the early-boot disassembly check, the DMA, memory-policy and FDCAN checks pass. Host tests with ASan and UBSan from a fresh clone:
`base_io` 14/14, `common` 1/1, `drive` 11/11; `tools/ci` 78 tests and `tests/renode/early_boot` 5 tests.

## H1, third round: the clock starts unproven and the watchdog follows progress

Independent firmware audit, 19 Dec round-4 spot-check (blocker H1). Counterexamples, all red on 083b195 in commit `53f934a`
(CI run below) and green after the fix:

| Counterexample | Test | Result before | Result after |
|---|---|---|---|
| An unchanged first pass | `test_an_unchanged_first_pass_is_invalid_and_does_not_refresh` | valid, refreshed once | invalid, no refresh (and the same for 8 more passes) |
| Time valid from the first sample | `test_time_becomes_valid_only_after_a_completed_proof_window`, `test_a_clock_starts_unproven_and_is_proven_by_a_completed_window` | valid at pass 1 | valid at pass 20 (window of 20 ms) |
| Both inputs frozen after 40 healthy ms | `test_both_inputs_frozen_after_40_ms_stop_time_and_the_refresh`, `test_a_proof_does_not_survive_a_freeze_of_both_inputs` | 10,000 refreshes in 10,000 passes | 0 refreshes, time invalid after at most 16 passes, the inputs and the A/M reading dropped |
| TIM13 frozen 65 ms (130, 1000) after the first sample | `test_a_frozen_tim13_65_ms_after_the_first_sample_is_invalid` | valid on the start credit | invalid, no refresh |
| A constant count every 65 ms | `test_the_65_ms_constant_count_never_refreshes_even_once` | one refresh | none |
| A reference that does not advance | `test_the_start_does_not_age_into_proof_when_the_reference_stands_still` | usable for ever | never usable |

The class is "every path that reports time valid or serves the independent watchdog": one judge (`board_clock_usable` in
`board_loop_pass()`), one refresh behind the loop gate and `board_clock_take_progress()`, and no `oamr_tick_status_ok()` in board code
(`test_every_path_that_reports_time_valid_goes_through_the_proof`). The users of equal time (`board_sense_fresh`, the debounce) are
only reached from the valid branch; with both inputs frozen they see at most 8 passes of equal time before the branch is closed.

Healthy cases that changed on purpose: the first 19 passes of 1 ms are invalid (they refresh nothing), a loop faster than the HAL
tick refreshes once per HAL tick (100,000 refreshes for 400,000 passes in the test), and the running-counter tests expect the usable
state from the first completed window. They are otherwise unchanged: the long runs, the slow-sampling gaps up to 63 ms, the
45 ms stall, the freeze at every phase (at most 5 reference ms from the freeze to the last usable pass), the jump latch.

**Unconfirmed (bench item 22).** The 8-pass rule assumes that the shortest loop pass is at least 1 us, a fine tick of TIM13: an
estimate from the cost of the 64-bit divisions in the time conversion, not a measurement. The time from the start to the first
refresh and the behaviour after a 60 ms halt are host-model results, not measured. A common-mode freeze that also stops the loop
is not detectable by the loop and is caught by the independent watchdog: the loop is not running to refresh it.

## H1, closing check of round 5: only measured progress of TIM13 serves the watchdog

Independent firmware audit, 20 Dec round-5 closing check, finding B1 (partly). The audit's probe: after a healthy proof, the HAL tick advanced by
65 ms with TIM13 unchanged gave valid = 1, one additional reload and a proof age of 65 ms, because the inferred whole wrap set `progress_pending`. The time is
right (the reference says how many wraps) and the proof is still fresh, so the status and the validity were correct; but the step measured nothing about TIM13, and a reload
is a statement about TIM13. Red on f2e775f in commit `9efb57a`.

The class is "every step that infers rather than measures". `progress_pending` is now set only in the branch that measured: no whole wrap inferred, the raw delta of the
fine counter within the tolerance of the elapsed reference time, **and** at least one fine tick and one reference millisecond in the step. Everything else gives no
reload: an inferred wrap (64 to 66 ms for a 16-bit counter at 1 MHz), RESYNCED and BACKWARDS (they clear any pending progress), a latched failure, a step with no TIM13 tick
(inside the tolerance of 2 ms, so not yet a failure), and a step in which the reference did not move. A normal 1 ms healthy step is measured and reloads once;
a loop that only infers wraps never reloads and loses its validity when the proof ages out (`test_a_loop_that_only_infers_wraps_never_reloads`).

Tests: `test_an_inferred_wrap_after_a_healthy_proof_gives_no_extra_reload`, `test_a_loop_that_only_infers_wraps_never_reloads`,
`test_a_measured_step_gives_progress_once_and_an_inferred_wrap_gives_none`, `test_a_step_in_which_tim13_did_not_move_gives_no_progress`,
`test_a_healthy_measured_step_after_an_inferred_wrap_serves_again`, `test_a_resync_or_a_backwards_step_gives_no_progress`. Everything else of the clock check is unchanged.

**Unconfirmed.** That every reload on the board follows a fine-counter tick that really came from a running TIM13 is shown by the host model, not by a measurement
(bench item 22 stays: the shortest pass, the repeated clock reads from interrupts, the time to the first reload). A fast healthy loop can still withhold validity for a few
passes; no wall-time bound on the detection follows when both inputs freeze.

## IWDG debug-halt policy, option B (Debug freezes, Release does not)

Independent firmware audit, 19 Dec spot-check. The freeze bit (`DBGMCU_APB4FZ1.DBG_IWDG1`, bit 18) was set in every build,
so a Release image on a robot with a debugger attached and the core halted (a breakpoint, a "halt after reset", a
probe that stops the core at connect) had no watchdog, and nothing in the repository said so. Option B of the audit:

| Build | `board_watchdog_configure_debug_halt()` | A halted core |
|---|---|---|
| Debug (`DEBUG` is defined by `cmake/stm32cubemx`) | `__HAL_DBGMCU_FREEZE_IWDG1()` | the counter stops, a breakpoint does not reset the board |
| Release | `__HAL_DBGMCU_UnFreeze_IWDG1()` | the counter keeps running, a halted core is reset like a hung one |

The Release build clears the bit explicitly because `DBGMCU_APB4FZ1` is not reset by a system reset: a bit left by an
earlier debug session (or by a Debug image that was flashed before) would otherwise stay set across a reset into the
Release image. The call stays before `board_watchdog_start_boot()` (the contract test still checks the order).

Checks: `test_iwdg_debug_halt_policy_depends_on_the_build_type` (the Debug branch has the freeze and no unfreeze, the Release
branch the reverse, exactly one of each in the file, nothing else touches the bit); `tools/ci/check_iwdg_freeze.py` in the
firmware CI looks at the linked image of each preset (an ORR of 0x40000 in the Debug function, a BIC of 0x40000 and no ORR in
the Release one; five unit tests, including both wrong-build cases). Not verified on hardware, bench items 7 and 21: that a halted
Debug core is not reset, that a halted Release core is, and that the bit really survives a reset and is cleared.

## H4: the regulator-ready wait before main was unbounded

**Superseded by "H4, second round" below** (independent firmware audit, 19 Dec spot-check): the Debug image of this commit wrote to the stack before ACTVOSRDY.

The commit that adds this section (the source of the image below; this file changes only `docs/`).
`Reset_Handler` calls `ExitRun0Mode` before `.data`, `.bss`, SysTick, GPIO and the IWDG exist, and the
vendor code waited for `PWR_CSR1.ACTVOSRDY` with no limit. It now polls at most 640,001 times
(`OAMR_EARLY_PWR_READY_MAX_POLLS`, a design limit, not a datasheet value) and then requests a system
reset. `tests/renode/README.md` says how the Renode check is run; it is not part of any workflow.

| Check | Result |
|---|---|
| `test_early_wait` (8 tests, 2037 checks): flag at the first read, after n reads within the bound, on the last allowed read, one read too late, never (the number of reads is exactly bound + 1 for six bounds and for the board's), other bits set, null function or zero mask, the board's bound is at least 10 ms of one-cycle polls | pass |
| `test_ioc_contract` `test_early_power_wait_is_bounded`: no `while ((PWR->CSR1 & PWR_CSR1_ACTVOSRDY)` is left, nine uses of the bounded wait, the helper resets, the call is still first in `Reset_Handler` before the data copy, the watchdog starts before `SystemClock_Config` | pass |
| Disassembly of `ExitRun0Mode` in the Release image | one loop that reads `PWR_CSR1` (0x58024804) and counts down from 0x9C401 = 640,001, then `dsb`, a write of 0x05FA0004 (`SYSRESETREQ`, with the priority-grouping bits kept) to `SCB_AIRCR` (0xE000ED0C); the only addresses used are PWR (0x58024800) and SCB (0xE000ED00); no RAM address and no call |
| Renode 1.17.1, the real Release image of this commit, PWR registers as memory, other peripherals absent (`tests/renode/early_boot/check_early_boot.py`) | PASS (below) |

Renode result (virtual time; Renode counts instructions, so the durations are not those of the silicon):

```
never-ready: Reset_Handler x7, main x0, SYSRESETREQ x6, unmapped accesses 0      (0.2 s virtual)
ready-at-start: Reset_Handler x1, main x1, SYSRESETREQ x0, unmapped accesses 157
delayed-ready: Reset_Handler x1, main x1, SYSRESETREQ x0, unmapped accesses 157   (flag set after 0.5 ms)
recovers-after-resets: Reset_Handler x4, main x1, SYSRESETREQ x3, unmapped accesses 157
RESULT: PASS
```

"Unmapped accesses" counts accesses to peripherals the model does not have (RCC, GPIO, IWDG, ...). It is
0 in the never-ready case, which therefore reached neither `SystemInit` nor any clock setting, and 157
when the boot goes on, which shows that the detector sees them. The same check on the image of the previous
commit (the unbounded wait) gives, for never-ready, `Reset_Handler x1, main x0, SYSRESETREQ x0`: the core
sits in the loop for the whole 0.2 s (six bounded waits' worth), and the check fails on "the core resets itself".

Image of this commit (Release / Debug, text data bss): 31444 16 7504 / 65600 16 7520; Release `.elf`
`85ecba70aa8672416b1cbd50d890038efe937b1ed038fab5ce4719f55b427ff3`, `.bin`
`bb09e1444ed3467cc99b4c70a96efe8be6d0e17962effc54aa6e679a5ba7472d`, `.hex`
`f2c95a74645f2913190e0e0bd3cda5cae3dba425cb368886b9076e374776012f`; Debug `.bin`
`bf3c2ac16b6c828f17344508ea0834d37d860debe91b75ac3e973ad659b26eb8`, `.hex`
`55cd692c29d076e9af7c50509eaa71972bb8d074776003854f872122e4b39fd3` (the Debug `.elf` embeds the build
path and differs between directories). 0 compiler warnings; the DMA descriptor, memory-policy and FDCAN
checks pass. Reproducible: the same hashes from a fresh clone and from the working tree.

Not shown: the real regulator-ready time, how long the bounded wait really lasts on the chip (several
times the 10 ms minimum, since a poll is a read over the bus bridges), and the state of CYCLE, MAKE and the
inputs during the early reset loop; those are bench items 18 and 19. The later wait for the same flag in
`SystemClock_Config` runs under the boot watchdog and is not changed.

## H4, second round: the pre-ready path is stackless in every build

Independent firmware audit, 19 Dec spot-check. **This supersedes the H4 section above:** the C
implementation described there was register-only in the Release image but, in the Debug image, `ExitRun0Mode`
(0x08000a4c in the CI artifact) branched to `oamr_wait_actvosrdy_or_reset`, which did `push {r7, lr}`, and the
helper stored locals before the first read of PWR_CSR1: a RAM write before ACTVOSRDY, which RM0468 (Rev 3)
section 6.4.1 does not allow in Run* mode. The same disassembly of the control (d7bf88b, built here with the
same toolchain) shows the tail call (`b.w` to the helper) and the helper starting with `push {r7, lr}`.
`ExitRun0Mode` is now naked assembly (`boards/stm32/OpenAMRobot/Core/Src/system_stm32h7xx.c`), the C
`early_wait.h` and its host test are gone, and the count is documented as a lower bound (see the baseline,
section 6, and `oamr_early_boot.h`).

Disassembly of the linked images of this commit (arm-none-eabi-objdump -d, Arm GNU Toolchain 13.2.rel1),
**identical in Debug and Release apart from the addresses**:

```
Release                                             Debug
08006710 <Reset_Handler>:                           0800d938 <Reset_Handler>:
 ldr.w sp, [pc, #56]   ; _estack                     ldr.w sp, [pc, #56]   ; _estack
 bl    8000450 <ExitRun0Mode>                        bl    80004ac <ExitRun0Mode>
08000450 <ExitRun0Mode>:                            080004ac <ExitRun0Mode>:
 ldr  r2, [pc, #36]    ; 0x58024800 (PWR)            ldr  r2, [pc, #36]    ; 0x58024800 (PWR)
 ldr  r3, [r2, #12]    ; PWR_CR3                     ldr  r3, [r2, #12]
 orr.w r3, r3, #2      ; LDOEN                       orr.w r3, r3, #2
 str  r3, [r2, #12]                                  str  r3, [r2, #12]
 ldr  r3, [pc, #32]    ; 0x0009cfb8 = 643000         ldr  r3, [pc, #32]    ; 0x0009cfb8 = 643000
 ldr  r1, [r2, #4]     ; PWR_CSR1  <-- loop          ldr  r1, [r2, #4]     <-- loop
 tst.w r1, #8192       ; ACTVOSRDY                   tst.w r1, #8192
 bne.n ready                                         bne.n ready
 subs r3, #1                                         subs r3, #1
 bne.n loop                                          bne.n loop
 ldr  r1, [pc, #20]    ; 0xe000ed0c (SCB_AIRCR)      ldr  r1, [pc, #20]
 ldr  r2, [pc, #24]    ; 0x05fa0004                  ldr  r2, [pc, #24]
 str  r2, [r1, #0]                                   str  r2, [r1, #0]
 dsb  sy                                             dsb  sy
 b.n  .                ; wait for the reset          b.n  .
ready: bx lr                                        ready: bx lr
```

No push, no pop, no call and no store but PWR_CR3 and SCB_AIRCR; the only memory read is of flash literals and
PWR_CSR1; SP is set and not used. `tools/ci/check_early_boot.py` checks exactly that on every linked image (it
passes on both, and fails on d7bf88b's Debug image: "a branch out of ExitRun0Mode is a tail call", only one of
the two required stores, no return). Its unit tests (11) include the Debug shapes of the rejected version.

| Check | Result |
|---|---|
| `test_early_boot` (4 tests, 100 checks): 643,000 reads is exactly 10.0 ms at 64.3 MHz and one cycle per read; at least 10 ms at every clock in 63.7 to 64.3 MHz; longer for any slower loop; the earlier count of 640,001 would have been 9.95 ms at 64.3 MHz. Proves a lower bound only | pass |
| `test_ioc_contract` `test_early_power_wait_is_bounded`: no `while ((PWR->CSR1...` left, the function is `__attribute__((naked))` with the expected instructions and no `push`, `pop`, `bl` or `sp` in its body, no other supply variant, the call is still first in `Reset_Handler` before the data copy, the watchdog starts before `SystemClock_Config` | pass |
| `tools/ci/check_early_boot.py` on the Release and Debug images; unit tests of the checker | pass; pass (11) |
| Renode early-boot check (Debug and Release), RAM unmapped until ready, and the negative control on d7bf88b Debug; stdio smoke | **not run locally** (the shared sandbox has too little memory for Renode): run by `firmware-renode.yml` in CI, results on the pull request |

Image of this commit (Release / Debug, text data bss): 31432 16 7504 / 65444 16 7520; Release `.elf`
`20b594a335234b1c9bdbe0b235a5fc75d3b65e1857870849b7c3181d126a7c35`, `.bin`
`b4b6ddef4c403a89374d5e0cb157ce9e9bbbf34b562bc629791fc6e6cfceeec1`, `.hex`
`9f6eb0c7bb9f72a364f08573fd796e9e57ca0f9c9ab572bb6cb03ec865d44367`; Debug `.bin`
`bfef61490e60e9c932c0b0cc579108fe0e9ede4ef79265bcab211731c58a687e`, `.hex`
`f90c421a1c6d13380d0fe4be7cd7d3bf5de35c7d72db8422df36b5acfe55890c` (the Debug `.elf` embeds the build path).
0 compiler warnings; the DMA, memory-policy and FDCAN checks pass. The H7 images in the section below are those of
the commit before this one; every later image hash is in the section of its commit.

## H4, third round: the early-boot checker fails closed

Independent firmware audit, 19 Dec round-4 spot-check, row "H4 static checker". The audit's verdict on the **binaries** was
"none of these sequences", and on the **checker** "no as an exhaustive rule": it looked for known-bad patterns, stopped at the first
matching call, tracked literals linearly and did not model writeback or control flow. Four listings that the checker accepted are now
unit tests that must fail (red on 083b195 in 53f934a, run 50552707112): a `bl helper` in `Reset_Handler` before the call, a
`bx r4` in the early routine, a stack load, and a writeback store followed by a store at an unintended offset.

The class is "a check that enumerates what is forbidden": it is replaced by one that enumerates what is allowed.

| Rule | Check |
|---|---|
| The exact reset prefix | the first instruction of `Reset_Handler` loads SP from a flash literal equal to 0x20020000 (the top of RAM), the second is `bl ExitRun0Mode`; nothing else runs before it |
| An allow-list of instructions | register moves, arithmetic and shifts on r0 to r12, compares, conditional and unconditional branches to an instruction of the function, `bx lr`, barriers, `nop`, `wfi`, `wfe`, `ldr` and `str` of the form `[rB]` or `[rB, #imm]`; every other mnemonic (including `push`, `pop`, `bl`, `blx`, `bx rN`, `ldm`, `stm`, `mrs`, `msr`, `svc`) is an error |
| No stack, no pc, no lr as operand | any sp, lr or pc operand other than `ldr rN, [pc, #imm]` and `bx lr` is an error; no writeback, post-index, register offset |
| Constant bases on every path | a forward data-flow over the control-flow graph (merge: equal constants stay, anything else becomes unknown) gives every load and store a base that is a flash literal on every path to it |
| Listed addresses only | loads: PWR_CR1, PWR_CSR1, PWR_CR3, RCC_RSR, RTC_BKP0R; stores: PWR_CR1, PWR_CR3, RCC_RSR, RTC_BKP0R, SCB_AIRCR; at least PWR_CR3 and SCB_AIRCR are stored |
| Closed control flow | no branch out of the function (a tail call), none into the literal pool, no unreachable instruction, the function cannot fall off its end |

The real binaries of this commit pass (Debug and Release). `test_a_join_of_a_constant_and_an_unknown_register_is_unknown_in_either_order`,
`test_the_sp_literal_must_be_the_top_of_ram` and the form tests (`test_indirect_and_stack_forms_are_errors`,
`test_an_unknown_instruction_is_an_error`) are the new regression tests. Mutations of the checker (allow-list ignored, join that keeps the last
path, the prefix not required, writeback accepted) turn 1, 1, 3 and 2 tests red.

**Unconfirmed.** The allow-list is a set of instruction forms in objdump text, not a model of the Cortex-M7: it does not know that `ldr rN, [rB, #imm]`
with a constant base reads a device register without side effects, and it does not cover an exception taken in the early path (a
fault would stack; no pre-ready NMI or fault was qualified, as the audit says). It checks the images of this build with GNU Arm 13.2.rel1.

## H4, round 5: 3 attempts, then park, with the count in a backup register

Independent firmware audit, 19 Dec round-4 spot-check, answer 13, and the owner's decision: no endless reset loop. Red on 083b195 in
53f934a, run 50552707048 (the Renode check: never-ready gave 10 entries and 9 resets in 0.3 s, no park, the count register unused).

**Design** (the code is `ExitRun0Mode` in `system_stm32h7xx.c`, the numbers `oamr_early_boot.h`): the count of failed waits is in `RTC_BKP0R`, trusted only
after a software reset (`RCC_RSR.SFTRSTF`) and only with the marker `0x4F41` in the upper half; a count of 3 parks at the next entry before PWR_CR3 is written; the
park clears the reset flags and sleeps in WFI; a register that does not read back what was written parks at the first failed wait; a ready regulator
clears a count that is not clear. The class is "a bound that depends on state which a reset may or may not preserve": the state is read only under a condition (SFTRSTF)
that says it was written by this code, validated by a marker, read back after the write, and cleared both by success and by the park's own clearing of the flags, so that
a state that survives where it should not (VBAT) or is lost where it should not (a register that cannot be written) can never make the loop longer than 3 waits.

| Scenario (Renode, Debug and Release) | Expected | What it proves |
|---|---|---|
| never-ready | Reset_Handler x4, SYSRESETREQ x3, main x0, count 0x4F410003, RMVF written, no RAM write, no RCC or RTC word but RSR and BKP0R | exactly 3 resets then a park |
| ready-at-start, delayed-ready | main x1, count 0 | no change for a healthy supply |
| recovers-on-attempt-2, -3 | main x1, count cleared | recovery on the 2nd and 3rd wait |
| parked-on-entry | Reset_Handler x1, main x0, PWR_CR3 not written | count 3 after a software reset parks at once, even with a ready flag |
| external-reset-after-park | a fresh sequence of 3, then a park | NRST or a power cycle (SFTRSTF clear) starts again |
| pin-reset-clears-a-stale-count | main x1, count 0 | a stale count does not survive a good boot |
| garbage-in-the-count-register | a fresh sequence | a value that is not a count is 0 |
| count-register-not-writable | Reset_Handler x1, SYSRESETREQ x0 | no count, no loop: park at the first failed wait |

Negative controls that must fail, in the same workflow: the image before the RAM fix (`d7bf88b`: RAM writes before ready) and the endless-reset-loop image
(`083b195`: never-ready does not park). The Renode model keeps `RTC_BKP0R` and `RCC_RSR` across a machine reset (plain `MappedMemory`, whose `Reset()` does nothing) and
sets SFTRSTF at each entry but the first, which is what RM0468 Table 52 says a CPU-requested reset does; that is a model of the documented behaviour, not a
measurement. The checker `tools/ci/check_early_boot.py` allows exactly these registers and requires all five stores.

**Disassembly** (Release 0x08000450, Debug in the CI log): see the report of this round; `ExitRun0Mode` is 164 bytes in the Release image (code of r0 to r3 and a 7-word literal pool), with no stack,
no call and no other register.

**Unconfirmed, and the bench item that closes it.**
- The backup register can be written before ACTVOSRDY with only DBP set (RM0468 gives no restriction for peripheral registers in Run*, only for RAM): item 23.
- The reset flags after a power-on reset with VBAT held, and recovery by NRST and by a power cycle: items 23 and 24. The rule relies on SFTRSTF being clear after both.
- The pin bias during the reset sequence and in the park: item 25 (a hardware item).
- The 10 ms remains a lower bound, not a regulator specification (item 18).

## H7: stdio hooks that nothing defines

The commit that adds this section. The generated `Core/Src/syscalls.c` has weak `_read` and `_write` that call
the weak `__io_getchar` and `__io_putchar`, which nothing defines. `App/Src/board_stdio.c` now defines strong
`_read` and `_write` that fail with -1 and `errno = ENOSYS` and never call a hook; `syscalls.c` is not edited.

**Link-map evidence for the shipped images (Release and Debug, this commit and the previous one).**
`arm-none-eabi-nm` finds none of `_write`, `_read`, `_write_r`, `_read_r`, `printf`, `iprintf`, `puts`, `fputs`, `fgetc`,
`fflush`, `__sinit`, `_vfprintf_r`, `__io_putchar`, `__io_getchar` or `board_stdio_unsupported` in either image. The map
shows how: the `exit` called by `crt0.o` pulls the newlib-nano members `libc_a-findfp.o`, `libc_a-stdio.o`,
`libc_a-readr.o`, `libc_a-writer.o` and `libc_a-fflush.o` into the link (via `__stdio_exit_handler`), and `--gc-sections`
removes their code again because nothing calls `exit`; `board_stdio.c`'s sections are in the map's "Discarded input
sections" for the same reason, and the weak `_write` and `_read` of `syscalls.c` are discarded too. There is no
reference to `__io_putchar` or `__io_getchar`. The images are therefore byte-for-byte the images of the previous
commit (same hashes below). The fix matters for an image in which some code calls stdio; this branch has none.

**What the weak versions do on the target (the smoke image, `tests/renode/stdio_smoke`).** The smoke image is
built with the project's own startup, linker script, `system_stm32h7xx.c`, `syscalls.c`, `sysmem.c` and the same
newlib-nano, and calls `write`, `read`, `printf`, `fputs` + `fflush` and `fgetc`. Without `board_stdio.c` (control):
`nm` shows `_write` and `_read` as weak definitions and no `__io_*` symbol; the disassembly of the weak `_write` is a
loop (`ldrb.w r0, [r6], #1`, then `nop.w`, then the loop test) whose call of `__io_putchar` the linker replaced by
`nop.w`, and the weak `_read` is the same loop storing `r0` (`nop.w`, `strb.w r0, [r6], #1`).

```
without board_stdio.c  (Renode 1.17.1, read back from the image)
  write(1,"x",1)  -> 1  errno 0      (reported written, written nowhere)
  read(0,&c,1)    -> 1  errno 0      (reported read; c is overwritten, no longer 0x5A)
  printf("hello 42\n") -> 9          (reported as written)
  fputs + fflush  -> 0, 0            (reported as written)
  fgetc(stdin)    -> 0  errno 0      (a "character" that was never read)
with board_stdio.c
  write -> -1 errno 88 (ENOSYS)    read -> -1 errno 88, c still 0x5A
  printf -> -1 errno 88            fputs -> 0 (it only buffers), fflush -> -1 errno 88
  fgetc -> -1 (EOF) errno 88
RESULT: PASS
```

| Check | Result |
|---|---|
| `test_board_stdio` (3 tests, 42 checks): both functions return -1 with ENOSYS for file numbers 0 to 3, lengths 0 and 8 and a null pointer; the buffers are left alone | pass |
| `test_ioc_contract` `test_stdio_has_no_absent_hook_path`: `syscalls.c` keeps its weak versions, the strong ones never call a hook and are not weak, and `board_stdio.c` is in the board build twice (sources and the -Werror list) | pass |
| `tests/renode/stdio_smoke/check_stdio.py` (run by hand, not by a workflow) | PASS (above); the control shows the defect, so the check sees it |

Image of this commit and of the previous one (Release / Debug, text data bss): 31444 16 7504 / 65600 16 7520;
Release `.elf` `85ecba70aa8672416b1cbd50d890038efe937b1ed038fab5ce4719f55b427ff3`, `.bin`
`bb09e1444ed3467cc99b4c70a96efe8be6d0e17962effc54aa6e679a5ba7472d`, `.hex`
`f2c95a74645f2913190e0e0bd3cda5cae3dba425cb368886b9076e374776012f`; Debug `.bin`
`bf3c2ac16b6c828f17344508ea0834d37d860debe91b75ac3e973ad659b26eb8`, `.hex`
`55cd692c29d076e9af7c50509eaa71972bb8d074776003854f872122e4b39fd3`. 0 compiler warnings.

Not shown: that no code path on the real robot ever reaches stdio (bench item 20), and the behaviour of any
library that the later phases add; the micro-ROS client is not in this branch.

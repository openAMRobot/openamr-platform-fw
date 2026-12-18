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

## H4: the regulator-ready wait before main was unbounded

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

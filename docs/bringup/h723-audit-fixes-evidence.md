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

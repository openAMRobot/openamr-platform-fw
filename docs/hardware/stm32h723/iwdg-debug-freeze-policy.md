# The independent watchdog while a debugger halts the core

Independent firmware audit, 18 Dec, additional item to finding H1 and the watchdog items of the first power-up checklist (7, 53). **The policy and the options. Option B (the freeze only in the Debug build; the Release build clears the bit) is the one that the audit of 19 Dec spot-check selected and that the board port implements (#96, 1e52671, `board_watchdog_configure_debug_halt()`); Evans confirms it. The text of "What the firmware did until 19 Dec" below is the situation before that change and is kept as the reason for it.**

## What the firmware did until 19 Dec (option A)

- `board_watchdog_freeze_in_debug()` (`App/Src/board_watchdog.c`) sets `DBGMCU_APB4FZ1.IWDG1` (bit 18, RM0468 Rev 3, quoted in [h723-phase1-baseline](../../architecture/h723-phase1-baseline.md)) before the watchdog is started. It is called from `main.c` in **every build, the release image included**; the order (HAL init, freeze, start) is checked by the host test of the generated init (`test_ioc_contract`).
- The run period is 100 ms nominal (95.2 ms at the fastest LSI), the boot period 500 ms; the main-loop stall budget is 45 ms (`OAMR_IWDG_*`, the baseline document).
- Renode: DBGMCU is plain memory, the freeze has no effect there ([renode-h723](../../guides/renode-h723.md)); the freeze is first power-up item 7.

## What that means

1. **A halted core is not reset.** A breakpoint, a probe that halts the core and is left attached, or a debugger that crashed while the core was halted leaves the controller halted and the watchdog frozen. No reset, no safe state from the controller's side: the supervisor, the CAN transmit (the stop frames) and the Y32 stop do not run. What stops the drive then is only what the drive does by itself when the controller goes silent (its heartbeat/communication-loss supervision, `OAMR_ZLAC_COMM_LOSS_MS`, a setting whose value is still a ruling of the owner). How the real drive and brake behave in that case has not been measured.
2. **A run under a halting debugger does not qualify the free-running watchdog** (item 53): the reset on a stalled loop is shown with the debugger detached.
3. The same bit is the reason a bench session with breakpoints works at all: without it the board resets about 100 ms after every halt.

## Options

| Option | What it does | For | Against |
|---|---|---|---|
| A (until 19 Dec) | freeze in every build | debugging a release image is possible; no surprise resets on the bench | a halted robot with an attached probe is not reset; the field image carries a bench convenience |
| **B (selected, implemented)** | freeze only in the Debug build (a compile-time choice) | a release image resets about 100 ms after any halt: fail-safe in the field | a debugger session on a release image is not practical; the behaviour of Debug and Release differs (what is qualified is not what is debugged) |
| C | freeze only while the supervisor is DISABLED and the drive is not enabled (the loop sets and clears the bit with the state) | a halt while moving resets the board; a halt on the bench with the drive off does not | the bit is written from the loop (the DBGMCU clock, a new path that must itself be safe); a halt in the instant between enable and the bit being cleared |
| D | freeze selected by a value that the debugger writes (a word in the `.noinit` section) before halting | explicit: the default is fail-safe, a session asks for the freeze | the value must survive the reset it is meant to avoid; one more thing to remember on the bench |

No option needs a new hardware element. **The worker's reading** (not a decision): B or C for the image that goes on a robot, A for the bench; the choice depends on whether the owner wants a halted controller on a robot to reset itself. TODO(Evans): choose; the item to measure on the real drive is what it does when the controller halts with the drive enabled (a debugger halt under the lifted wheels, with a person at the emergency stop) and whether the Y32 path still stops it.

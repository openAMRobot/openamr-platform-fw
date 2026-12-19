# Renode checks

Independent firmware audit, 18 Dec (H4, H7) and 19 Dec spot-check. They run in CI
(`.github/workflows/firmware-renode.yml`, Renode 1.17.1 pinned by SHA-256) and can be run by hand with the
commands below. Renode counts instructions, not bus cycles, so its virtual time is not the time on the
silicon: the checks test behaviour (bounded, resets, no RAM write, no clock access), not durations.

## early_boot

Runs the real image (Debug and Release) from reset on a minimal STM32H723 model: the Cortex-M7, the flash
and the PWR block as plain memory (`h723_pwr_model.repl`), so that the test decides what PWR_CSR1 reads.
The RAM regions (`h723_ram.repl`: ITCM, DTCM, AXI SRAM, SRAM1, SRAM2, SRAM4) are **unmapped until the
regulator is ready**, so any write to RAM before ACTVOSRDY is logged as a write to a non-existing
peripheral and fails the check (RM0468 section 6.4.1 allows none). Scenarios:

| Scenario | Expected |
|---|---|
| never-ready | resets repeatedly, never reaches `main`, no RAM write, no access to any peripheral but PWR |
| ready-at-start | RAM mapped, ready set: reaches `main` once, no reset |
| delayed-ready | flag set 0.5 ms (virtual) in, RAM mapped then: no RAM write before, reaches `main`, no reset |
| recovers-after-resets | flag clear for several resets, then set: no RAM write before, reaches `main` |

    python3 tests/renode/early_boot/check_early_boot.py --renode <renode> \
        --elf boards/stm32/OpenAMRobot/build/Debug/OpenAMRobot.elf --nm arm-none-eabi-nm

The workflow also builds the image of commit d7bf88b (before the stackless fix) and requires this check to
**fail** on its Debug image: the negative control that shows the check can see a pre-ready RAM write.

## stdio_smoke

Builds a small image that really links newlib-nano with and without `App/Src/board_stdio.c` and checks what
`write`, `read`, `printf`, `fflush` and `fgetc` return (`check_stdio.py`).

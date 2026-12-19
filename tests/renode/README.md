# Renode checks (not part of CI)

`early_boot/` runs the real Release image up to and past `ExitRun0Mode()` (the regulator-ready wait
that Reset_Handler makes before `.data`, SysTick, GPIO and the IWDG exist) on a minimal STM32H723
model in which the PWR registers are plain memory, so the test decides what PWR_CSR1 reads.
Independent firmware audit, 18 Dec, finding H4.

    python3 tests/renode/early_boot/check_early_boot.py --renode <path to renode> \
        --elf boards/stm32/OpenAMRobot/build/Release/OpenAMRobot.elf --nm arm-none-eabi-nm

It needs Renode 1.17 and the image built with the Arm GNU Toolchain; no workflow runs it, the result is
recorded in the build evidence by hand. Renode counts instructions, not bus cycles, so the virtual
time is not the time on silicon: the test checks the behaviour (bounded, resets, no clock access), not
the duration.

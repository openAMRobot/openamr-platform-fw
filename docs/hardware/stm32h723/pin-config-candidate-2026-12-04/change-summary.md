# Candidate change summary

Baseline: `44ec5281373a529b39fd4ffcb51fab1b99d755a6`.

Modified only in the isolated package source, not in an existing worktree:

1. `boards/stm32/OpenAMRobot/OpenAMRobot.ioc`
   - FDCAN1/FDCAN3 normal mode, four proposed TX FIFO elements.
2. `boards/stm32/OpenAMRobot/Core/Src/main.c`
   - Matching FDCAN initialization and candidate/no-permission comments.
3. `boards/stm32/OpenAMRobot/App/Inc/app_drive.h`
   - Comments distinguish TX capability from permission and delivery.
4. `boards/stm32/OpenAMRobot/App/Inc/app_drive_can.h`
   - Candidate guard comment.
5. `boards/stm32/OpenAMRobot/App/Src/app_base_io.c`
   - Comments retain the receive-only auxiliary implementation and no-motion limitation.
6. `tools/ci/check_fdcan_config.py`
   - Expect the proposed FDCAN allocation, preserve static timing/RAM checks.

No RESET or IMU_INT1 assignment was invented. PE11 was preserved as the existing candidate CS. No safety path, watchdog, motor-enable, braking, or recovery implementation was added.

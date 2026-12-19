# H723 base controller, integration step 1: the owner's decisions of 18 December, evidence

Branch `feat/h723-phase2`, on top of the merge of PR #98 (merge commit `a9a95e8`, parents `9a60162` and `8f046ca`, all 20 CI jobs green). This page is what changed after that merge and what was run on it. It is not a hardware result: nothing here
ran on a drive, a battery or a robot.

## The decisions and where they are

| Decision (18 Dec) | Code | Document |
|---|---|---|
| 1. One stop table: quick stop for stale /cmd_vel, host heartbeat lost, permit denied and FW-6; disable voltage for drive fault, read-back mismatch, power loss; Y32 stays 0x0000 | `oamr_stop_type()` in `firmware/motion_safety/src/motion_supervisor.c` | [zlac-motion-path](../hardware/stm32h723/zlac-motion-path.md) section 5 |
| 2. An enable never resets a drive fault; a separate fault reset request (counter at offset 20, appended) | `fault_reset_seq`, `fault_latched`, `OAMR_REJECT_FAULT_LATCHED` | same, section 4.1 and section 2 |
| 3. Acceleration, angular, geometry values and the ZLAC rulings stay TODO(Evans) test values | unchanged | same, section 3 |
| 4. 115200 is the default, 921600 a build option until tested on the Jetson UART | unchanged (the default was already 115200) | [micro-ros-status](../hardware/stm32h723/micro-ros-status.md) section 7, checklist item 41 |
| 5. One shared base_stopped | `board_base_stopped()` is the supervisor's `wheels_stopped` and the status record's value | zlac-motion-path section 5.1 |
| 6. Provisional topic names (to be aligned with the host owners; interfaces #51 is the UI operator heartbeat for C7, not the Jetson to H723 session) | `oamr_base_config.h` | micro-ros-status section 2 and 8 |
| 7. FW-6: defaults, Life rule off, shutdown = quick stop + inhibit, no restart, wired into the supervisor | `oamr_bms_config.h`, `board_motion.c` | [daly-bms-can](../hardware/stm32h723/daly-bms-can.md) sections 2, 4 and 7 |
| 10. The flashing procedure | none | [h723-flash-release-image](../flashing/h723-flash-release-image.md) |

## What was run, locally

- Host tests with gcc-13 13.3.0, ASan and UBSan, every project under `tests/host`: base_io 15, base_status 1, bms 5, common 1, drive 15, motion 2 (`test_motion_supervisor` 31 tests and 374 checks, `test_host_if` 6 tests and 40 checks), transport 2: all passed.
- The four images `Release`, `Release-X3`, `Release-Robot`, `Release-Robot-921600` built with arm-none-eabi-gcc 13.2.1 (Arm GNU Toolchain 13.2.rel1), no warnings in project code, the memory, DMA and FDCAN checks and the tools unit tests (67) passed.
- The micro-ROS image (`Release-Robot` with `OAMR_MICROROS_LIB_DIR` of the cached `libmicroros`, which still has 3 subscriptions: `colcon.meta` asks for 4 and CI rebuilds the library) compiled and linked.
- The Robot suites (`oamr_boot.robot`, `oamr_bms.robot`) pass Robot Framework 6.1.1 `--dryrun` (syntax, keywords, variables) against a stub of the Renode keywords. **They did not run in Renode here** (the shared machine cannot hold the emulator): their run is the CI job of the pushed head.

## The tests, row by row

| Row of the stop table | Host (`test_motion_supervisor`) | Robot (`oamr_boot.robot`, "Every Cause Of A Stop ...") |
|---|---|---|
| /cmd_vel stale | `stop_case(c_cmd, ...)`: quick stop frame 0x0002 first, permit withdrawn, disable at the standstill | row `cmd_vel_stale` |
| Host heartbeat lost | `stop_case(c_host, ...)` | row `host_heartbeat` |
| Permit denied | `stop_case(c_permit, ...)`, `test_a_permit_denied_while_enabled_is_a_quick_stop` | row `permit_denied`, "A Denied Permit Refuses The Enable" |
| FW-6 battery | `stop_case(c_battery, ...)`, `test_a_battery_or_permit_inhibit_refuses_the_enable_and_nothing_restarts` | row `battery`, "A Battery That Inhibits Refuses The Enable And Nothing Restarts After The Recovery", "A Stale BMS With A Also Low Stops The Moving Robot Like A Low Battery" |
| Drive fault | disable voltage, latched; `test_an_enable_with_a_latched_fault_is_refused_and_does_not_reset_it`, `test_a_fault_reset_clears_the_fault_and_a_fresh_enable_works`, `test_a_held_fault_reset_counter_does_nothing` | row `drive_fault`, "A Latched Drive Fault Is Reset Only By Its Own Request" |
| Read-back, drive power loss, Y32 | disable voltage rows | rows `readback`, `zlac_heartbeat`, `power_loss`, `y32` |
| Table itself | `test_the_stop_type_table_is_the_owners` | stop_type is checked in every row |

Also: `test_host_if` fixes the offsets 0, 4, 8, 12, 16 and the new 20 (size 24); `test_board_drive_cfg` allows six controlwords; `test_bms_config` has the Life rule at 0; the micro-ROS test "A Command Over ROS ..." publishes the fault reset counter and checks offset 20 of `board_host_if`.

## The core directories against 64b5848

Against `a9a95e8` (the merged head) this step changes one file in the core directories: `tests/host/drive/test_board_drive_cfg.c` (the test that the controlword sender sends four values became "six values": the quick stop and the fault reset are now
allowed, the other values are still refused, with more cases). Nothing in `firmware/drive_core`, `firmware/common`, `firmware/drive` or `tests/host/common` changes. The additive changes of the earlier steps against `64b5848` (the backend options and tests of
steps 2.1 to 2.3) are as reported then.

## Open points

See the report of this step: 605Ah and 6085h on the real drive (checklist item 45), the causes the owner did not name (feedback, bus, enable failure: disable voltage), a stale BMS alone stopping the robot, the BaseFault codes of the battery state, the topic names (C7), the I8 protocol,
the flashing tool, the tag protection (Evans), the baud rate (item 41).

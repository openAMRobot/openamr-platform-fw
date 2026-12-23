/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_CONFIG_H
#define OAMR_DRIVE_CONFIG_H

#include <stdint.h>

/*
 * The ZLAC8015D drive path on CAN1 (Phase 2, step 2.2 parts A and B): the named parameters of the boot configuration (A) and of the motion (B, below).
 *
 * Facts (owner, 17 Dec; public IDs: platform-fw #68 decision D-24 for the pinned table, #95 for the drive core, H-06b for the
 * regen thresholds): CAN1 is the ZLAC8015D V4.2 only, CANopen, 500 kbit/s, node 1. Object 2000h (communication
 * power-down protection) defaults to 0 and must be set to 200 to 300 ms. The J3 output releases the wheel brakes and must
 * stay off through boot and RESET until the deliberate enable; the ZLAC documents contradict each other on 2030h:07/:08
 * and on the power-up default, so the firmware READS BACK the objects and refuses to enable when they differ from the
 * expected values below.
 *
 * Every value that is not a fact above is a named parameter marked TODO(Evans) and, where a document proposes it, the
 * document is named. Nothing here is written to the drive's non-volatile memory: the boot writes 2000h, 1017h, 2027h:03
 * and :04 (and the PDO map) to the drive's RAM only and reads them back; the store object 2010h is never written by any
 * boot code (board_drive_frame_class() refuses it), see docs/hardware/stm32h723/zlac-drive-path.md.
 */

#define OAMR_ZLAC_NODE_ID UINT8_C(1)

/*
 * OAMR_BRINGUP_TEST_VALUES (CMake cache variable of the same name, default 0): when 1, the settings that have NO default and no recorded value (the wheel
 * radius and track, the encoder counts per revolution, the angular limits, the acceleration limits) take TEST values, so that the drive path can be
 * built and run before they are measured (on a bench, in Renode). They are not measurements and not recommendations: each one is marked below. With 0
 * (the default and the only value of a flashed image) those settings are unset, the drive-control configuration is invalid and the enable is refused.
 * A setting given explicitly (its own CMake cache variable) always wins over the test value.
 */
#ifdef OAMR_BRINGUP_TEST_VALUES_BUILD
#define OAMR_BRINGUP_TEST_VALUES OAMR_BRINGUP_TEST_VALUES_BUILD
#else
#define OAMR_BRINGUP_TEST_VALUES 0
#endif
#if OAMR_BRINGUP_TEST_VALUES != 0 && OAMR_BRINGUP_TEST_VALUES != 1
#error "OAMR_BRINGUP_TEST_VALUES must be 0 or 1"
#endif

/* ---- Build settings (CMake cache variables, defaults here) ------------------------------------------------------- */

/* 2000h, communication power-down protection, ms. The owner's range is 200 to 300 ms, the default 250 ms (the value that
 * D-24, platform-fw #68, proposes). CMake cache variable OAMR_ZLAC_COMM_LOSS_MS, passed as OAMR_ZLAC_COMM_LOSS_MS_BUILD. */
#define OAMR_ZLAC_COMM_LOSS_MS_MIN 200
#define OAMR_ZLAC_COMM_LOSS_MS_MAX 300
#define OAMR_ZLAC_COMM_LOSS_MS_DEFAULT 250
#ifdef OAMR_ZLAC_COMM_LOSS_MS_BUILD
#define OAMR_ZLAC_COMM_LOSS_MS_VALUE OAMR_ZLAC_COMM_LOSS_MS_BUILD
#else
#define OAMR_ZLAC_COMM_LOSS_MS_VALUE OAMR_ZLAC_COMM_LOSS_MS_DEFAULT
#endif
#if OAMR_ZLAC_COMM_LOSS_MS_VALUE < OAMR_ZLAC_COMM_LOSS_MS_MIN || OAMR_ZLAC_COMM_LOSS_MS_VALUE > OAMR_ZLAC_COMM_LOSS_MS_MAX
#error "OAMR_ZLAC_COMM_LOSS_MS must be 200 to 300 (ms), the range of object 2000h given by the owner"
#endif
#define OAMR_ZLAC_COMM_LOSS_MS ((uint32_t)OAMR_ZLAC_COMM_LOSS_MS_VALUE)

/* 2027h:03 and 2027h:04, the regen (brake-resistor) thresholds, in 0.1 V: 2027h:03 is the switch-ON (opening) threshold, 2027h:04
 * the switch-OFF (closing) threshold (owner, 17 Dec). The trial values 286 and 282 (28.6 V and 28.2 V) are Alex's proposal, public ID
 * H-06b (an earlier ruling had 310 and 300, 31.0 and 30.0 V); the FINAL values are Evans's to set. CMake cache variables OAMR_ZLAC_REGEN_3_DV and OAMR_ZLAC_REGEN_4_DV, passed as
 * OAMR_ZLAC_REGEN_3_DV_BUILD and _4_DV_BUILD. The range below is TODO(Evans): the limits of 2027h are in the ZLAC V4.2
 * object description, which is not public; 200 to 500 (20.0 to 50.0 V) only catches a value in the wrong unit (volts, or
 * millivolts). They are written to the drive's RAM at every boot and read back; a mismatch or an abort stays disabled with a
 * named fault. */
#define OAMR_ZLAC_REGEN_DV_MIN 200
#define OAMR_ZLAC_REGEN_DV_MAX 500
#define OAMR_ZLAC_REGEN_3_DV_DEFAULT 286
#define OAMR_ZLAC_REGEN_4_DV_DEFAULT 282
#ifdef OAMR_ZLAC_REGEN_3_DV_BUILD
#define OAMR_ZLAC_REGEN_3_DV_VALUE OAMR_ZLAC_REGEN_3_DV_BUILD
#else
#define OAMR_ZLAC_REGEN_3_DV_VALUE OAMR_ZLAC_REGEN_3_DV_DEFAULT
#endif
#ifdef OAMR_ZLAC_REGEN_4_DV_BUILD
#define OAMR_ZLAC_REGEN_4_DV_VALUE OAMR_ZLAC_REGEN_4_DV_BUILD
#else
#define OAMR_ZLAC_REGEN_4_DV_VALUE OAMR_ZLAC_REGEN_4_DV_DEFAULT
#endif
#if OAMR_ZLAC_REGEN_3_DV_VALUE < OAMR_ZLAC_REGEN_DV_MIN || OAMR_ZLAC_REGEN_3_DV_VALUE > OAMR_ZLAC_REGEN_DV_MAX
#error "OAMR_ZLAC_REGEN_3_DV (2027h:03, 0.1 V) is out of range 200 to 500 (TODO(Evans): the range of the drive object)"
#endif
#if OAMR_ZLAC_REGEN_4_DV_VALUE < OAMR_ZLAC_REGEN_DV_MIN || OAMR_ZLAC_REGEN_4_DV_VALUE > OAMR_ZLAC_REGEN_DV_MAX
#error "OAMR_ZLAC_REGEN_4_DV (2027h:04, 0.1 V) is out of range 200 to 500 (TODO(Evans): the range of the drive object)"
#endif
#define OAMR_ZLAC_REGEN_3_DV ((uint32_t)OAMR_ZLAC_REGEN_3_DV_VALUE)
#define OAMR_ZLAC_REGEN_4_DV ((uint32_t)OAMR_ZLAC_REGEN_4_DV_VALUE)

/*
 * The regen defaults 286 and 282 (28.6 V ON, 28.2 V OFF) are H-06b TRIAL values only (owner, 18 Dec): written to the drive's RAM at every boot and read back. BOTH are
 * above the 28 V maximum of the 24 V Damiao arms: for the trial the arms must be electrically DISCONNECTED. An image for a robot with the arms connected must use
 * explicitly approved settings (OAMR_ZLAC_REGEN_3_DV and _4_DV set to other values), never the trial defaults.
 *
 * A build check enforces it for a RELEASE image (OAMR_RELEASE_IMAGE=1, which the release workflow sets): without the test values, with both regen settings still at the trial
 * defaults, it stops unless the acknowledgement OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=1 is given, which says in the settings file of the release that the image is a trial
 * image for a robot whose arms are disconnected. A bench, Debug or Renode build (OAMR_RELEASE_IMAGE=0, the default) is not checked.
 */
#ifdef OAMR_RELEASE_IMAGE_BUILD
#define OAMR_RELEASE_IMAGE OAMR_RELEASE_IMAGE_BUILD
#else
#define OAMR_RELEASE_IMAGE 0
#endif
#if OAMR_RELEASE_IMAGE != 0 && OAMR_RELEASE_IMAGE != 1
#error "OAMR_RELEASE_IMAGE must be 0 or 1"
#endif
#ifdef OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED_BUILD
#define OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED_BUILD
#else
#define OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED 0
#endif
#if OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED != 0 && OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED != 1
#error "OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED must be 0 or 1"
#endif
#if OAMR_RELEASE_IMAGE && !OAMR_BRINGUP_TEST_VALUES && OAMR_ZLAC_REGEN_3_DV_VALUE == OAMR_ZLAC_REGEN_3_DV_DEFAULT && OAMR_ZLAC_REGEN_4_DV_VALUE == OAMR_ZLAC_REGEN_4_DV_DEFAULT && \
    !OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED
#error "a release image with the H-06b TRIAL regen thresholds (286 and 282, 28.6 V and 28.2 V) needs OAMR_ZLAC_REGEN_TRIAL_ARMS_DISCONNECTED=1 (the 24 V arms must be disconnected: both exceed their 28 V maximum), or explicitly approved OAMR_ZLAC_REGEN_3_DV and OAMR_ZLAC_REGEN_4_DV"
#endif

/* ---- Heartbeat and timing ------------------------------------------------------------------------------------------ */

/* 1017h, the drive's heartbeat producer time: milliseconds, UNSIGNED16 (CiA 301, object 1017h; a fact, not an assumption). D-24 proposes 100 ms. The consumer declares the drive lost after 3 missed
 * periods (owner, 17 Dec): 3 x 100 ms = 300 ms, the timeout that D-24 proposes. */
#define OAMR_ZLAC_HEARTBEAT_PERIOD_MS UINT32_C(100)
#define OAMR_ZLAC_HEARTBEAT_MISSED_LIMIT UINT32_C(3)
#define OAMR_ZLAC_HEARTBEAT_TIMEOUT_US (OAMR_ZLAC_HEARTBEAT_PERIOD_MS * OAMR_ZLAC_HEARTBEAT_MISSED_LIMIT * UINT32_C(1000))

/* TODO(Evans), no document gives them; the values are the ones the drive tests of #95 use (not owner values): one SDO request waits
 * 50 ms (no retry), a read older than 5 s is "unverified", a feedback sample older than 3 x 20 ms (the proposal of the core)
 * is stale, a feedback above 1100 r/min is implausible (the proposal of the core; the vendor limit of 60FFh is 1000). */
#define OAMR_ZLAC_SDO_TIMEOUT_US UINT32_C(50000)
/* Owner, 17 Dec: an SDO request waits 50 ms and is repeated twice (three attempts in all) before it counts as lost. The late guard is the time
 * after a repeat in which an answer is taken for the answer of the lost request and ignored (an expedited answer has no transaction number):
 * it has to be shorter than the drive's fastest answer. TODO(Evans): measure the drive's answer time (first power-up item 25); 500 us is a
 * proposal. */
#define OAMR_ZLAC_SDO_RETRIES UINT8_C(2)
#define OAMR_ZLAC_SDO_LATE_GUARD_US UINT32_C(500)
/* Pause between two read-back requests (owner, 17 Dec: 10 ms). The poll of the core has no pause of its own: it would run at the speed of the
 * drive's answers and, with the answers of the model (one per millisecond), take 44 to 54 % of the 500 kbit/s bus. 10 ms is 100 requests per
 * second, 22 to 27 kbit/s, 4.4 to 5.4 %; one pass over the 28 objects takes 280 ms. */
#define OAMR_ZLAC_READBACK_PAUSE_US UINT32_C(10000)
#define OAMR_ZLAC_READBACK_MAX_AGE_US UINT32_C(5000000)
#define OAMR_ZLAC_FEEDBACK_MAX_AGE_US UINT32_C(60000)
#define OAMR_ZLAC_MAX_FEEDBACK_RPM 1100.0f
#define OAMR_ZLAC_MAX_TARGET_RPM 1000.0f

/* ---- Expected values of the objects the board only reads back ----------------------------------------------------- */

/* TODO(Evans): the expected values of 2026h:03 (I/O emergency stop mode), 2030h:02 (X0 function) and the two objects that
 * configure the J3 brake output, 2030h:07 and :08. The ZLAC documents contradict each other on 2030h:07/:08 and on the
 * power-up default, and no document of this repository gives the values. The values below are PLACEHOLDERS (0, the value
 * of an unconfigured object; the model in Renode starts with them), NOT rulings: the firmware reads the objects, compares
 * them with these numbers, never writes them, and refuses to enable (and stays disabled with a named fault) when they differ;
 * and OAMR_ZLAC_RULINGS_APPROVED stays 0 (enable refused: "rulings open") until the owner has set them from the V4.2
 * documentation and a measurement on the drive. The object size 2 is also an assumption (the fw6 emulator uses 2). */
#define OAMR_ZLAC_OBJECT_SIZE UINT8_C(2)
#define OAMR_ZLAC_X0_STOP_REACTION_EXPECTED UINT32_C(0)
#define OAMR_ZLAC_X0_FUNCTION_EXPECTED UINT32_C(0)
#define OAMR_ZLAC_J3_FUNCTION_7_EXPECTED UINT32_C(0)
#define OAMR_ZLAC_J3_FUNCTION_8_EXPECTED UINT32_C(0)
#ifdef OAMR_ZLAC_RULINGS_APPROVED_BUILD
#define OAMR_ZLAC_RULINGS_APPROVED OAMR_ZLAC_RULINGS_APPROVED_BUILD /* CMake cache variable OAMR_ZLAC_RULINGS_APPROVED: 1 only after the owner has ruled */
#else
#define OAMR_ZLAC_RULINGS_APPROVED 0
#endif
#if OAMR_ZLAC_RULINGS_APPROVED != 0 && OAMR_ZLAC_RULINGS_APPROVED != 1
#error "OAMR_ZLAC_RULINGS_APPROVED must be 0 or 1"
#endif
/* 2026h:05, the given speed resolution: D-24 requires it to read 1 before any speed arithmetic. */
#define OAMR_ZLAC_SPEED_RESOLUTION_EXPECTED UINT32_C(1)

/* ---- Wheels ---------------------------------------------------------------------------------------------------------- */

/* Mounting signs of the two wheels (+1: the drive's positive direction rolls the robot forward) and the encoder counts per wheel
 * revolution of 6064h. Settings measured at the first power-up with the wheels off the ground (first power-up checklist): the signs
 * below are the presets of the fw6 work (left +1, right -1, mirrored motor), not measurements; the counts per revolution has NO default (0 =
 * unset): the odometry and the enable refuse until it is set. CMake cache variables OAMR_WHEEL_LEFT_SIGN, OAMR_WHEEL_RIGHT_SIGN and
 * OAMR_ENCODER_COUNTS_PER_REV. */
#ifdef OAMR_WHEEL_LEFT_SIGN_BUILD
#define OAMR_WHEEL_LEFT_SIGN_VALUE OAMR_WHEEL_LEFT_SIGN_BUILD
#else
#define OAMR_WHEEL_LEFT_SIGN_VALUE 1 /* TODO(Evans): bench */
#endif
#ifdef OAMR_WHEEL_RIGHT_SIGN_BUILD
#define OAMR_WHEEL_RIGHT_SIGN_VALUE OAMR_WHEEL_RIGHT_SIGN_BUILD
#else
#define OAMR_WHEEL_RIGHT_SIGN_VALUE (-1) /* TODO(Evans): bench */
#endif
#if (OAMR_WHEEL_LEFT_SIGN_VALUE != 1 && OAMR_WHEEL_LEFT_SIGN_VALUE != -1) || (OAMR_WHEEL_RIGHT_SIGN_VALUE != 1 && OAMR_WHEEL_RIGHT_SIGN_VALUE != -1)
#error "OAMR_WHEEL_LEFT_SIGN and OAMR_WHEEL_RIGHT_SIGN must be 1 or -1"
#endif
#define OAMR_WHEEL_LEFT_SIGN ((int8_t)OAMR_WHEEL_LEFT_SIGN_VALUE)
#define OAMR_WHEEL_RIGHT_SIGN ((int8_t)OAMR_WHEEL_RIGHT_SIGN_VALUE)
#ifdef OAMR_ENCODER_COUNTS_PER_REV_BUILD
#define OAMR_ENCODER_COUNTS_PER_REV_VALUE OAMR_ENCODER_COUNTS_PER_REV_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_ENCODER_COUNTS_PER_REV_VALUE 4096 /* a TEST value, not a measurement */
#else
#define OAMR_ENCODER_COUNTS_PER_REV_VALUE 0 /* unset: TODO(Evans), measured wheels up */
#endif
#if OAMR_ENCODER_COUNTS_PER_REV_VALUE < 0 || OAMR_ENCODER_COUNTS_PER_REV_VALUE > 1048576
#error "OAMR_ENCODER_COUNTS_PER_REV must be 0 (unset) or 1 to 1048576"
#endif
#define OAMR_ENCODER_COUNTS_PER_REV ((uint32_t)OAMR_ENCODER_COUNTS_PER_REV_VALUE)

/* ---- Motion: geometry, limits, watchdogs, timing (step 2.2 part B) ---------------------------------------------------- */

/* Every setting below is a CMake cache variable of the same name (a whole number in the unit of its suffix), range-checked here (#error). */

/* The wheels. No default and no recorded value (TODO(Evans), measured): 0 = unset. Micrometres. */
#ifdef OAMR_WHEEL_RADIUS_UM_BUILD
#define OAMR_WHEEL_RADIUS_UM_VALUE OAMR_WHEEL_RADIUS_UM_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_WHEEL_RADIUS_UM_VALUE 100000 /* TEST value: the 0.2 m wheel diameter of the Gate A unit of the Option B overlay, boards/teensy_4_0/linorobot2_overlay/config/lino_base_config.h; another robot */
#else
#define OAMR_WHEEL_RADIUS_UM_VALUE 0
#endif
#ifdef OAMR_TRACK_UM_BUILD
#define OAMR_TRACK_UM_VALUE OAMR_TRACK_UM_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_TRACK_UM_VALUE 460000 /* TEST value: the 0.46 m wheel distance of the same Gate A unit; another robot */
#else
#define OAMR_TRACK_UM_VALUE 0
#endif
#if OAMR_WHEEL_RADIUS_UM_VALUE < 0 || OAMR_WHEEL_RADIUS_UM_VALUE > 1000000 || OAMR_TRACK_UM_VALUE < 0 || OAMR_TRACK_UM_VALUE > 5000000
#error "OAMR_WHEEL_RADIUS_UM must be 0 (unset) or up to 1000000, OAMR_TRACK_UM 0 (unset) or up to 5000000"
#endif

/* The speed ceiling (owner: 0.3 m/s; 0.5 m/s is the design maximum once the brake resistor is proven, and is the constant of the drive core that a setting
 * can lower but never raise) and the deceleration (owner: 1.5 m/s2, P-03 item 30 A6). The 1.0 m/s2 hold-and-move value (CARRY, STOWED only, OD-6) is not a
 * setting of this firmware. mm/s and mm/s2. */
#ifdef OAMR_MAX_LINEAR_MMPS_BUILD
#define OAMR_MAX_LINEAR_MMPS_VALUE OAMR_MAX_LINEAR_MMPS_BUILD
#else
#define OAMR_MAX_LINEAR_MMPS_VALUE 300
#endif
#ifdef OAMR_LINEAR_DECEL_MMPS2_BUILD
#define OAMR_LINEAR_DECEL_MMPS2_VALUE OAMR_LINEAR_DECEL_MMPS2_BUILD
#else
#define OAMR_LINEAR_DECEL_MMPS2_VALUE 1500
#endif
#if OAMR_MAX_LINEAR_MMPS_VALUE < 1 || OAMR_MAX_LINEAR_MMPS_VALUE > 500
#error "OAMR_MAX_LINEAR_MMPS must be 1 to 500 (0.5 m/s is the ceiling of the drive core)"
#endif
#if OAMR_LINEAR_DECEL_MMPS2_VALUE < 1 || OAMR_LINEAR_DECEL_MMPS2_VALUE > 10000
#error "OAMR_LINEAR_DECEL_MMPS2 must be 1 to 10000"
#endif

/* The acceleration and the angular limits: no recorded value (TODO(Evans)), 0 = unset. mm/s2, mrad/s and mrad/s2. */
#ifdef OAMR_LINEAR_ACCEL_MMPS2_BUILD
#define OAMR_LINEAR_ACCEL_MMPS2_VALUE OAMR_LINEAR_ACCEL_MMPS2_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_LINEAR_ACCEL_MMPS2_VALUE 500 /* TEST value */
#else
#define OAMR_LINEAR_ACCEL_MMPS2_VALUE 0
#endif
#ifdef OAMR_MAX_ANGULAR_MRPS_BUILD
#define OAMR_MAX_ANGULAR_MRPS_VALUE OAMR_MAX_ANGULAR_MRPS_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_MAX_ANGULAR_MRPS_VALUE 1000 /* TEST value */
#else
#define OAMR_MAX_ANGULAR_MRPS_VALUE 0
#endif
#ifdef OAMR_ANGULAR_ACCEL_MRPS2_BUILD
#define OAMR_ANGULAR_ACCEL_MRPS2_VALUE OAMR_ANGULAR_ACCEL_MRPS2_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_ANGULAR_ACCEL_MRPS2_VALUE 2000 /* TEST value */
#else
#define OAMR_ANGULAR_ACCEL_MRPS2_VALUE 0
#endif
#ifdef OAMR_ANGULAR_DECEL_MRPS2_BUILD
#define OAMR_ANGULAR_DECEL_MRPS2_VALUE OAMR_ANGULAR_DECEL_MRPS2_BUILD
#elif OAMR_BRINGUP_TEST_VALUES
#define OAMR_ANGULAR_DECEL_MRPS2_VALUE 2000 /* TEST value */
#else
#define OAMR_ANGULAR_DECEL_MRPS2_VALUE 0
#endif
#if OAMR_LINEAR_ACCEL_MMPS2_VALUE < 0 || OAMR_LINEAR_ACCEL_MMPS2_VALUE > 10000 || OAMR_MAX_ANGULAR_MRPS_VALUE < 0 || OAMR_MAX_ANGULAR_MRPS_VALUE > 20000 || \
    OAMR_ANGULAR_ACCEL_MRPS2_VALUE < 0 || OAMR_ANGULAR_ACCEL_MRPS2_VALUE > 100000 || OAMR_ANGULAR_DECEL_MRPS2_VALUE < 0 || OAMR_ANGULAR_DECEL_MRPS2_VALUE > 100000
#error "OAMR_LINEAR_ACCEL_MMPS2, OAMR_MAX_ANGULAR_MRPS, OAMR_ANGULAR_ACCEL_MRPS2 or OAMR_ANGULAR_DECEL_MRPS2 is out of range (0 = unset)"
#endif

/* The watchdogs (owner): /cmd_vel is stale after 200 ms, the host heartbeat is lost after 500 ms; the ZLAC heartbeat after 3 missed periods (above). ms. */
#ifdef OAMR_CMD_VEL_TIMEOUT_MS_BUILD
#define OAMR_CMD_VEL_TIMEOUT_MS_VALUE OAMR_CMD_VEL_TIMEOUT_MS_BUILD
#else
#define OAMR_CMD_VEL_TIMEOUT_MS_VALUE 200
#endif
#ifdef OAMR_HOST_HB_TIMEOUT_MS_BUILD
#define OAMR_HOST_HB_TIMEOUT_MS_VALUE OAMR_HOST_HB_TIMEOUT_MS_BUILD
#else
#define OAMR_HOST_HB_TIMEOUT_MS_VALUE 500
#endif
#if OAMR_CMD_VEL_TIMEOUT_MS_VALUE < 1 || OAMR_HOST_HB_TIMEOUT_MS_VALUE < 1
#error "OAMR_CMD_VEL_TIMEOUT_MS and OAMR_HOST_HB_TIMEOUT_MS must be at least 1"
#endif
/* The register values are ceilings (openAMRobot/.github decisions.yaml CMD-VEL-TIMEOUT, HOST-HEARTBEAT-TIMEOUT): a build may shorten them, never lengthen them. */
_Static_assert(OAMR_CMD_VEL_TIMEOUT_MS_VALUE <= 200, "OAMR_CMD_VEL_TIMEOUT_MS is at most 200 ms (decisions.yaml CMD-VEL-TIMEOUT)");
_Static_assert(OAMR_HOST_HB_TIMEOUT_MS_VALUE <= 500, "OAMR_HOST_HB_TIMEOUT_MS is at most 500 ms (decisions.yaml HOST-HEARTBEAT-TIMEOUT)");

/* The drive-control tick (the velocity RPDO goes out once per tick): 20 ms, the period of the feedback event timers and of the bus-load analysis of D-24
 * (platform-fw #49, 1.35 % at 20 ms). The supervisor runs every main-loop pass, not at this period. ms. */
#ifdef OAMR_CONTROL_PERIOD_MS_BUILD
#define OAMR_CONTROL_PERIOD_MS_VALUE OAMR_CONTROL_PERIOD_MS_BUILD
#else
#define OAMR_CONTROL_PERIOD_MS_VALUE 20
#endif
#if OAMR_CONTROL_PERIOD_MS_VALUE < 5 || OAMR_CONTROL_PERIOD_MS_VALUE > 100
#error "OAMR_CONTROL_PERIOD_MS must be 5 to 100"
#endif

/* The supervisor's timers: each is TODO(Evans), a proposal and not a recorded value. ms.
 *   OAMR_ENABLE_STEP_TIMEOUT_MS  after each controlword of the enable sequence the drive has this long to show the next CiA 402 state (its statusword
 *                                comes in the feedback PDO, every 20 ms);
 *   OAMR_RAMP_MAX_MS             a controlled stop waits at most this long for the targets to reach zero (0.3 m/s at 1.5 m/s2 takes 200 ms);
 *   OAMR_DISABLE_RETRY_MS        the disable controlword is sent again after this long without the drive confirming "switch on disabled". */
#ifdef OAMR_ENABLE_STEP_TIMEOUT_MS_BUILD
#define OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE OAMR_ENABLE_STEP_TIMEOUT_MS_BUILD
#else
#define OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE 200
#endif
#ifdef OAMR_RAMP_MAX_MS_BUILD
#define OAMR_RAMP_MAX_MS_VALUE OAMR_RAMP_MAX_MS_BUILD
#else
#define OAMR_RAMP_MAX_MS_VALUE 500
#endif
#ifdef OAMR_DISABLE_RETRY_MS_BUILD
#define OAMR_DISABLE_RETRY_MS_VALUE OAMR_DISABLE_RETRY_MS_BUILD
#else
#define OAMR_DISABLE_RETRY_MS_VALUE 100
#endif
#if OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE < 20 || OAMR_ENABLE_STEP_TIMEOUT_MS_VALUE > 5000 || OAMR_RAMP_MAX_MS_VALUE < 20 || OAMR_RAMP_MAX_MS_VALUE > 10000 || \
    OAMR_DISABLE_RETRY_MS_VALUE < 10 || OAMR_DISABLE_RETRY_MS_VALUE > 5000
#error "OAMR_ENABLE_STEP_TIMEOUT_MS, OAMR_RAMP_MAX_MS or OAMR_DISABLE_RETRY_MS is out of range"
#endif

/* The Y32 stop: from the change of PC8 to the first frame of the stop sequence on CAN1, debounce (OAMR_Y32_STABLE_US, 10 ms) included (owner). */
#define OAMR_Y32_STOP_BUDGET_MS UINT32_C(50)

/* ---- CAN1 port ------------------------------------------------------------------------------------------------------ */

/* Software queue between the receive interrupt and the loop, frames (a power of two). The hardware receive FIFO has 16
 * elements (.ioc FDCAN1.RxFifo0ElmtsNbr) and the transmit FIFO 8 (TxFifoQueueElmtsNbr, the bounded transmit depth). */
#define OAMR_CAN1_RX_QUEUE_DEPTH UINT32_C(16)
/* The one hardware acceptance filter (FDCAN1.StdFiltersNbr = 1), a classic mask filter on the node number: every standard
 * identifier whose low 7 bits are the node (0x081 EMCY, 0x181 to 0x481 TPDOs, 0x581 SDO answer, 0x701 heartbeat). */
#define OAMR_CAN1_FILTER_ID UINT32_C(0x001)
#define OAMR_CAN1_FILTER_MASK UINT32_C(0x07F)

_Static_assert((OAMR_CAN1_RX_QUEUE_DEPTH & (OAMR_CAN1_RX_QUEUE_DEPTH - UINT32_C(1))) == 0u, "the receive queue is a power of two");
_Static_assert(OAMR_ZLAC_HEARTBEAT_TIMEOUT_US == UINT32_C(300000), "three missed 100 ms heartbeats are 300 ms");
_Static_assert(OAMR_ZLAC_NODE_ID == (OAMR_CAN1_FILTER_ID & OAMR_CAN1_FILTER_MASK), "the acceptance filter is the drive node");

/* The transmit FIFO of FDCAN1 has 8 elements (FDCAN1.TxFifoQueueElmtsNbr, .ioc and main.c; it had 4 until round 5, when the audit showed that 4 cannot hold an escalating stop behind any routine traffic).
 * Room is kept in it for the STOP traffic (independent firmware audit, 18 Dec finding H2, and the 19 Dec round-4 spot-check, "TX capacity"):
 *   - a velocity target is accepted only while more than OAMR_CAN1_TX_RESERVE_TARGET elements are free (at most 2 targets outstanding),
 *   - any other routine frame (SDO, NMT, the cyclic zero) while more than OAMR_CAN1_TX_RESERVE_OTHER elements are free (at most 5 outstanding),
 *   - the last OAMR_CAN1_TX_STOP_FRAMES elements are the stop's. They are enough for every DISTINCT stop frame that can be outstanding at once: the quick-stop controlword, the zero targets of the
 *     stop (a retry of them is coalesced into the one that waits) and the disable-voltage controlword (the supervisor does not queue a retry of a controlword whose previous request is still
 *     queued). So the quick stop, its zero targets and the disable voltage of an escalation, and every retry of them, find an element whatever routine traffic was in the FIFO before.
 * Admission is not latency: on a bus that is stuck nothing leaves the controller, whatever the capacity. */
#define OAMR_CAN1_TX_FIFO_ELEMENTS UINT32_C(8)
#define OAMR_CAN1_TX_STOP_FRAMES UINT32_C(3)
#define OAMR_CAN1_TX_RESERVE_OTHER OAMR_CAN1_TX_STOP_FRAMES
#define OAMR_CAN1_TX_RESERVE_TARGET (OAMR_CAN1_TX_FIFO_ELEMENTS - UINT32_C(2))
_Static_assert(OAMR_CAN1_TX_RESERVE_TARGET < OAMR_CAN1_TX_FIFO_ELEMENTS && OAMR_CAN1_TX_RESERVE_OTHER <= OAMR_CAN1_TX_RESERVE_TARGET && OAMR_CAN1_TX_RESERVE_OTHER >= OAMR_CAN1_TX_STOP_FRAMES,
               "room for the stop traffic in the transmit FIFO: every distinct stop frame has an element");

#endif /* OAMR_DRIVE_CONFIG_H */

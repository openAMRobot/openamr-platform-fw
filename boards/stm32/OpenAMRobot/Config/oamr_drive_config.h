/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_CONFIG_H
#define OAMR_DRIVE_CONFIG_H

#include <stdint.h>

/*
 * The ZLAC8015D drive path on CAN1 (Phase 2, step 2.2 part A): every named parameter of the boot configuration.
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
#define OAMR_ZLAC_RULINGS_APPROVED 0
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
#else
#define OAMR_ENCODER_COUNTS_PER_REV_VALUE 0 /* unset: TODO(Evans), measured wheels up */
#endif
#if OAMR_ENCODER_COUNTS_PER_REV_VALUE < 0 || OAMR_ENCODER_COUNTS_PER_REV_VALUE > 1048576
#error "OAMR_ENCODER_COUNTS_PER_REV must be 0 (unset) or 1 to 1048576"
#endif
#define OAMR_ENCODER_COUNTS_PER_REV ((uint32_t)OAMR_ENCODER_COUNTS_PER_REV_VALUE)

/* ---- CAN1 port ------------------------------------------------------------------------------------------------------ */

/* Software queue between the receive interrupt and the loop, frames (a power of two). The hardware receive FIFO has 16
 * elements (.ioc FDCAN1.RxFifo0ElmtsNbr) and the transmit FIFO 4 (TxFifoQueueElmtsNbr, the bounded transmit depth). */
#define OAMR_CAN1_RX_QUEUE_DEPTH UINT32_C(16)
/* The one hardware acceptance filter (FDCAN1.StdFiltersNbr = 1), a classic mask filter on the node number: every standard
 * identifier whose low 7 bits are the node (0x081 EMCY, 0x181 to 0x481 TPDOs, 0x581 SDO answer, 0x701 heartbeat). */
#define OAMR_CAN1_FILTER_ID UINT32_C(0x001)
#define OAMR_CAN1_FILTER_MASK UINT32_C(0x07F)

_Static_assert((OAMR_CAN1_RX_QUEUE_DEPTH & (OAMR_CAN1_RX_QUEUE_DEPTH - UINT32_C(1))) == 0u, "the receive queue is a power of two");
_Static_assert(OAMR_ZLAC_HEARTBEAT_TIMEOUT_US == UINT32_C(300000), "three missed 100 ms heartbeats are 300 ms");
_Static_assert(OAMR_ZLAC_NODE_ID == (OAMR_CAN1_FILTER_ID & OAMR_CAN1_FILTER_MASK), "the acceptance filter is the drive node");

#endif /* OAMR_DRIVE_CONFIG_H */

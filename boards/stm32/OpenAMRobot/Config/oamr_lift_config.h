/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_CONFIG_H
#define OAMR_LIFT_CONFIG_H

#include <stdint.h>

/*
 * The lift permit and the base motion interlock (lane H, Phase 3) and the CTL-017 link on FDCAN3: every named setting.
 *
 * Facts (Evans, 15 and 17 Dec; contract: openamr-upperbody-fw docs/ctl017_permit_contract.md blob 99ff07cb and
 * docs/ctl017_object_dictionary.md blob 362c3a45, branch night-shift/fw9-lift-motion-fix2-2026-12-16): the base controller is the only
 * producer of the lift permit and CTL-017 (node 0x10) is the final local gate; CAN3 is 500 kbit/s classic CANopen with no safety function of its
 * own (the hardwired PNOZ s3 chain removes lift motor power independently of it); the permit is RPDO3 of node 0x10, COB-ID 0x410, 6 bytes
 * (flag u8, boot identity u16, sequence u16, reason u8, little endian); the poses permitted are STOWED only (Alex, 12 Dec, OD-6).
 *
 * Every value that is not a fact is a named setting with the default and the reason below, marked TODO(Evans) where it is not a decision. The
 * build variables are checked here (#error) and by the host tests.
 */

/* ---- facts -------------------------------------------------------------------------------------------------------------------------- */
#define OAMR_LIFT_NODE_ID UINT8_C(0x10)      /* CTL-017, OD section 1 */
#define OAMR_LIFT_BASE_NODE_ID UINT8_C(0x01) /* the base controller as NMT master and heartbeat producer, OD section 1 */
#define OAMR_LIFT_PERMIT_COB_ID UINT16_C(0x410) /* RPDO3 of node 0x10: 0x400 + 0x10 (decision of 15 Dec; contract section 4.1) */
#define OAMR_LIFT_TPDO1_GAP_LIMIT UINT8_C(3)       /* D15, OD section 2 */
#define OAMR_LIFT_TPDO1_RESYNC_FRAMES UINT8_C(3)   /* D15, OD section 2 */

/* ---- build settings, with defaults --------------------------------------------------------------------------------------------------- */

/* Period of the permit frame 0x410 (Evans, 15 Dec: 50 ms). The contract leaves the period to the producer (section 4.4). CMake cache variable OAMR_LIFT_PERMIT_PERIOD_MS, passed as OAMR_LIFT_PERMIT_PERIOD_MS_BUILD. */
#define OAMR_LIFT_PERMIT_PERIOD_MS_MIN 10
#define OAMR_LIFT_PERMIT_PERIOD_MS_MAX 100
#ifdef OAMR_LIFT_PERMIT_PERIOD_MS_BUILD
#define OAMR_LIFT_PERMIT_PERIOD_MS_VALUE OAMR_LIFT_PERMIT_PERIOD_MS_BUILD
#else
#define OAMR_LIFT_PERMIT_PERIOD_MS_VALUE 50
#endif
#if OAMR_LIFT_PERMIT_PERIOD_MS_VALUE < OAMR_LIFT_PERMIT_PERIOD_MS_MIN || OAMR_LIFT_PERMIT_PERIOD_MS_VALUE > OAMR_LIFT_PERMIT_PERIOD_MS_MAX
#error "OAMR_LIFT_PERMIT_PERIOD_MS is outside 10 to 100"
#endif
#define OAMR_LIFT_PERMIT_PERIOD_MS ((uint32_t)OAMR_LIFT_PERMIT_PERIOD_MS_VALUE)

/* The time after which CTL-017 treats the permit as stale (Evans, 15 Dec: 200 ms). It is CTL-017's setting (0x1402:05), not read or enforced here: it is recorded in board_lift_record and used by the Renode model of CTL-017. It must cover at least two permit periods (contract section 4.4). CMake cache variable OAMR_LIFT_PERMIT_STALE_MS, passed as OAMR_LIFT_PERMIT_STALE_MS_BUILD. */
#define OAMR_LIFT_PERMIT_STALE_MS_MIN 20
#define OAMR_LIFT_PERMIT_STALE_MS_MAX 1000
#ifdef OAMR_LIFT_PERMIT_STALE_MS_BUILD
#define OAMR_LIFT_PERMIT_STALE_MS_VALUE OAMR_LIFT_PERMIT_STALE_MS_BUILD
#else
#define OAMR_LIFT_PERMIT_STALE_MS_VALUE 200
#endif
#if OAMR_LIFT_PERMIT_STALE_MS_VALUE < OAMR_LIFT_PERMIT_STALE_MS_MIN || OAMR_LIFT_PERMIT_STALE_MS_VALUE > OAMR_LIFT_PERMIT_STALE_MS_MAX
#error "OAMR_LIFT_PERMIT_STALE_MS is outside 20 to 1000"
#endif
#define OAMR_LIFT_PERMIT_STALE_MS ((uint32_t)OAMR_LIFT_PERMIT_STALE_MS_VALUE)

/* The CTL-017 heartbeat is lost after this long (OD section 2, D15). CMake cache variable OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS, passed as OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_BUILD. */
#define OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_MIN 100
#define OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_MAX 1000
#ifdef OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_BUILD
#define OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_VALUE OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_BUILD
#else
#define OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_VALUE 300
#endif
#if OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_VALUE < OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_MIN || OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_VALUE > OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_MAX
#error "OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS is outside 100 to 1000"
#endif
#define OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS ((uint32_t)OAMR_LIFT_HB_CONSUMER_TIMEOUT_MS_VALUE)

/* Period of the base controller's heartbeat 0x701 (OD section 2: proposal 100 ms, TODO(Evans); CTL-017 consumes it with 300 ms). CMake cache variable OAMR_LIFT_HB_PRODUCER_MS, passed as OAMR_LIFT_HB_PRODUCER_MS_BUILD. */
#define OAMR_LIFT_HB_PRODUCER_MS_MIN 20
#define OAMR_LIFT_HB_PRODUCER_MS_MAX 250
#ifdef OAMR_LIFT_HB_PRODUCER_MS_BUILD
#define OAMR_LIFT_HB_PRODUCER_MS_VALUE OAMR_LIFT_HB_PRODUCER_MS_BUILD
#else
#define OAMR_LIFT_HB_PRODUCER_MS_VALUE 100
#endif
#if OAMR_LIFT_HB_PRODUCER_MS_VALUE < OAMR_LIFT_HB_PRODUCER_MS_MIN || OAMR_LIFT_HB_PRODUCER_MS_VALUE > OAMR_LIFT_HB_PRODUCER_MS_MAX
#error "OAMR_LIFT_HB_PRODUCER_MS is outside 20 to 250"
#endif
#define OAMR_LIFT_HB_PRODUCER_MS ((uint32_t)OAMR_LIFT_HB_PRODUCER_MS_VALUE)

/* TPDO1 LiftStatus older than this is lost (TODO(Evans): the OD proposes an event time of 100 ms for TPDO1; this is separate from the heartbeat timeout). CMake cache variable OAMR_LIFT_STATUS_TIMEOUT_MS, passed as OAMR_LIFT_STATUS_TIMEOUT_MS_BUILD. */
#define OAMR_LIFT_STATUS_TIMEOUT_MS_MIN 50
#define OAMR_LIFT_STATUS_TIMEOUT_MS_MAX 1000
#ifdef OAMR_LIFT_STATUS_TIMEOUT_MS_BUILD
#define OAMR_LIFT_STATUS_TIMEOUT_MS_VALUE OAMR_LIFT_STATUS_TIMEOUT_MS_BUILD
#else
#define OAMR_LIFT_STATUS_TIMEOUT_MS_VALUE 300
#endif
#if OAMR_LIFT_STATUS_TIMEOUT_MS_VALUE < OAMR_LIFT_STATUS_TIMEOUT_MS_MIN || OAMR_LIFT_STATUS_TIMEOUT_MS_VALUE > OAMR_LIFT_STATUS_TIMEOUT_MS_MAX
#error "OAMR_LIFT_STATUS_TIMEOUT_MS is outside 50 to 1000"
#endif
#define OAMR_LIFT_STATUS_TIMEOUT_MS ((uint32_t)OAMR_LIFT_STATUS_TIMEOUT_MS_VALUE)

/* NMT start is repeated this often while CTL-017's heartbeat says it is not operational. TODO(Evans). CMake cache variable OAMR_LIFT_NMT_RETRY_MS, passed as OAMR_LIFT_NMT_RETRY_MS_BUILD. */
#define OAMR_LIFT_NMT_RETRY_MS_MIN 20
#define OAMR_LIFT_NMT_RETRY_MS_MAX 1000
#ifdef OAMR_LIFT_NMT_RETRY_MS_BUILD
#define OAMR_LIFT_NMT_RETRY_MS_VALUE OAMR_LIFT_NMT_RETRY_MS_BUILD
#else
#define OAMR_LIFT_NMT_RETRY_MS_VALUE 100
#endif
#if OAMR_LIFT_NMT_RETRY_MS_VALUE < OAMR_LIFT_NMT_RETRY_MS_MIN || OAMR_LIFT_NMT_RETRY_MS_VALUE > OAMR_LIFT_NMT_RETRY_MS_MAX
#error "OAMR_LIFT_NMT_RETRY_MS is outside 20 to 1000"
#endif
#define OAMR_LIFT_NMT_RETRY_MS ((uint32_t)OAMR_LIFT_NMT_RETRY_MS_VALUE)

/* After boot a denied permit is REPORTED as UNKNOWN for this long, whatever the specific cause (a report only: the deny does not depend on it). TODO(Evans). CMake cache variable OAMR_LIFT_UNKNOWN_HOLD_MS, passed as OAMR_LIFT_UNKNOWN_HOLD_MS_BUILD. */
#define OAMR_LIFT_UNKNOWN_HOLD_MS_MIN 0
#define OAMR_LIFT_UNKNOWN_HOLD_MS_MAX 10000
#ifdef OAMR_LIFT_UNKNOWN_HOLD_MS_BUILD
#define OAMR_LIFT_UNKNOWN_HOLD_MS_VALUE OAMR_LIFT_UNKNOWN_HOLD_MS_BUILD
#else
#define OAMR_LIFT_UNKNOWN_HOLD_MS_VALUE 1000
#endif
#if OAMR_LIFT_UNKNOWN_HOLD_MS_VALUE < OAMR_LIFT_UNKNOWN_HOLD_MS_MIN || OAMR_LIFT_UNKNOWN_HOLD_MS_VALUE > OAMR_LIFT_UNKNOWN_HOLD_MS_MAX
#error "OAMR_LIFT_UNKNOWN_HOLD_MS is outside 0 to 10000"
#endif
#define OAMR_LIFT_UNKNOWN_HOLD_MS ((uint32_t)OAMR_LIFT_UNKNOWN_HOLD_MS_VALUE)

/* The base is stopped when both wheels stay below the limit continuously this long (E-01 rev 5: 500 ms; provisional pending B5). CMake cache variable OAMR_LIFT_STOP_HOLD_MS, passed as OAMR_LIFT_STOP_HOLD_MS_BUILD. */
#define OAMR_LIFT_STOP_HOLD_MS_MIN 100
#define OAMR_LIFT_STOP_HOLD_MS_MAX 5000
#ifdef OAMR_LIFT_STOP_HOLD_MS_BUILD
#define OAMR_LIFT_STOP_HOLD_MS_VALUE OAMR_LIFT_STOP_HOLD_MS_BUILD
#else
#define OAMR_LIFT_STOP_HOLD_MS_VALUE 500
#endif
#if OAMR_LIFT_STOP_HOLD_MS_VALUE < OAMR_LIFT_STOP_HOLD_MS_MIN || OAMR_LIFT_STOP_HOLD_MS_VALUE > OAMR_LIFT_STOP_HOLD_MS_MAX
#error "OAMR_LIFT_STOP_HOLD_MS is outside 100 to 5000"
#endif
#define OAMR_LIFT_STOP_HOLD_MS ((uint32_t)OAMR_LIFT_STOP_HOLD_MS_VALUE)

/* Wheel speed limit of 'stopped' in milli-rpm (E-01 rev 5: 1 rpm; provisional pending B5). The feedback of 606Ch has a resolution of 0.1 r/min. CMake cache variable OAMR_LIFT_STOP_WHEEL_MRPM, passed as OAMR_LIFT_STOP_WHEEL_MRPM_BUILD. */
#define OAMR_LIFT_STOP_WHEEL_MRPM_MIN 100
#define OAMR_LIFT_STOP_WHEEL_MRPM_MAX 10000
#ifdef OAMR_LIFT_STOP_WHEEL_MRPM_BUILD
#define OAMR_LIFT_STOP_WHEEL_MRPM_VALUE OAMR_LIFT_STOP_WHEEL_MRPM_BUILD
#else
#define OAMR_LIFT_STOP_WHEEL_MRPM_VALUE 1000
#endif
#if OAMR_LIFT_STOP_WHEEL_MRPM_VALUE < OAMR_LIFT_STOP_WHEEL_MRPM_MIN || OAMR_LIFT_STOP_WHEEL_MRPM_VALUE > OAMR_LIFT_STOP_WHEEL_MRPM_MAX
#error "OAMR_LIFT_STOP_WHEEL_MRPM is outside 100 to 10000"
#endif
#define OAMR_LIFT_STOP_WHEEL_MRPM ((uint32_t)OAMR_LIFT_STOP_WHEEL_MRPM_VALUE)

/* A wheel feedback sample older than this is not 'stopped' evidence. TODO(Evans); the backend itself already refuses a sample older than OAMR_ZLAC_FEEDBACK_MAX_AGE_US (60 ms). CMake cache variable OAMR_LIFT_WHEEL_STALE_MS, passed as OAMR_LIFT_WHEEL_STALE_MS_BUILD. */
#define OAMR_LIFT_WHEEL_STALE_MS_MIN 20
#define OAMR_LIFT_WHEEL_STALE_MS_MAX 1000
#ifdef OAMR_LIFT_WHEEL_STALE_MS_BUILD
#define OAMR_LIFT_WHEEL_STALE_MS_VALUE OAMR_LIFT_WHEEL_STALE_MS_BUILD
#else
#define OAMR_LIFT_WHEEL_STALE_MS_VALUE 100
#endif
#if OAMR_LIFT_WHEEL_STALE_MS_VALUE < OAMR_LIFT_WHEEL_STALE_MS_MIN || OAMR_LIFT_WHEEL_STALE_MS_VALUE > OAMR_LIFT_WHEEL_STALE_MS_MAX
#error "OAMR_LIFT_WHEEL_STALE_MS is outside 20 to 1000"
#endif
#define OAMR_LIFT_WHEEL_STALE_MS ((uint32_t)OAMR_LIFT_WHEEL_STALE_MS_VALUE)

/* An ArmStatus message older than this (local receipt time) is stale. TODO(Evans) with the manipulation owners; the default is the test value of the #84 vectors, not a decision. CMake cache variable OAMR_LIFT_ARM_STALE_MS, passed as OAMR_LIFT_ARM_STALE_MS_BUILD. */
#define OAMR_LIFT_ARM_STALE_MS_MIN 20
#define OAMR_LIFT_ARM_STALE_MS_MAX 5000
#ifdef OAMR_LIFT_ARM_STALE_MS_BUILD
#define OAMR_LIFT_ARM_STALE_MS_VALUE OAMR_LIFT_ARM_STALE_MS_BUILD
#else
#define OAMR_LIFT_ARM_STALE_MS_VALUE 200
#endif
#if OAMR_LIFT_ARM_STALE_MS_VALUE < OAMR_LIFT_ARM_STALE_MS_MIN || OAMR_LIFT_ARM_STALE_MS_VALUE > OAMR_LIFT_ARM_STALE_MS_MAX
#error "OAMR_LIFT_ARM_STALE_MS is outside 20 to 5000"
#endif
#define OAMR_LIFT_ARM_STALE_MS ((uint32_t)OAMR_LIFT_ARM_STALE_MS_VALUE)

_Static_assert(OAMR_LIFT_PERMIT_STALE_MS >= 2U * OAMR_LIFT_PERMIT_PERIOD_MS, "CTL-017's permit stale time must cover at least two permit periods (contract 4.4)");

/* ---- the bench profile "no arms fitted" and the deploy profile ----------------------------------------------------------------------- */

/*
 * OAMR_BENCH_NO_ARMS (CMake cache variable of that name; passed as OAMR_BENCH_NO_ARMS_BUILD=1): Stage 1, arms unplugged. The motion interlock
 * skips its ArmStatus check, and ONLY that. The lift permit is not touched: with no ArmStatus it stays denied with ARM_STATUS_MISSING.
 * OAMR_DEPLOY_PROFILE (CMake cache variable of that name; passed as OAMR_DEPLOY_PROFILE_BUILD=1): the deploy / release profile. The four
 * release presets set it. The bench profile in a deploy build is refused by CMake and again here by the compiler.
 */
#ifdef OAMR_BENCH_NO_ARMS_BUILD
#define OAMR_BENCH_NO_ARMS_VALUE OAMR_BENCH_NO_ARMS_BUILD
#else
#define OAMR_BENCH_NO_ARMS_VALUE 0
#endif
#ifdef OAMR_DEPLOY_PROFILE_BUILD
#define OAMR_DEPLOY_PROFILE_VALUE OAMR_DEPLOY_PROFILE_BUILD
#else
#define OAMR_DEPLOY_PROFILE_VALUE 0
#endif
#if (OAMR_BENCH_NO_ARMS_VALUE != 0 && OAMR_BENCH_NO_ARMS_VALUE != 1) || (OAMR_DEPLOY_PROFILE_VALUE != 0 && OAMR_DEPLOY_PROFILE_VALUE != 1)
#error "OAMR_BENCH_NO_ARMS and OAMR_DEPLOY_PROFILE are 0 or 1"
#endif
#if OAMR_BENCH_NO_ARMS_VALUE == 1 && OAMR_DEPLOY_PROFILE_VALUE == 1
#error "the bench profile 'no arms fitted' (OAMR_BENCH_NO_ARMS) is refused in the deploy profile (OAMR_DEPLOY_PROFILE): it skips the ArmStatus check of the motion interlock"
#endif
#define OAMR_BENCH_NO_ARMS_ON (OAMR_BENCH_NO_ARMS_VALUE == 1)
#define OAMR_DEPLOY_PROFILE_ON (OAMR_DEPLOY_PROFILE_VALUE == 1)

/* ---- CAN3 port ------------------------------------------------------------------------------------------------------------------------- */

/* Software queue between the receive interrupt and the loop, frames (a power of two). The hardware receive FIFO has 16 elements (.ioc
 * FDCAN3.RxFifo0ElmtsNbr) and the transmit FIFO 4 (TxFifoQueueElmtsNbr). */
#define OAMR_CAN3_RX_QUEUE_DEPTH UINT32_C(16)
/* The one hardware acceptance filter (FDCAN3.StdFiltersNbr = 1), a classic mask filter on the node number, as on CAN1: every standard identifier
 * whose low 7 bits are 0x10: EMCY 0x090, TPDO1 0x190, TPDO2 0x290, SDO answer 0x590, heartbeat 0x710. The base controller's own frames
 * (0x000, 0x410, 0x701) are not received on the same controller. */
#define OAMR_CAN3_FILTER_ID UINT32_C(0x010)
#define OAMR_CAN3_FILTER_MASK UINT32_C(0x07F)

_Static_assert((OAMR_CAN3_RX_QUEUE_DEPTH & (OAMR_CAN3_RX_QUEUE_DEPTH - UINT32_C(1))) == 0u, "the receive queue is a power of two");
_Static_assert(OAMR_LIFT_NODE_ID == (OAMR_CAN3_FILTER_ID & OAMR_CAN3_FILTER_MASK), "the acceptance filter is the CTL-017 node");
_Static_assert(OAMR_LIFT_PERMIT_COB_ID == (0x400u + OAMR_LIFT_NODE_ID), "the permit is RPDO3 of the node: 0x400 + node");

#endif /* OAMR_LIFT_CONFIG_H */

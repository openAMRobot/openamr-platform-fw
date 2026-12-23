/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BMS_CONFIG_H
#define OAMR_BMS_CONFIG_H

#include "oamr/battery_fw6.h"
#include "oamr/bms_daly.h"
#include "oamr_board_config.h"

#include <stdint.h>

/*
 * The Daly BMS DL-R10K-FTJ on FDCAN2 and the FW-6 low-battery rule (Phase 2, step 2.3): every named parameter.
 * Facts (owner, 17 Dec): FDCAN2 is the Daly BMS only, 250 kbit/s, board number 1, 29-bit identifiers, the BMS answers queries; the
 * battery in use is 20 to 27.6 V; the FW-6 low-battery shutdown acts at a threshold of 22.4 V or higher; the A input (the battery
 * voltage on PA3, 47 kohm / 3.9 kohm divider, N = 16) is the diagnostic backup. The protocol is "KVMS internal network CAN protocol,
 * customer version 2026" of Daly (docs/hardware/stm32h723/daly-bms-can.md); the bit timing is in oamr_board_config.h.
 *
 * Every value that is not a fact above is a named parameter marked TODO(Evans), with the document that proposes it where there is one.
 * The CMake cache variables OAMR_BMS_BOARD_NUMBER, OAMR_BMS_POLL_PERIOD_MS, OAMR_BMS_STALE_PERIODS, OAMR_FW6_LOW_BATTERY_MV and
 * OAMR_FW6_HYSTERESIS_MV reach this file as NAME_BUILD and are range-checked here (#error) as well as by CMake.
 */

/* ---- The BMS on FDCAN2 ---------------------------------------------------------------------------------------------------- */

/* The board number of the BMS (the last byte of its reply identifiers 0x04<data ID>80<board>). 1 on this robot (owner); whether the
 * DL-R10K-FTJ really answers as board 1 is a first power-up item. The sheet marks the number with ** and gives no range: 1 to 0x7F keeps
 * clear of 0, the host address 0x80 and the broadcast address 0xFF. */
#ifdef OAMR_BMS_BOARD_NUMBER_BUILD
#define OAMR_BMS_BOARD_NUMBER_VALUE OAMR_BMS_BOARD_NUMBER_BUILD
#else
#define OAMR_BMS_BOARD_NUMBER_VALUE 1
#endif
#if OAMR_BMS_BOARD_NUMBER_VALUE < 1 || OAMR_BMS_BOARD_NUMBER_VALUE > 0x7F
#error "OAMR_BMS_BOARD_NUMBER must be 1 to 127"
#endif
#define OAMR_BMS_BOARD_NUMBER ((uint8_t)OAMR_BMS_BOARD_NUMBER_VALUE)

/* The query 0x0400FF80 goes out every poll period. 1000 ms is Evans's proposal; the sheet shows a period of 2 s for the query ("send
 * periodically to query real-time data"). The highest safe rate is an open question for Daly (first power-up item). 100 to 10000 ms only
 * catches a value in the wrong unit and keeps the query a small part of the 250 kbit/s bus (one extended 8-byte frame is at most 160 bits). */
#define OAMR_BMS_POLL_PERIOD_MS_MIN 100
#define OAMR_BMS_POLL_PERIOD_MS_MAX 10000
#define OAMR_BMS_POLL_PERIOD_MS_DEFAULT 1000
#ifdef OAMR_BMS_POLL_PERIOD_MS_BUILD
#define OAMR_BMS_POLL_PERIOD_MS_VALUE OAMR_BMS_POLL_PERIOD_MS_BUILD
#else
#define OAMR_BMS_POLL_PERIOD_MS_VALUE OAMR_BMS_POLL_PERIOD_MS_DEFAULT
#endif
#if OAMR_BMS_POLL_PERIOD_MS_VALUE < OAMR_BMS_POLL_PERIOD_MS_MIN || OAMR_BMS_POLL_PERIOD_MS_VALUE > OAMR_BMS_POLL_PERIOD_MS_MAX
#error "OAMR_BMS_POLL_PERIOD_MS must be 100 to 10000"
#endif
#define OAMR_BMS_POLL_PERIOD_MS ((uint32_t)OAMR_BMS_POLL_PERIOD_MS_VALUE)

/* "Stale BMS data": no sign of life for this many poll periods (owner: 3). */
#ifdef OAMR_BMS_STALE_PERIODS_BUILD
#define OAMR_BMS_STALE_PERIODS_VALUE OAMR_BMS_STALE_PERIODS_BUILD
#else
#define OAMR_BMS_STALE_PERIODS_VALUE 3
#endif
#if OAMR_BMS_STALE_PERIODS_VALUE < 1 || OAMR_BMS_STALE_PERIODS_VALUE > 10
#error "OAMR_BMS_STALE_PERIODS must be 1 to 10"
#endif
#define OAMR_BMS_STALE_PERIODS ((uint32_t)OAMR_BMS_STALE_PERIODS_VALUE)

/* The Life-counter rule: a Life counter that does not change between two replies is no sign of life. OFF by default (owner, 18 Dec) until Evans has
 * checked on the real Daly that Life rolls on every 0x0402 frame (first power-up item 36); the rule is kept and switchable (CMake OAMR_BMS_REQUIRE_LIFE_PROGRESS=1,
 * reaches this file as OAMR_BMS_REQUIRE_LIFE_PROGRESS_BUILD). With the rule off, freshness is any accepted reply of this board. */
#ifdef OAMR_BMS_REQUIRE_LIFE_PROGRESS_BUILD
#define OAMR_BMS_REQUIRE_LIFE_PROGRESS_VALUE OAMR_BMS_REQUIRE_LIFE_PROGRESS_BUILD
#else
#define OAMR_BMS_REQUIRE_LIFE_PROGRESS_VALUE 0
#endif
#if OAMR_BMS_REQUIRE_LIFE_PROGRESS_VALUE != 0 && OAMR_BMS_REQUIRE_LIFE_PROGRESS_VALUE != 1
#error "OAMR_BMS_REQUIRE_LIFE_PROGRESS must be 0 or 1"
#endif
#define OAMR_BMS_REQUIRE_LIFE_PROGRESS OAMR_BMS_REQUIRE_LIFE_PROGRESS_VALUE

/* Plausibility limits of the decoder (frames outside them are counted and refused). TODO(Evans): not in the sheet. The pack ceiling is
 * above the full pack (OAMR_SENSE_PACK_FULL_MV, 29.2 V) and below the full scale of A (43.07 V); 0 switches a check off. The current limit
 * has no default because the rating of the DL-R10K-FTJ is not in the sheet. Owner, 18 Dec: the ceiling stays 400 dV (40.0 V); 300 dV (30.0 V) is a
 * PROPOSAL only, to be checked against real readings, tolerances and transients first; the absolute-current check stays 0 (off). A rejected reading is NOT
 * an overvoltage protection (it trips nothing): the charger CV is 27.6 V, and the Daly's own cell overvoltage setting is verified separately. */
#define OAMR_BMS_PACK_MAX_DV UINT16_C(400)
#define OAMR_BMS_CURRENT_ABS_MAX_DA UINT16_C(0)

/* ---- FW-6 ----------------------------------------------------------------------------------------------------------------- */

/* The low-battery fault: the pack voltage is at or below this. Owner: 22.4 V or higher (never lower: the compiler stops, CMake refuses it, and
 * oamr_fw6_init() refuses it). The default is the owner's 22.4 V. */
#define OAMR_FW6_LOW_BATTERY_MV_DEFAULT 22400
#ifdef OAMR_FW6_LOW_BATTERY_MV_BUILD
#define OAMR_FW6_LOW_BATTERY_MV_VALUE OAMR_FW6_LOW_BATTERY_MV_BUILD
#else
#define OAMR_FW6_LOW_BATTERY_MV_VALUE OAMR_FW6_LOW_BATTERY_MV_DEFAULT
#endif
#if OAMR_FW6_LOW_BATTERY_MV_VALUE < 22400
#error "OAMR_FW6_LOW_BATTERY_MV must be 22400 (22.4 V) or higher"
#endif
#define OAMR_FW6_LOW_BATTERY_MV ((uint32_t)OAMR_FW6_LOW_BATTERY_MV_VALUE)

/* The fault clears when the voltage is at or above threshold + this. 500 mV is the default (owner, 18 Dec; a band wider than the 0.1 V
 * resolution of the BMS and the 10.5 mV of A, narrower than the 5 V of the use range). */
#define OAMR_FW6_HYSTERESIS_MV_DEFAULT 500
#ifdef OAMR_FW6_HYSTERESIS_MV_BUILD
#define OAMR_FW6_HYSTERESIS_MV_VALUE OAMR_FW6_HYSTERESIS_MV_BUILD
#else
#define OAMR_FW6_HYSTERESIS_MV_VALUE OAMR_FW6_HYSTERESIS_MV_DEFAULT
#endif
#if OAMR_FW6_HYSTERESIS_MV_VALUE < 0 || OAMR_FW6_HYSTERESIS_MV_VALUE > 5000
#error "OAMR_FW6_HYSTERESIS_MV must be 0 to 5000"
#endif
#define OAMR_FW6_HYSTERESIS_MV ((uint32_t)OAMR_FW6_HYSTERESIS_MV_VALUE)

/* BMS and A disagree when they differ by more than this, and agree again at this minus the band. 1.0 V and 0.2 V are the defaults (owner, 18 Dec; the
 * divider resistors are 0.1 %, one code of A is 10.5 mV, the BMS reads in 0.1 V, so 1.0 V is far above the expected error and far below the
 * use range). */
#define OAMR_FW6_DISAGREE_MV UINT32_C(1000)
#define OAMR_FW6_DISAGREE_HYSTERESIS_MV UINT32_C(200)

/* ---- The FDCAN2 port --------------------------------------------------------------------------------------------------- */

/* Software queue between the receive interrupt and the loop, frames (a power of two). The hardware receive FIFO 0 has 16 elements
 * (.ioc FDCAN2.RxFifo0ElmtsNbr), the transmit FIFO 8 (TxFifoQueueElmtsNbr), the one extended filter is FDCAN2.ExtFiltersNbr = 1. */
#define OAMR_CAN2_RX_QUEUE_DEPTH UINT32_C(16)
/* The one hardware acceptance filter, a classic mask filter on the extended identifier: priority byte 0x04 (bits 28 to 24), any data ID
 * (bits 23 to 16), destination 0x80 (the host) and the board number (bits 15 to 0). */
#define OAMR_CAN2_FILTER_ID ((((uint32_t)OAMR_BMS_DALY_PRIORITY) << 24) | (((uint32_t)OAMR_BMS_DALY_HOST_ADDRESS) << 8) | (uint32_t)OAMR_BMS_BOARD_NUMBER)
#define OAMR_CAN2_FILTER_MASK UINT32_C(0x1F00FFFF)

_Static_assert((OAMR_CAN2_RX_QUEUE_DEPTH & (OAMR_CAN2_RX_QUEUE_DEPTH - UINT32_C(1))) == 0u, "the receive queue is a power of two");
_Static_assert(OAMR_FW6_LOW_BATTERY_MV >= OAMR_FW6_THRESHOLD_FLOOR_MV, "the FW-6 threshold is 22.4 V or higher");
_Static_assert(OAMR_FW6_LOW_BATTERY_MV + OAMR_FW6_HYSTERESIS_MV <= OAMR_SENSE_CHARGER_CV_MV, "a charged pack (27.6 V) is above the recovery point");
_Static_assert(OAMR_FW6_DISAGREE_HYSTERESIS_MV < OAMR_FW6_DISAGREE_MV, "the disagreement band is narrower than its limit");
_Static_assert(OAMR_CAN2_FILTER_ID <= UINT32_C(0x1FFFFFFF), "the filter identifier is 29 bit");
_Static_assert((OAMR_CAN2_FILTER_MASK & ~UINT32_C(0x1FFFFFFF)) == 0u, "the filter mask is 29 bit");
_Static_assert(OAMR_FDCAN2_BITRATE_BPS == UINT32_C(250000), "the BMS bus runs at 250 kbit/s");

#endif /* OAMR_BMS_CONFIG_H */

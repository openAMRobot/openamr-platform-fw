/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BATTERY_FW6_H
#define OAMR_BATTERY_FW6_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * FW-6, the low-battery rule of the base controller (Architecture E, 7.17-K): a pure decision on voltages that the caller
 * measured, with no clock, no HAL and no allocation. The caller decides what is "fresh" (the BMS decoder says it for the
 * BMS, board_sense for the A input) and passes only voltages it trusts; every state of this module is a function of the
 * inputs given so far.
 *
 * Voltage source: the BMS pack voltage when it is valid; otherwise the A input (the battery voltage on PA3, a diagnostic
 * backup, not a safety input); otherwise none.
 *
 * Faults, each a bit of oamr_fw6_state_t.faults:
 *   LOW_BATTERY  the voltage of the source is at or below low_battery_mv. It clears only when the voltage is at or above
 *                low_battery_mv + hysteresis_mv. With no voltage at all it neither sets nor clears.
 *   BMS_STALE    the caller reports the BMS stale (no reply for the stale limit, or a frozen Life counter).
 *   DISAGREE     BMS and A are both valid and differ by more than disagree_mv; it clears when they differ by disagree_mv -
 *                disagree_hysteresis_mv or less, and holds while the two cannot be compared (one is not valid).
 *   NO_VOLTAGE   neither source is valid: the battery state is unknown.
 *
 * motion_inhibit is the "motion inhibit request": true whenever any fault bit is set. The drive path asks for it and blocks
 * motion while it is true (docs/hardware/stm32h723/daly-bms-can.md, section "FW-6"). What "shutdown" means beyond blocking motion
 * is TODO(Evans) and is not decided here.
 *
 * The threshold may not be lower than 22400 mV (OAMR_FW6_THRESHOLD_FLOOR_MV): init refuses a lower value, and the board's
 * configuration header stops the build.
 */

#define OAMR_FW6_THRESHOLD_FLOOR_MV UINT32_C(22400)

#define OAMR_FW6_FAULT_LOW_BATTERY UINT32_C(0x01)
#define OAMR_FW6_FAULT_BMS_STALE UINT32_C(0x02)
#define OAMR_FW6_FAULT_DISAGREE UINT32_C(0x04)
#define OAMR_FW6_FAULT_NO_VOLTAGE UINT32_C(0x08)

typedef enum {
    OAMR_FW6_SOURCE_NONE = 0,
    OAMR_FW6_SOURCE_BMS = 1,
    OAMR_FW6_SOURCE_A = 2
} oamr_fw6_source_t;

typedef struct {
    uint32_t low_battery_mv;          /* at or below: LOW_BATTERY; at least OAMR_FW6_THRESHOLD_FLOOR_MV */
    uint32_t hysteresis_mv;           /* the fault clears at low_battery_mv + this or above; 0 is allowed (no band) */
    uint32_t disagree_mv;             /* BMS and A differ by more than this: DISAGREE */
    uint32_t disagree_hysteresis_mv;  /* clears at disagree_mv - this or less; less than disagree_mv */
} oamr_fw6_config_t;

typedef struct {
    bool bms_valid;     /* the BMS pack voltage is fresh and decoded */
    uint32_t bms_mv;
    bool bms_stale;     /* the BMS is reported stale (not the same as "not valid yet": a BMS that has not been heard for less than the limit is neither) */
    bool a_valid;       /* the A reading is fresh and not saturated */
    uint32_t a_mv;
} oamr_fw6_input_t;

typedef struct {
    uint32_t faults;            /* OAMR_FW6_FAULT_* */
    oamr_fw6_source_t source;   /* where voltage_mv comes from */
    uint32_t voltage_mv;        /* 0 when the source is NONE */
    bool motion_inhibit;        /* the request: any fault bit is set */
} oamr_fw6_state_t;

typedef struct {
    oamr_fw6_config_t config;
    oamr_fw6_state_t state;
    uint32_t updates;
    uint32_t low_battery_events;    /* transitions into LOW_BATTERY */
    uint32_t bms_stale_events;
    uint32_t disagree_events;
    uint32_t no_voltage_events;
    uint32_t source_changes;
    uint32_t last_difference_mv;    /* |BMS - A| at the last update in which both were valid */
} oamr_fw6_t;

/*
 * OAMR_STATUS_INVALID for NULL, a threshold below the floor, low_battery_mv + hysteresis_mv above 100000, a zero disagree
 * limit or a disagree hysteresis that is not less than the limit. The state starts with NO_VOLTAGE set (the battery is unknown
 * until the first update with a valid source) and the inhibit request true.
 */
oamr_status_t oamr_fw6_init(oamr_fw6_t *fw6, const oamr_fw6_config_t *config);

/* Evaluate the inputs; returns the new state (also in fw6->state). */
const oamr_fw6_state_t *oamr_fw6_update(oamr_fw6_t *fw6, const oamr_fw6_input_t *input);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BATTERY_FW6_H */

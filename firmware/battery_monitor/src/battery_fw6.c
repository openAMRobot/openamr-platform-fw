/* SPDX-License-Identifier: MIT */
#include "oamr/battery_fw6.h"

#include <string.h>

#define VOLTAGE_SANITY_MAX_MV UINT32_C(100000)

oamr_status_t oamr_fw6_init(oamr_fw6_t *fw6, const oamr_fw6_config_t *config)
{
    if (fw6 == NULL || config == NULL || config->low_battery_mv < OAMR_FW6_THRESHOLD_FLOOR_MV ||
        config->low_battery_mv > VOLTAGE_SANITY_MAX_MV || config->hysteresis_mv > VOLTAGE_SANITY_MAX_MV ||
        config->low_battery_mv + config->hysteresis_mv > VOLTAGE_SANITY_MAX_MV || config->disagree_mv == 0u ||
        config->disagree_hysteresis_mv >= config->disagree_mv) {
        return OAMR_STATUS_INVALID;
    }
    (void)memset(fw6, 0, sizeof(*fw6));
    fw6->config = *config;
    fw6->state.faults = OAMR_FW6_FAULT_NO_VOLTAGE;
    fw6->state.source = OAMR_FW6_SOURCE_NONE;
    fw6->state.motion_inhibit = true;
    return OAMR_STATUS_OK;
}

static uint32_t abs_diff(uint32_t a, uint32_t b)
{
    return (a > b) ? (a - b) : (b - a);
}

const oamr_fw6_state_t *oamr_fw6_update(oamr_fw6_t *fw6, const oamr_fw6_input_t *input)
{
    uint32_t old_faults;
    uint32_t faults;
    oamr_fw6_source_t source;
    uint32_t voltage = 0u;

    if (fw6 == NULL || input == NULL) {
        return NULL;
    }
    old_faults = fw6->state.faults;
    faults = old_faults;
    fw6->updates++;

    if (input->bms_valid) {
        source = OAMR_FW6_SOURCE_BMS;
        voltage = input->bms_mv;
    } else if (input->a_valid) {
        source = OAMR_FW6_SOURCE_A;
        voltage = input->a_mv;
    } else {
        source = OAMR_FW6_SOURCE_NONE;
    }

    if (source == OAMR_FW6_SOURCE_NONE) {
        faults |= OAMR_FW6_FAULT_NO_VOLTAGE;
    } else {
        faults &= ~OAMR_FW6_FAULT_NO_VOLTAGE;
        if ((faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u) {
            if (voltage >= fw6->config.low_battery_mv + fw6->config.hysteresis_mv) {
                faults &= ~OAMR_FW6_FAULT_LOW_BATTERY;
            }
        } else if (voltage <= fw6->config.low_battery_mv) {
            faults |= OAMR_FW6_FAULT_LOW_BATTERY;
        }
    }

    if (input->bms_stale) {
        faults |= OAMR_FW6_FAULT_BMS_STALE;
    } else {
        faults &= ~OAMR_FW6_FAULT_BMS_STALE;
    }

    if (input->bms_valid && input->a_valid) {
        uint32_t difference = abs_diff(input->bms_mv, input->a_mv);

        fw6->last_difference_mv = difference;
        if ((faults & OAMR_FW6_FAULT_DISAGREE) != 0u) {
            if (difference <= fw6->config.disagree_mv - fw6->config.disagree_hysteresis_mv) {
                faults &= ~OAMR_FW6_FAULT_DISAGREE;
            }
        } else if (difference > fw6->config.disagree_mv) {
            faults |= OAMR_FW6_FAULT_DISAGREE;
        }
    }

    if ((faults & ~old_faults & OAMR_FW6_FAULT_LOW_BATTERY) != 0u) {
        fw6->low_battery_events++;
    }
    if ((faults & ~old_faults & OAMR_FW6_FAULT_BMS_STALE) != 0u) {
        fw6->bms_stale_events++;
    }
    if ((faults & ~old_faults & OAMR_FW6_FAULT_DISAGREE) != 0u) {
        fw6->disagree_events++;
    }
    if ((faults & ~old_faults & OAMR_FW6_FAULT_NO_VOLTAGE) != 0u) {
        fw6->no_voltage_events++;
    }
    if (source != fw6->state.source) {
        fw6->source_changes++;
    }
    fw6->state.faults = faults;
    fw6->state.source = source;
    fw6->state.voltage_mv = voltage;
    fw6->state.motion_inhibit = (faults != 0u);
    return &fw6->state;
}

/* SPDX-License-Identifier: MIT */
#include "oamr/output_safe_state.h"

oamr_status_t oamr_outputs_validate(const oamr_output_desc_t *table, size_t count)
{
    size_t i;
    size_t j;

    if (table == NULL || count == 0u) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < count; i++) {
        if (table[i].name == NULL || table[i].name[0] == '\0' || table[i].port < 'A' ||
            table[i].port > 'K' || table[i].pin > 15u || table[i].inactive_level > 1u ||
            table[i].pull_down > 1u || (table[i].pull_down == 1u && table[i].inactive_level != 0u)) {
            return OAMR_STATUS_INVALID;
        }
        for (j = 0u; j < i; j++) {
            if (table[j].port == table[i].port && table[j].pin == table[i].pin) {
                return OAMR_STATUS_INVALID;
            }
        }
    }
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_outputs_apply_inactive(const oamr_output_desc_t *table, size_t count,
                                          const oamr_output_port_t *port)
{
    size_t i;

    if (port == NULL || port->write_level == NULL || port->enable_output == NULL ||
        oamr_outputs_validate(table, count) != OAMR_STATUS_OK) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < count; i++) {
        if (table[i].pull_down != 0u && port->prepare_input == NULL) {
            return OAMR_STATUS_INVALID;
        }
    }
    for (i = 0u; i < count; i++) {
        if (table[i].pull_down != 0u) {
            port->prepare_input(port->ctx, &table[i]);
        }
    }
    for (i = 0u; i < count; i++) {
        port->write_level(port->ctx, &table[i], table[i].inactive_level);
    }
    for (i = 0u; i < count; i++) {
        port->enable_output(port->ctx, &table[i]);
    }
    return OAMR_STATUS_OK;
}

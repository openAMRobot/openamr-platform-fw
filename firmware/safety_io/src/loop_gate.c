/* SPDX-License-Identifier: MIT */
#include "oamr/loop_gate.h"

#include <stddef.h>

void oamr_loop_gate_init(oamr_loop_gate_t *gate, uint32_t required)
{
    if (gate == NULL) {
        return;
    }
    gate->required = required;
    gate->reported = 0u;
    gate->failed = 0u;
    gate->invalid = false;
}

void oamr_loop_gate_begin(oamr_loop_gate_t *gate)
{
    if (gate == NULL) {
        return;
    }
    gate->reported = 0u;
    gate->failed = 0u;
    gate->invalid = false;
}

void oamr_loop_gate_report(oamr_loop_gate_t *gate, uint32_t check, bool passed)
{
    if (gate == NULL) {
        return;
    }
    if (check == 0u || (check & (check - 1u)) != 0u) {
        gate->invalid = true;
        return;
    }
    gate->reported |= check;
    if (!passed) {
        gate->failed |= check;
    }
}

bool oamr_loop_gate_may_refresh(const oamr_loop_gate_t *gate)
{
    if (gate == NULL || gate->required == 0u || gate->invalid || gate->failed != 0u) {
        return false;
    }
    return (gate->reported & gate->required) == gate->required;
}

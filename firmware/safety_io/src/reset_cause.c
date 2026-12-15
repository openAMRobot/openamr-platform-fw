/* SPDX-License-Identifier: MIT */
#include "oamr/reset_cause.h"

#include <stddef.h>

bool oamr_reset_record_capture(oamr_reset_record_t *record, const oamr_reset_source_t *source)
{
    if (record == NULL || record->valid || source == NULL || source->read_and_clear == NULL ||
        source->decode == NULL) {
        return false;
    }
    record->raw_flags = source->read_and_clear(source->ctx);
    record->cause = source->decode(record->raw_flags);
    record->valid = true;
    return true;
}

const char *oamr_reset_cause_name(oamr_reset_cause_t cause)
{
    switch (cause) {
    case OAMR_RESET_POWER_ON:
        return "power-on";
    case OAMR_RESET_BROWN_OUT:
        return "brown-out";
    case OAMR_RESET_PIN:
        return "pin";
    case OAMR_RESET_WATCHDOG:
        return "watchdog";
    case OAMR_RESET_WINDOW_WATCHDOG:
        return "window-watchdog";
    case OAMR_RESET_SOFTWARE:
        return "software";
    case OAMR_RESET_LOW_POWER:
        return "low-power-security";
    case OAMR_RESET_UNKNOWN:
    default:
        return "unknown";
    }
}

bool oamr_reset_cause_is_unplanned(oamr_reset_cause_t cause)
{
    return cause == OAMR_RESET_WATCHDOG || cause == OAMR_RESET_WINDOW_WATCHDOG ||
           cause == OAMR_RESET_BROWN_OUT || cause == OAMR_RESET_LOW_POWER;
}

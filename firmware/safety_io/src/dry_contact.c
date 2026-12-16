/* SPDX-License-Identifier: MIT */
#include "oamr/dry_contact.h"

#include <stddef.h>

oamr_status_t oamr_dry_contact_actuated(bool pin_high, oamr_contact_sense_t sense,
                                        bool *actuated)
{
    if (actuated == NULL) {
        return OAMR_STATUS_INVALID;
    }
    switch (sense) {
    case OAMR_CONTACT_SENSE_NO:
        *actuated = !pin_high;
        return OAMR_STATUS_OK;
    case OAMR_CONTACT_SENSE_NC:
        *actuated = pin_high;
        return OAMR_STATUS_OK;
    case OAMR_CONTACT_SENSE_UNSET:
    default:
        return OAMR_STATUS_INVALID;
    }
}

bool oamr_estop_pressed(bool pin_high, oamr_contact_sense_t sense)
{
    bool pressed = true;

    if (oamr_dry_contact_actuated(pin_high, sense, &pressed) != OAMR_STATUS_OK) {
        return true;
    }
    return pressed;
}

bool oamr_reset_pressed(bool pin_high, oamr_contact_sense_t sense)
{
    bool pressed = false;

    if (oamr_dry_contact_actuated(pin_high, sense, &pressed) != OAMR_STATUS_OK) {
        return false;
    }
    return pressed;
}

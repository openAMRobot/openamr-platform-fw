/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRY_CONTACT_H
#define OAMR_DRY_CONTACT_H

#include "oamr/status.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A dry contact block wired straight to a GPIO input that has a pull-up to
 * 3.3 V: the contact connects the pin to ground when it is closed, so a closed
 * contact reads low and an open contact reads high. No isolation.
 *
 * Which block is fitted on a button decides what "pressed" looks like:
 *   NO (normally open)   pressed = contact closed = pin low
 *   NC (normally closed) pressed = contact open   = pin high
 * The sense is a board parameter. UNSET (the value until the owner decides)
 * is not a usable sense: the helpers below fail to the safe side.
 */
typedef enum {
    OAMR_CONTACT_SENSE_UNSET = 0,
    OAMR_CONTACT_SENSE_NC = 1,
    OAMR_CONTACT_SENSE_NO = 2
} oamr_contact_sense_t;

/*
 * Sets *actuated to true if the button is pressed. Returns OAMR_STATUS_OK, or
 * OAMR_STATUS_INVALID (and leaves *actuated unchanged) for an UNSET or unknown
 * sense or a NULL output.
 */
oamr_status_t oamr_dry_contact_actuated(bool pin_high, oamr_contact_sense_t sense,
                                        bool *actuated);

/* E-stop: an unusable sense counts as pressed (stop). */
bool oamr_estop_pressed(bool pin_high, oamr_contact_sense_t sense);

/* RESET: an unusable sense counts as not pressed (never grants a reset). */
bool oamr_reset_pressed(bool pin_high, oamr_contact_sense_t sense);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRY_CONTACT_H */

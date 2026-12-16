/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRY_CONTACT_H
#define OAMR_DRY_CONTACT_H

#include "oamr/debounce.h"
#include "oamr/status.h"

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A dry contact block wired straight to a GPIO input that has a pull-up to
 * 3.3 V: the contact connects the pin to ground when it is closed, so a closed
 * contact reads low and an open contact reads high.
 *
 *   NC (normally closed): low  = contact closed = button released, wire intact
 *                         high = contact open   = button pressed OR wire broken
 *   NO (normally open):   low  = contact closed = button pressed
 *                         high = contact open   = button released
 *
 * An NC block is the right one for an E-stop: a broken wire reads the same as
 * a pressed button. A sense value that is neither NC nor NO is not usable and
 * fails to the safe side of each helper.
 */
typedef enum {
    OAMR_CONTACT_SENSE_NC = 1,
    OAMR_CONTACT_SENSE_NO = 2
} oamr_contact_sense_t;

/*
 * Sets *actuated to true if the button is pressed. Returns OAMR_STATUS_OK, or
 * OAMR_STATUS_INVALID (and leaves *actuated unchanged) for a sense value that
 * is not NC or NO, or a NULL output.
 */
oamr_status_t oamr_dry_contact_actuated(bool pin_high, oamr_contact_sense_t sense,
                                        bool *actuated);

/* E-stop: an unusable sense counts as pressed (stop). */
bool oamr_estop_pressed(bool pin_high, oamr_contact_sense_t sense);

/* RESET: an unusable sense counts as not pressed (never grants a reset). */
bool oamr_reset_pressed(bool pin_high, oamr_contact_sense_t sense);

/*
 * The same two answers from a debounced level. Until an input has been stable
 * once (OAMR_DEBOUNCE_UNKNOWN) an E-stop reads as pressed and RESET as not
 * pressed: nothing is released or granted on a level that has not been seen.
 */
bool oamr_estop_pressed_debounced(oamr_debounce_state_t level, oamr_contact_sense_t sense);
bool oamr_reset_pressed_debounced(oamr_debounce_state_t level, oamr_contact_sense_t sense);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRY_CONTACT_H */

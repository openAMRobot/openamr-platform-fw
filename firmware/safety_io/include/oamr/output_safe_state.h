/* SPDX-License-Identifier: MIT */
#ifndef OAMR_OUTPUT_SAFE_STATE_H
#define OAMR_OUTPUT_SAFE_STATE_H

#include "oamr/status.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Boot-time safe state for discrete outputs.
 *
 * A board describes every output it drives with its inactive level (the level
 * at which the load is off or de-energised). The output is first given its
 * inactive level in the output data register while the pin is still an input
 * or analog pin, and only then switched to a driven output, so the pin never
 * drives an active level. The board operations are supplied as a port; this
 * module touches no register.
 *
 * An output whose inactive level is low can ask for an internal pull-down
 * while it is still an input (pull_down = 1). The board turns the pin into an
 * input with the pull-down first, so the pin reads low instead of floating
 * from that moment until the driver is enabled; the board keeps the pull-down
 * on after the pin becomes an output (it is harmless on a push-pull output and
 * matches the generated GPIO initialisation). An external pull-down is still
 * needed for the time before this code runs.
 *
 * Until the board code runs after reset the pin is not driven at all (the
 * device resets GPIO pins to a non-driving state). That window has to be
 * covered by external hardware (a pull resistor or a driver whose input
 * defaults to inactive); this module cannot cover it.
 */
typedef struct {
    const char *name;
    char port;              /* 'A'..'K' */
    uint8_t pin;            /* 0..15 */
    uint8_t inactive_level; /* 0 or 1 */
    uint8_t pull_down;      /* 1: internal pull-down while an input and after; needs inactive_level 0 */
} oamr_output_desc_t;

typedef struct {
    /* Set the output data register of the pin to level (0 or 1). */
    void (*write_level)(void *ctx, const oamr_output_desc_t *output, uint8_t level);
    /* Switch the pin to a driven (push-pull) output. */
    void (*enable_output)(void *ctx, const oamr_output_desc_t *output);
    void *ctx;
    /* Make the pin an input with its pull-down (called only for pull_down = 1,
     * before any level is written). May be NULL if no entry asks for it. */
    void (*prepare_input)(void *ctx, const oamr_output_desc_t *output);
} oamr_output_port_t;

/*
 * OAMR_STATUS_OK if the table has at least one entry, every entry has a name,
 * a port letter A..K, a pin 0..15, a level of 0 or 1 and a pull_down of 0 or 1
 * (1 only with inactive level 0), and no two entries name the same pin.
 * OAMR_STATUS_INVALID otherwise.
 */
oamr_status_t oamr_outputs_validate(const oamr_output_desc_t *table, size_t count);

/*
 * Validates the table, then (1) puts every pull_down pin in its pull-down
 * input state, (2) writes every inactive level and (3) only afterwards enables
 * the drivers, in table order. An invalid table or port, or an entry that asks
 * for a pull-down when the port has no prepare_input, changes nothing and
 * returns OAMR_STATUS_INVALID.
 */
oamr_status_t oamr_outputs_apply_inactive(const oamr_output_desc_t *table, size_t count,
                                          const oamr_output_port_t *port);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_OUTPUT_SAFE_STATE_H */

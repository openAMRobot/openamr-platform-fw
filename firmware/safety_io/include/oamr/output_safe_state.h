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
 * drives an active level. The two board operations are supplied as a port;
 * this module touches no register.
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
} oamr_output_desc_t;

typedef struct {
    /* Set the output data register of the pin to level (0 or 1). */
    void (*write_level)(void *ctx, const oamr_output_desc_t *output, uint8_t level);
    /* Switch the pin to a driven (push-pull) output. */
    void (*enable_output)(void *ctx, const oamr_output_desc_t *output);
    void *ctx;
} oamr_output_port_t;

/*
 * OAMR_STATUS_OK if the table has at least one entry, every entry has a name,
 * a port letter A..K, a pin 0..15 and a level of 0 or 1, and no two entries
 * name the same pin. OAMR_STATUS_INVALID otherwise.
 */
oamr_status_t oamr_outputs_validate(const oamr_output_desc_t *table, size_t count);

/*
 * Validates the table, then writes every inactive level and only afterwards
 * enables the drivers, in table order. An invalid table or port changes
 * nothing and returns OAMR_STATUS_INVALID.
 */
oamr_status_t oamr_outputs_apply_inactive(const oamr_output_desc_t *table, size_t count,
                                          const oamr_output_port_t *port);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_OUTPUT_SAFE_STATE_H */

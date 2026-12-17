/* SPDX-License-Identifier: MIT */
#ifndef BOARD_Y32_H
#define BOARD_Y32_H

#include "oamr/debounce.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * What the debounced Y32 level means (PNOZ s3 semiconductor output Y32: high = safety contacts closed). The level on the
 * pin depends on the front end, so the polarity is a build constant (OAMR_Y32_CONTACTS_CLOSED_LEVEL in oamr_board_pins.h:
 * 0 for the optocoupler, where PC8 low = Y32 high = closed). Unknown until the level has been stable once, after a
 * sampling gap and after a clock discontinuity. "Open" and "unknown" are the stop side; "closed" never enables anything
 * by itself (the stop logic is step 2.2).
 */
typedef enum {
  BOARD_Y32_UNKNOWN = 0,
  BOARD_Y32_OPEN = 1,
  BOARD_Y32_CLOSED = 2
} board_y32_contacts_t;

static inline board_y32_contacts_t board_y32_contacts_from_level(oamr_debounce_state_t level, uint32_t closed_level)
{
  if (level == OAMR_DEBOUNCE_HIGH)
  {
    return closed_level != 0U ? BOARD_Y32_CLOSED : BOARD_Y32_OPEN;
  }
  if (level == OAMR_DEBOUNCE_LOW)
  {
    return closed_level != 0U ? BOARD_Y32_OPEN : BOARD_Y32_CLOSED;
  }
  return BOARD_Y32_UNKNOWN;
}

#ifdef __cplusplus
}
#endif

#endif /* BOARD_Y32_H */

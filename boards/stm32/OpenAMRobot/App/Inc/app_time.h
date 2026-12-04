/* SPDX-License-Identifier: MIT */
#ifndef APP_TIME_H
#define APP_TIME_H

#include <stdint.h>

/* Boot-relative monotonic microseconds at the 1 ms HAL capture resolution.
 * Safe in foreground, PendSV and peripheral IRQ context. */
uint64_t app_monotonic_us(void);

#endif

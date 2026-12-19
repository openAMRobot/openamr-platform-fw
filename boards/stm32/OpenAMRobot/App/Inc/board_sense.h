/* SPDX-License-Identifier: MIT */
#ifndef BOARD_SENSE_H
#define BOARD_SENSE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The A voltage sense: the battery voltage on PA3 (ADC1_INP15), for diagnostics and as a backup for FW-6
 * (Architecture E, 7.17-K; not a safety input). One reading is OAMR_SENSE_AVG_SAMPLES software-started
 * single conversions of one channel, 12 bit, polled for the end of each conversion (no DMA, no continuous mode,
 * no interrupt), averaged in firmware (oamr_adc_average) and scaled through the 47 kohm / 3.9 kohm divider.
 *
 * board_sense_sample() waits for each conversion at most OAMR_SENSE_CONVERSION_TIMEOUT_MS and gives up at the
 * first failure, so it can never take more than the conversion time of the whole reading plus one timeout. A
 * failed call leaves the previous reading in place (its time is not refreshed, so it goes stale) and counts a
 * failure.
 */
typedef struct
{
  bool valid;             /* a reading has been taken since boot */
  uint64_t time_us;       /* boot-relative time of the end of the last good reading */
  uint32_t a_mv;          /* input voltage at A, millivolts */
  bool a_saturated;       /* a sample was at converter full scale: the value is a lower bound */
  uint32_t failures;      /* failed readings since boot */
} board_sense_t;

bool board_sense_sample(uint64_t now_us);

/* True if a reading exists and is not older than OAMR_SENSE_MAX_AGE_MS. */
bool board_sense_fresh(uint64_t now_us);

const board_sense_t *board_sense_latest(void);

/* Forget the last reading: board_sense_fresh() is false until a new one is taken. */
void board_sense_invalidate(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_SENSE_H */

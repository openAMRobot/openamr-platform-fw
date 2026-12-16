/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ADC_AVERAGE_H
#define OAMR_ADC_AVERAGE_H

#include "oamr/adc_divider.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* The most samples one average may take (4096 x 65535 fits in 32 bits). */
#define OAMR_ADC_AVERAGE_MAX_SAMPLES 4096u

typedef struct {
    uint32_t mean_counts;      /* rounded to nearest, half up */
    uint32_t min_counts;
    uint32_t max_counts;
    uint32_t saturated_count;  /* samples equal to full scale */
    bool saturated;            /* at least one sample was at full scale */
} oamr_adc_average_t;

/*
 * Averages count converter codes read from samples[0], samples[stride], ...
 * so that one buffer holding an interleaved sequence of several channels
 * (A0 M0 A1 M1 ... for a two-channel regular sequence, stride 2) can be
 * averaged per channel without copying.
 *
 * Returns OAMR_STATUS_OK, or OAMR_STATUS_INVALID (output zeroed) for a NULL
 * pointer, count 0 or above OAMR_ADC_AVERAGE_MAX_SAMPLES, stride 0, a full
 * scale of 0 or above 65535, or any sample above full scale (not a reading).
 * A sample equal to full scale is a valid code, counted and flagged: the
 * input may be clipped, so the mean is a lower bound. A mean of 0 is valid:
 * it is a near-0 V input, not an error.
 */
oamr_status_t oamr_adc_average(const uint16_t *samples, size_t count, size_t stride,
                               uint32_t full_scale_counts, oamr_adc_average_t *out);

/*
 * Average, then scale through the divider to the input voltage in millivolts.
 * Sets *saturated if any sample was at full scale. Same errors as above plus
 * an invalid divider.
 */
oamr_status_t oamr_adc_average_to_input_mv(const oamr_adc_divider_t *divider,
                                           const uint16_t *samples, size_t count,
                                           size_t stride, uint32_t *input_mv,
                                           bool *saturated);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ADC_AVERAGE_H */

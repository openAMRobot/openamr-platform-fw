/* SPDX-License-Identifier: MIT */
#include "oamr/adc_average.h"

oamr_status_t oamr_adc_average(const uint16_t *samples, size_t count, size_t stride,
                               uint32_t full_scale_counts, oamr_adc_average_t *out)
{
    uint32_t sum = 0u;
    uint32_t min = UINT32_MAX;
    uint32_t max = 0u;
    uint32_t saturated = 0u;
    size_t i;

    if (out == NULL) {
        return OAMR_STATUS_INVALID;
    }
    out->mean_counts = 0u;
    out->min_counts = 0u;
    out->max_counts = 0u;
    out->saturated_count = 0u;
    out->saturated = false;
    if (samples == NULL || count == 0u || count > OAMR_ADC_AVERAGE_MAX_SAMPLES || stride == 0u ||
        full_scale_counts == 0u || full_scale_counts > UINT16_MAX) {
        return OAMR_STATUS_INVALID;
    }
    for (i = 0u; i < count; i++) {
        uint32_t v = samples[i * stride];

        if (v > full_scale_counts) {
            return OAMR_STATUS_INVALID;
        }
        sum += v;
        if (v < min) {
            min = v;
        }
        if (v > max) {
            max = v;
        }
        if (v == full_scale_counts) {
            saturated++;
        }
    }
    out->mean_counts = (sum + (uint32_t)(count / 2u)) / (uint32_t)count;
    out->min_counts = min;
    out->max_counts = max;
    out->saturated_count = saturated;
    out->saturated = saturated != 0u;
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_adc_average_to_input_mv(const oamr_adc_divider_t *divider,
                                           const uint16_t *samples, size_t count,
                                           size_t stride, uint32_t *input_mv,
                                           bool *saturated)
{
    oamr_adc_average_t avg;
    uint32_t full = oamr_adc_divider_full_scale_counts(divider);

    if (input_mv == NULL || saturated == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *input_mv = 0u;
    *saturated = false;
    if (full == 0u || oamr_adc_average(samples, count, stride, full, &avg) != OAMR_STATUS_OK) {
        return OAMR_STATUS_INVALID;
    }
    *saturated = avg.saturated;
    return oamr_adc_counts_to_input_mv(divider, avg.mean_counts, input_mv);
}

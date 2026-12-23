/* SPDX-License-Identifier: MIT */
#include "oamr/adc_divider.h"

#include <stddef.h>

#define OAMR_ADC_R_MAX_OHM UINT32_C(10000000)
#define OAMR_ADC_VREF_MAX_MV UINT32_C(5000)

bool oamr_adc_divider_valid(const oamr_adc_divider_t *divider)
{
    uint64_t sum;
    uint64_t full_scale_input;

    if (divider == NULL || divider->r_top_ohm == 0u || divider->r_bottom_ohm == 0u ||
        divider->r_top_ohm > OAMR_ADC_R_MAX_OHM || divider->r_bottom_ohm > OAMR_ADC_R_MAX_OHM ||
        divider->vref_mv == 0u || divider->vref_mv > OAMR_ADC_VREF_MAX_MV ||
        divider->adc_bits < 8u || divider->adc_bits > 16u) {
        return false;
    }
    sum = (uint64_t)divider->r_top_ohm + divider->r_bottom_ohm;
    full_scale_input = ((uint64_t)divider->vref_mv * sum) / divider->r_bottom_ohm;
    return full_scale_input < UINT32_MAX;
}

uint32_t oamr_adc_divider_full_scale_counts(const oamr_adc_divider_t *divider)
{
    if (!oamr_adc_divider_valid(divider)) {
        return 0u;
    }
    return (UINT32_C(1) << divider->adc_bits) - 1u;
}

uint32_t oamr_adc_divider_full_scale_input_mv(const oamr_adc_divider_t *divider)
{
    uint64_t sum;
    uint64_t numerator;

    if (!oamr_adc_divider_valid(divider)) {
        return 0u;
    }
    sum = (uint64_t)divider->r_top_ohm + divider->r_bottom_ohm;
    numerator = (uint64_t)divider->vref_mv * sum;
    return (uint32_t)((numerator + (divider->r_bottom_ohm / 2u)) / divider->r_bottom_ohm);
}

uint32_t oamr_adc_divider_source_ohm(const oamr_adc_divider_t *divider)
{
    uint64_t sum;

    if (!oamr_adc_divider_valid(divider)) {
        return 0u;
    }
    sum = (uint64_t)divider->r_top_ohm + divider->r_bottom_ohm;
    return (uint32_t)(((uint64_t)divider->r_top_ohm * divider->r_bottom_ohm + (sum / 2u)) / sum);
}

oamr_status_t oamr_adc_counts_to_pin_mv(const oamr_adc_divider_t *divider,
                                        uint32_t counts, uint32_t *pin_mv)
{
    uint32_t full;

    if (pin_mv == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *pin_mv = 0u;
    full = oamr_adc_divider_full_scale_counts(divider);
    if (full == 0u || counts > full) {
        return OAMR_STATUS_INVALID;
    }
    *pin_mv = (uint32_t)((((uint64_t)counts * divider->vref_mv) + (full / 2u)) / full);
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_adc_counts_to_input_mv(const oamr_adc_divider_t *divider,
                                          uint32_t counts, uint32_t *input_mv)
{
    uint32_t full;
    uint64_t sum;
    uint64_t numerator;
    uint64_t denominator;

    if (input_mv == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *input_mv = 0u;
    full = oamr_adc_divider_full_scale_counts(divider);
    if (full == 0u || counts > full) {
        return OAMR_STATUS_INVALID;
    }
    sum = (uint64_t)divider->r_top_ohm + divider->r_bottom_ohm;
    numerator = (uint64_t)counts * divider->vref_mv * sum;
    denominator = (uint64_t)full * divider->r_bottom_ohm;
    *input_mv = (uint32_t)((numerator + (denominator / 2u)) / denominator);
    return OAMR_STATUS_OK;
}

oamr_status_t oamr_adc_input_mv_to_counts(const oamr_adc_divider_t *divider,
                                          uint32_t input_mv, uint32_t *counts)
{
    uint32_t full;
    uint64_t sum;
    uint64_t numerator;
    uint64_t denominator;
    uint64_t value;

    if (counts == NULL) {
        return OAMR_STATUS_INVALID;
    }
    *counts = 0u;
    full = oamr_adc_divider_full_scale_counts(divider);
    if (full == 0u) {
        return OAMR_STATUS_INVALID;
    }
    sum = (uint64_t)divider->r_top_ohm + divider->r_bottom_ohm;
    denominator = (uint64_t)divider->vref_mv * sum;
    /* input * r_bottom * full <= vref * sum * full here, which is far below 2^64. */
    if ((uint64_t)input_mv * divider->r_bottom_ohm > denominator) {
        *counts = full;
        return OAMR_STATUS_OVERFLOW;
    }
    numerator = (uint64_t)input_mv * divider->r_bottom_ohm * full;
    value = (numerator + (denominator / 2u)) / denominator;
    if (value > full) {
        value = full;
    }
    *counts = (uint32_t)value;
    return OAMR_STATUS_OK;
}

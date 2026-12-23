/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ADC_DIVIDER_H
#define OAMR_ADC_DIVIDER_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Integer scaling of a resistor-divider voltage measurement:
 *
 *   input --[ r_top ]--+--[ r_bottom ]-- ground
 *                      |
 *                      +--> ADC pin
 *
 * The divider values, the reference voltage and the converter resolution are
 * board data passed in by the caller (a board config header); nothing here
 * knows a board, a pin or a converter peripheral. A converter code of
 * (2^bits - 1) is the reference voltage, the same convention as the vendor
 * counts-to-voltage macros. Results are rounded to the nearest millivolt.
 * Resistor tolerance, converter offset/gain error and source-impedance
 * settling are not modelled here.
 */
typedef struct {
    uint32_t r_top_ohm;
    uint32_t r_bottom_ohm;
    uint32_t vref_mv;
    uint8_t adc_bits;
} oamr_adc_divider_t;

/*
 * True if both resistors are 1 ohm..10 Mohm, vref is 1..5000 mV, bits is
 * 8..16 and the full-scale input voltage fits in 32 bits of millivolts.
 */
bool oamr_adc_divider_valid(const oamr_adc_divider_t *divider);

/* 2^bits - 1, or 0 for an invalid divider. */
uint32_t oamr_adc_divider_full_scale_counts(const oamr_adc_divider_t *divider);

/* Input voltage that reads as full scale; 0 for an invalid divider. */
uint32_t oamr_adc_divider_full_scale_input_mv(const oamr_adc_divider_t *divider);

/* Resistance the ADC pin sees looking back into the divider: Rt*Rb/(Rt+Rb). */
uint32_t oamr_adc_divider_source_ohm(const oamr_adc_divider_t *divider);

/*
 * OAMR_STATUS_OK, or OAMR_STATUS_INVALID for an invalid divider, a NULL
 * output or counts above full scale (the output is then set to 0).
 */
oamr_status_t oamr_adc_counts_to_pin_mv(const oamr_adc_divider_t *divider,
                                        uint32_t counts, uint32_t *pin_mv);
oamr_status_t oamr_adc_counts_to_input_mv(const oamr_adc_divider_t *divider,
                                          uint32_t counts, uint32_t *input_mv);

/*
 * Inverse, for turning a voltage threshold into a code. OAMR_STATUS_OVERFLOW
 * (with *counts = full scale) if the voltage is beyond what the converter can
 * read; OAMR_STATUS_INVALID for an invalid divider or NULL output.
 */
oamr_status_t oamr_adc_input_mv_to_counts(const oamr_adc_divider_t *divider,
                                          uint32_t input_mv, uint32_t *counts);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ADC_DIVIDER_H */

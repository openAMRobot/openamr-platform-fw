/* SPDX-License-Identifier: MIT */
#include "board_sense.h"

#include "main.h"
#include "oamr/adc_average.h"
#include "oamr/adc_divider.h"
#include "oamr_board_config.h"

extern ADC_HandleTypeDef hadc1;

static uint16_t samples[OAMR_SENSE_AVG_SAMPLES * OAMR_SENSE_CHANNELS];
static board_sense_t latest;

static bool board_sense_run_sequences(void)
{
  uint32_t n;
  uint32_t ch;

  for (n = 0U; n < OAMR_SENSE_AVG_SAMPLES; n++)
  {
    if (HAL_ADC_Start(&hadc1) != HAL_OK)
    {
      return false;
    }
    for (ch = 0U; ch < OAMR_SENSE_CHANNELS; ch++)
    {
      if (HAL_ADC_PollForConversion(&hadc1, OAMR_SENSE_CONVERSION_TIMEOUT_MS) != HAL_OK)
      {
        return false;
      }
      samples[(n * OAMR_SENSE_CHANNELS) + ch] = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
  }
  return true;
}

bool board_sense_sample(uint64_t now_us)
{
  const oamr_adc_divider_t divider = {OAMR_SENSE_R_TOP_OHM, OAMR_SENSE_R_BOTTOM_OHM, OAMR_ADC_VREF_MV,
                                      OAMR_ADC_RESOLUTION_BITS};
  uint32_t a_mv = 0U;
  uint32_t m_mv = 0U;
  bool a_sat = false;
  bool m_sat = false;

  if (!board_sense_run_sequences() ||
      oamr_adc_average_to_input_mv(&divider, &samples[0], OAMR_SENSE_AVG_SAMPLES, OAMR_SENSE_CHANNELS, &a_mv,
                                   &a_sat) != OAMR_STATUS_OK ||
      oamr_adc_average_to_input_mv(&divider, &samples[1], OAMR_SENSE_AVG_SAMPLES, OAMR_SENSE_CHANNELS, &m_mv,
                                   &m_sat) != OAMR_STATUS_OK)
  {
    (void)HAL_ADC_Stop(&hadc1);
    latest.failures++;
    return false;
  }
  latest.valid = true;
  latest.time_us = now_us;
  latest.a_mv = a_mv;
  latest.m_mv = m_mv;
  latest.a_saturated = a_sat;
  latest.m_saturated = m_sat;
  return true;
}

bool board_sense_fresh(uint64_t now_us)
{
  return latest.valid && now_us >= latest.time_us &&
         (now_us - latest.time_us) <= ((uint64_t)OAMR_SENSE_MAX_AGE_MS * UINT64_C(1000));
}

const board_sense_t *board_sense_latest(void)
{
  return &latest;
}

void board_sense_invalidate(void)
{
  latest.valid = false;
}

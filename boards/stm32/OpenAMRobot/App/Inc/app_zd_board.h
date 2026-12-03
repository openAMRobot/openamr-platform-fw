/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Option B board layer (zd_pwm_encoder profile): AS5040 encoder timers and
 * the real ZBLD output adapter.
 *
 * Encoder timer set-up follows firmware_stm32/Src/stm32_encoder.cpp of
 * krinkin/linorobot2_hardware_stm32 (branch stm32, commit 3123b90), Apache
 * License 2.0, copyright its contributors; modified by OpenAMRobot (2026)
 * for the H723 (TIM3 16-bit, TIM23 32-bit). See THIRD_PARTY_NOTICES.md.
 *
 * PIN STATUS (nothing here is in the .ioc; no .ioc change is made):
 *   - encoder inputs: CANDIDATE pins, firmware owner to release. The timers
 *     are configured only when the image is built with
 *     OAMR_ZD_ENCODER_PINS=ON; otherwise every counter read fails and the
 *     drive core holds FEEDBACK inhibit.
 *   - ZBLD speed (PWM) and FWD/REV outputs and their conditioning: NOT
 *     RELEASED. The constants below are placeholders (TODO(Evans)); the real
 *     adapter refuses to start while they are placeholders, and the image
 *     always uses the no-output adapter.
 */
#ifndef APP_ZD_BOARD_H
#define APP_ZD_BOARD_H

#include "main.h"
#include "oamr/zd_output.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- encoder inputs: candidate, firmware owner to release ---- */
#define APP_ZD_ENC_LEFT_TIM TIM3          /* candidate, firmware owner to release */
#define APP_ZD_ENC_LEFT_A_PORT GPIOB      /* PB4 TIM3_CH1: candidate, firmware owner to release */
#define APP_ZD_ENC_LEFT_A_PIN GPIO_PIN_4
#define APP_ZD_ENC_LEFT_B_PORT GPIOB      /* PB5 TIM3_CH2: candidate, firmware owner to release */
#define APP_ZD_ENC_LEFT_B_PIN GPIO_PIN_5
#define APP_ZD_ENC_LEFT_AF GPIO_AF2_TIM3
#define APP_ZD_ENC_RIGHT_TIM TIM23        /* candidate, firmware owner to release */
#define APP_ZD_ENC_RIGHT_A_PORT GPIOF     /* PF0 TIM23_CH1: candidate, firmware owner to release */
#define APP_ZD_ENC_RIGHT_A_PIN GPIO_PIN_0
#define APP_ZD_ENC_RIGHT_B_PORT GPIOF     /* PF1 TIM23_CH2: candidate, firmware owner to release */
#define APP_ZD_ENC_RIGHT_B_PIN GPIO_PIN_1
#define APP_ZD_ENC_RIGHT_AF GPIO_AF13_TIM23
/* Input filter on TI1/TI2 (0..15). TODO(Evans): confirm against the AS5040
 * A/B edge rate and the cable; 4 = fDTS/2, N=6. */
#define APP_ZD_ENC_FILTER 4U

/* ---- ZBLD outputs: NOT RELEASED, placeholders, TODO(Evans) ---- */
#define APP_ZD_OUTPUT_PINS_RELEASED 0     /* TODO(Evans): 1 once pins and conditioning exist */
#define APP_ZD_PWM_TIM ((TIM_TypeDef *)0) /* TODO(Evans): speed-command timer */
#define APP_ZD_PWM_LEFT_CH 0U             /* TODO(Evans): 1..4 */
#define APP_ZD_PWM_RIGHT_CH 0U            /* TODO(Evans): 1..4 */
#define APP_ZD_DIR_LEFT_FWD_PORT ((GPIO_TypeDef *)0)  /* TODO(Evans) */
#define APP_ZD_DIR_LEFT_FWD_PIN 0U
#define APP_ZD_DIR_LEFT_REV_PORT ((GPIO_TypeDef *)0)  /* TODO(Evans) */
#define APP_ZD_DIR_LEFT_REV_PIN 0U
#define APP_ZD_DIR_RIGHT_FWD_PORT ((GPIO_TypeDef *)0) /* TODO(Evans) */
#define APP_ZD_DIR_RIGHT_FWD_PIN 0U
#define APP_ZD_DIR_RIGHT_REV_PORT ((GPIO_TypeDef *)0) /* TODO(Evans) */
#define APP_ZD_DIR_RIGHT_REV_PIN 0U
/* Logic level that makes a ZBLD direction input active. TODO(Evans): depends
 * on the conditioning (the ZBLD inputs are active when pulled to COM). */
#define APP_ZD_DIR_ACTIVE_HIGH 1

#define APP_ZD_PWM_HZ 3000U /* legacy 3 kHz baseline */

/* Configure the encoder timers (only with OAMR_ZD_ENCODER_PINS). Returns
 * true when both timers count. */
bool app_zd_encoders_init(void);
bool app_zd_encoders_ready(void);
/* oamr_zd_read_counter_fn */
bool app_zd_read_counter(void *ctx, uint8_t wheel, uint32_t *raw);

/* Timer compare range (ARR + 1) of a 3 kHz PWM on the APB1 timer clock. Used
 * by the no-output adapter too, so the logged compare values are the ones
 * the real adapter would write. */
uint32_t app_zd_pwm_period(void);

/* Real adapter. Returns false (and touches nothing) while the output pins
 * are not released; the caller then keeps the no-output adapter. */
bool app_zd_real_output_init(oamr_zd_output_ops_t *ops);

#ifdef __cplusplus
}
#endif

#endif /* APP_ZD_BOARD_H */

/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Option B board layer. Encoder and PWM timer set-up follows
 * firmware_stm32/Src/stm32_encoder.cpp and stm32_motor.cpp of
 * krinkin/linorobot2_hardware_stm32 (branch stm32, commit 3123b90), Apache
 * License 2.0, copyright its contributors; modified by OpenAMRobot (2026).
 * See app_zd_board.h and THIRD_PARTY_NOTICES.md.
 */
#include "app_zd_board.h"

#include <stddef.h>
#include <string.h>

#if !defined(OAMR_DRIVE_PROFILE_ZD_PWM_ENCODER_BUILD)
#error "app_zd_board.c belongs to the zd_pwm_encoder build profile"
#endif

static TIM_HandleTypeDef enc_tim[2];
static bool enc_ready;

#if defined(OAMR_ZD_ENCODER_PINS)
static bool enc_one(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t period)
{
  TIM_Encoder_InitTypeDef cfg;

  (void)memset(h, 0, sizeof(*h));
  (void)memset(&cfg, 0, sizeof(cfg));
  h->Instance = inst;
  h->Init.Prescaler = 0U;
  h->Init.CounterMode = TIM_COUNTERMODE_UP;
  h->Init.Period = period;
  h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  cfg.EncoderMode = TIM_ENCODERMODE_TI12; /* x4 */
  cfg.IC1Polarity = TIM_ICPOLARITY_RISING;
  cfg.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  cfg.IC1Prescaler = TIM_ICPSC_DIV1;
  cfg.IC1Filter = APP_ZD_ENC_FILTER;
  cfg.IC2Polarity = TIM_ICPOLARITY_RISING;
  cfg.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  cfg.IC2Prescaler = TIM_ICPSC_DIV1;
  cfg.IC2Filter = APP_ZD_ENC_FILTER;
  if (HAL_TIM_Encoder_Init(h, &cfg) != HAL_OK)
  {
    return false;
  }
  return HAL_TIM_Encoder_Start(h, TIM_CHANNEL_ALL) == HAL_OK;
}

static void enc_pin(GPIO_TypeDef *port, uint32_t pin, uint32_t af)
{
  GPIO_InitTypeDef g;
  (void)memset(&g, 0, sizeof(g));
  g.Pin = pin;
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_PULLUP; /* TODO(Evans): AS5040 A/B are push-pull; confirm pull */
  g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}
#endif

bool app_zd_encoders_init(void)
{
  enc_ready = false;
#if defined(OAMR_ZD_ENCODER_PINS)
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM23_CLK_ENABLE();
  enc_pin(APP_ZD_ENC_LEFT_A_PORT, APP_ZD_ENC_LEFT_A_PIN, APP_ZD_ENC_LEFT_AF);
  enc_pin(APP_ZD_ENC_LEFT_B_PORT, APP_ZD_ENC_LEFT_B_PIN, APP_ZD_ENC_LEFT_AF);
  enc_pin(APP_ZD_ENC_RIGHT_A_PORT, APP_ZD_ENC_RIGHT_A_PIN, APP_ZD_ENC_RIGHT_AF);
  enc_pin(APP_ZD_ENC_RIGHT_B_PORT, APP_ZD_ENC_RIGHT_B_PIN, APP_ZD_ENC_RIGHT_AF);
  enc_ready = enc_one(&enc_tim[0], APP_ZD_ENC_LEFT_TIM, 0xFFFFU) &&
              enc_one(&enc_tim[1], APP_ZD_ENC_RIGHT_TIM, 0xFFFFFFFFU);
#endif
  return enc_ready;
}

bool app_zd_encoders_ready(void)
{
  return enc_ready;
}

bool app_zd_read_counter(void *ctx, uint8_t wheel, uint32_t *raw)
{
  (void)ctx;
  if (!enc_ready || (wheel > 1U) || (raw == NULL))
  {
    return false;
  }
  *raw = enc_tim[wheel].Instance->CNT;
  return true;
}

uint32_t app_zd_pwm_period(void)
{
  /* APB1 timers run at 2 x PCLK1 when the APB1 prescaler is not 1 (RM0468). */
  uint32_t pclk = HAL_RCC_GetPCLK1Freq();
  uint32_t clk = ((RCC->D2CFGR & RCC_D2CFGR_D2PPRE1) != 0U) ? 2U * pclk : pclk;
  uint32_t period = clk / APP_ZD_PWM_HZ;
  if (period > 65536U)
  {
    period = 65536U; /* a 16-bit timer with PSC 0; PSC would change it */
  }
  return (period < 2U) ? 2U : period;
}

/* ---- real adapter (inactive until the pins are released) ---- */
typedef struct
{
  GPIO_TypeDef *fwd_port;
  uint32_t fwd_pin;
  GPIO_TypeDef *rev_port;
  uint32_t rev_pin;
  uint32_t channel;
} app_zd_wheel_pins_t;

static const app_zd_wheel_pins_t wheel_pins[2] = {
  {APP_ZD_DIR_LEFT_FWD_PORT, APP_ZD_DIR_LEFT_FWD_PIN, APP_ZD_DIR_LEFT_REV_PORT,
   APP_ZD_DIR_LEFT_REV_PIN, APP_ZD_PWM_LEFT_CH},
  {APP_ZD_DIR_RIGHT_FWD_PORT, APP_ZD_DIR_RIGHT_FWD_PIN, APP_ZD_DIR_RIGHT_REV_PORT,
   APP_ZD_DIR_RIGHT_REV_PIN, APP_ZD_PWM_RIGHT_CH},
};

static void dir_write(GPIO_TypeDef *port, uint32_t pin, bool active)
{
  bool level = (APP_ZD_DIR_ACTIVE_HIGH != 0) ? active : !active;
  port->BSRR = level ? pin : (pin << 16U);
}

static void compare_write(uint32_t channel, uint32_t value)
{
  TIM_TypeDef *t = APP_ZD_PWM_TIM;
  switch (channel)
  {
    case 1U: t->CCR1 = value; break;
    case 2U: t->CCR2 = value; break;
    case 3U: t->CCR3 = value; break;
    case 4U: t->CCR4 = value; break;
    default: break;
  }
}

static bool real_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare,
                       uint32_t period, uint64_t now_us)
{
  const app_zd_wheel_pins_t *p;
  (void)ctx;
  (void)period;
  (void)now_us;
  if (wheel > 1U)
  {
    return false;
  }
  p = &wheel_pins[wheel];
  /* Duty first to zero, then both directions inactive, then the one
   * requested, then the duty: never FWD and REV together. */
  compare_write(p->channel, 0U);
  dir_write(p->fwd_port, p->fwd_pin, false);
  dir_write(p->rev_port, p->rev_pin, false);
  if (dir == OAMR_ZD_DIR_FWD)
  {
    dir_write(p->fwd_port, p->fwd_pin, true);
  }
  else if (dir == OAMR_ZD_DIR_REV)
  {
    dir_write(p->rev_port, p->rev_pin, true);
  }
  else
  {
    return true;
  }
  compare_write(p->channel, compare);
  return true;
}

static bool real_disable(void *ctx, uint64_t now_us)
{
  uint8_t w;
  (void)ctx;
  for (w = 0U; w < 2U; ++w)
  {
    (void)real_apply(NULL, w, OAMR_ZD_DIR_NONE, 0U, 0U, now_us);
  }
  return true;
}

bool app_zd_real_output_init(oamr_zd_output_ops_t *ops)
{
  uint8_t w;
  if ((ops == NULL) || (APP_ZD_OUTPUT_PINS_RELEASED == 0) || (APP_ZD_PWM_TIM == NULL))
  {
    return false; /* not released: the caller keeps the no-output adapter */
  }
  for (w = 0U; w < 2U; ++w)
  {
    if ((wheel_pins[w].fwd_port == NULL) || (wheel_pins[w].rev_port == NULL) ||
        (wheel_pins[w].channel < 1U) || (wheel_pins[w].channel > 4U))
    {
      return false;
    }
  }
  /* TODO(Evans): GPIO and timer clock/mode set-up for the released pins
   * (direction outputs driven inactive before they become outputs; PWM
   * timer PSC 0, ARR = app_zd_pwm_period() - 1, PWM mode 1, CCRx = 0). */
  (void)memset(ops, 0, sizeof(*ops));
  ops->apply = real_apply;
  ops->disable_all = real_disable;
  ops->note = NULL;
  ops->ctx = NULL;
  return false; /* stays false until the set-up above exists */
}

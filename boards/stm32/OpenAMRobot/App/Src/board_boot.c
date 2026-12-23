/* SPDX-License-Identifier: MIT */
#include "board_boot.h"

#include "board_gpio.h"
#include "main.h"
#include "oamr/output_safe_state.h"
#include "oamr_board_pins.h"
#include "stm32h7_reset_flags.h"

_Static_assert(RCC_RSR_RMVF == OAMR_STM32H7_RSR_RMVF, "RMVF bit position");
_Static_assert(RCC_RSR_BORRSTF == OAMR_STM32H7_RSR_BORRSTF, "BORRSTF bit position");
_Static_assert(RCC_RSR_PINRSTF == OAMR_STM32H7_RSR_PINRSTF, "PINRSTF bit position");
_Static_assert(RCC_RSR_PORRSTF == OAMR_STM32H7_RSR_PORRSTF, "PORRSTF bit position");
_Static_assert(RCC_RSR_SFTRSTF == OAMR_STM32H7_RSR_SFTRSTF, "SFTRSTF bit position");
_Static_assert(RCC_RSR_IWDG1RSTF == OAMR_STM32H7_RSR_IWDG1RSTF, "IWDG1RSTF bit position");
_Static_assert(RCC_RSR_WWDG1RSTF == OAMR_STM32H7_RSR_WWDG1RSTF, "WWDG1RSTF bit position");
_Static_assert(RCC_RSR_LPWRRSTF == OAMR_STM32H7_RSR_LPWRRSTF, "LPWRRSTF bit position");

static oamr_reset_record_t reset_record;

volatile board_reset_log_t board_reset_log;

static uint32_t board_read_and_clear_rsr(void *ctx)
{
  uint32_t flags = RCC->RSR;

  (void)ctx;
  RCC->RSR |= RCC_RSR_RMVF;
  return flags;
}

void board_boot_capture_reset_cause(void)
{
  const oamr_reset_source_t source = {board_read_and_clear_rsr, oamr_stm32h7_decode_rsr, NULL};

  (void)oamr_reset_record_capture(&reset_record, &source);
  board_reset_log.cause = (uint32_t)reset_record.cause;
  board_reset_log.raw_flags = reset_record.raw_flags;
  board_reset_log.unplanned = oamr_reset_cause_is_unplanned(reset_record.cause) ? 1U : 0U;
  board_reset_log.name = oamr_reset_cause_name(reset_record.cause);
  board_reset_log.magic = BOARD_RESET_LOG_MAGIC;
}

const oamr_reset_record_t *board_boot_reset_record(void)
{
  return &reset_record;
}

static uint32_t board_port_clock_bit(char port)
{
  return UINT32_C(1) << (uint32_t)(port - 'A');
}

static void board_gpio_write(void *ctx, const oamr_output_desc_t *output, uint8_t level)
{
  GPIO_TypeDef *gpio = board_gpio_port(output->port);

  (void)ctx;
  if (gpio == NULL)
  {
    return;
  }
  SET_BIT(RCC->AHB4ENR, board_port_clock_bit(output->port));
  (void)READ_BIT(RCC->AHB4ENR, board_port_clock_bit(output->port));
  HAL_GPIO_WritePin(gpio, (uint16_t)(UINT32_C(1) << output->pin), level != 0U ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void board_gpio_enable(void *ctx, const oamr_output_desc_t *output)
{
  GPIO_InitTypeDef init = {0};
  GPIO_TypeDef *gpio = board_gpio_port(output->port);

  (void)ctx;
  if (gpio == NULL)
  {
    return;
  }
  init.Pin = (uint32_t)(UINT32_C(1) << output->pin);
  init.Mode = GPIO_MODE_OUTPUT_PP;
  init.Pull = output->pull_down != 0U ? GPIO_PULLDOWN : GPIO_NOPULL;
  init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &init);
}

/* First step for an output with an internal pull-down: the pin becomes an
 * input with the pull-down on, so it reads low instead of floating until the
 * driver is enabled. */
static void board_gpio_prepare_input(void *ctx, const oamr_output_desc_t *output)
{
  GPIO_InitTypeDef init = {0};
  GPIO_TypeDef *gpio = board_gpio_port(output->port);

  (void)ctx;
  if (gpio == NULL)
  {
    return;
  }
  SET_BIT(RCC->AHB4ENR, board_port_clock_bit(output->port));
  (void)READ_BIT(RCC->AHB4ENR, board_port_clock_bit(output->port));
  init.Pin = (uint32_t)(UINT32_C(1) << output->pin);
  init.Mode = GPIO_MODE_INPUT;
  init.Pull = GPIO_PULLDOWN;
  init.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(gpio, &init);
}

void board_boot_safe_outputs(void)
{
  static const oamr_output_desc_t outputs[] = {
#define OAMR_X_OUT(name, port, pin, level, pull, sig) {name, port, pin, level, pull},
    OAMR_BOARD_OUTPUT_TABLE(OAMR_X_OUT)
#undef OAMR_X_OUT
  };
  const oamr_output_port_t port = {board_gpio_write, board_gpio_enable, NULL, board_gpio_prepare_input};

  if (oamr_outputs_apply_inactive(outputs, sizeof(outputs) / sizeof(outputs[0]), &port) != OAMR_STATUS_OK)
  {
    /* The table is checked by a host test; reaching this is a build error. */
    Error_Handler();
  }
}

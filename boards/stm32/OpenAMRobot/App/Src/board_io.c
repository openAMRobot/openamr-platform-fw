/* SPDX-License-Identifier: MIT */
#include "board_io.h"

#include "board_gpio.h"
#include "main.h"
#include "oamr/dry_contact.h"
#include "oamr_board_config.h"
#include "oamr_board_pins.h"

typedef struct
{
  const char *name;
  char port;
  uint8_t pin;
} input_desc_t;

static const input_desc_t inputs[BOARD_INPUT_COUNT] = {
#define OAMR_X_IN(name, port, pin, pull, exti, sig) {name, port, pin},
    OAMR_BOARD_INPUT_TABLE(OAMR_X_IN)
#undef OAMR_X_IN
};

static const oamr_contact_sense_t contact_sense[BOARD_INPUT_COUNT] = {
    OAMR_STOP_CH1_CONTACT_SENSE,
    OAMR_STOP_CH2_CONTACT_SENSE,
    OAMR_RESET_CONTACT_SENSE,
    OAMR_CONTACT_SENSE_NO, /* IMU INT1 is not a contact; the entry is never used */
};

static const uint32_t stable_us[BOARD_INPUT_COUNT] = {
    OAMR_STOP_INPUT_STABLE_US,
    OAMR_STOP_INPUT_STABLE_US,
    OAMR_RESET_INPUT_STABLE_US,
    0U,
};

#define BOARD_DEBOUNCED_INPUTS 3U

static oamr_debounce_t debouncer[BOARD_DEBOUNCED_INPUTS];
static volatile uint32_t edge_count[BOARD_INPUT_COUNT];

static bool board_io_read_high(board_input_id_t input)
{
  GPIO_TypeDef *gpio = board_gpio_port(inputs[input].port);

  return gpio != NULL && HAL_GPIO_ReadPin(gpio, board_gpio_mask(inputs[input].pin)) == GPIO_PIN_SET;
}

void board_io_init(void)
{
  uint32_t i;

  for (i = 0U; i < BOARD_DEBOUNCED_INPUTS; i++)
  {
    if (oamr_debounce_init(&debouncer[i], stable_us[i], OAMR_INPUT_MAX_SAMPLE_GAP_US) != OAMR_STATUS_OK)
    {
      /* The parameters are checked by static asserts and a host test. */
      Error_Handler();
    }
  }
}

void board_io_reset(void)
{
  uint32_t i;

  for (i = 0U; i < BOARD_DEBOUNCED_INPUTS; i++)
  {
    oamr_debounce_reset(&debouncer[i]);
  }
}

bool board_io_poll(uint64_t now_us)
{
  bool ok = true;
  uint32_t i;

  for (i = 0U; i < BOARD_DEBOUNCED_INPUTS; i++)
  {
    if (oamr_debounce_update(&debouncer[i], board_io_read_high((board_input_id_t)i), now_us, NULL) != OAMR_STATUS_OK)
    {
      ok = false;
    }
  }
  return ok;
}

oamr_debounce_state_t board_io_level_state(board_input_id_t input)
{
  if ((uint32_t)input >= BOARD_DEBOUNCED_INPUTS)
  {
    return OAMR_DEBOUNCE_UNKNOWN;
  }
  return oamr_debounce_state(&debouncer[input]);
}

bool board_io_estop_pressed(board_input_id_t stop)
{
  return oamr_estop_pressed_debounced(board_io_level_state(stop), contact_sense[stop]);
}

bool board_io_reset_pressed(void)
{
  return oamr_reset_pressed_debounced(board_io_level_state(BOARD_INPUT_RESET), contact_sense[BOARD_INPUT_RESET]);
}

bool board_io_imu_int1_level(void)
{
  return board_io_read_high(BOARD_INPUT_IMU_INT1);
}

uint32_t board_io_edge_count(board_input_id_t input)
{
  if ((uint32_t)input >= BOARD_INPUT_COUNT)
  {
    return 0U;
  }
  return edge_count[input];
}

/* EXTI edges, from the handlers in stm32h7xx_it.c. They only count; the level
 * is read and debounced by board_io_poll() in the main loop.
 *
 * Which callback the HAL calls depends on its version. The vendored driver
 * (STM32H7 HAL v1.11.6, stm32h7xx_hal_gpio.c) calls HAL_GPIO_EXTI_Callback for
 * an edge of either polarity and has no edge-specific callbacks; newer releases
 * call HAL_GPIO_EXTI_Rising_Callback and HAL_GPIO_EXTI_Falling_Callback and not
 * the generic one. All three count, so a driver update does not stop the count
 * (the Renode boot test reads the counters through the ELF). */
static void board_io_count_edge(uint16_t gpio_pin)
{
  uint32_t i;

  for (i = 0U; i < BOARD_INPUT_COUNT; i++)
  {
    if (board_gpio_mask(inputs[i].pin) == gpio_pin)
    {
      edge_count[i] = edge_count[i] + 1U;
    }
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  board_io_count_edge(GPIO_Pin);
}

void HAL_GPIO_EXTI_Rising_Callback(uint16_t GPIO_Pin)
{
  board_io_count_edge(GPIO_Pin);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t GPIO_Pin)
{
  board_io_count_edge(GPIO_Pin);
}

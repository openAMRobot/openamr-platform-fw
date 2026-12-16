/* SPDX-License-Identifier: MIT */
#ifndef BOARD_GPIO_H
#define BOARD_GPIO_H

#include "main.h"

/* GPIO port register block for a port letter 'A'..'H', or NULL. */
static inline GPIO_TypeDef *board_gpio_port(char port)
{
  switch (port)
  {
    case 'A': return GPIOA;
    case 'B': return GPIOB;
    case 'C': return GPIOC;
    case 'D': return GPIOD;
    case 'E': return GPIOE;
    case 'F': return GPIOF;
    case 'G': return GPIOG;
    case 'H': return GPIOH;
    default: return NULL;
  }
}

static inline uint16_t board_gpio_mask(uint8_t pin)
{
  return (uint16_t)(UINT32_C(1) << pin);
}

#endif /* BOARD_GPIO_H */

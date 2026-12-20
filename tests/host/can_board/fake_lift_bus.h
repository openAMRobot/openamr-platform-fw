/* SPDX-License-Identifier: MIT */
#ifndef OAMR_FAKE_LIFT_BUS_H
#define OAMR_FAKE_LIFT_BUS_H

#include "stm32h7xx_hal.h"

#include <stdint.h>

extern FDCAN_HandleTypeDef hfdcan3;

unsigned fake_lift_rx_calls(void);
void *fake_lift_rx_last_handle(void);
uint32_t fake_lift_rx_last_its(void);
void fake_lift_reset(void);

#endif

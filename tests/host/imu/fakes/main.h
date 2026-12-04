/* SPDX-License-Identifier: MIT */
#ifndef IMU_TEST_MAIN_H
#define IMU_TEST_MAIN_H
#include <stdint.h>

typedef struct { uint32_t instance; } SPI_HandleTypeDef;
typedef enum { HAL_OK, HAL_TIMEOUT } HAL_StatusTypeDef;
enum { IMU_CS_GPIO_Port = 5, IMU_CS_Pin = 11, GPIO_PIN_RESET = 0, GPIO_PIN_SET = 1 };

void HAL_GPIO_WritePin(unsigned port, unsigned pin, unsigned state);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi, const uint8_t *tx,
                                          uint8_t *rx, uint16_t len, uint32_t timeout);
void HAL_Delay(uint32_t delay_ms);
#endif

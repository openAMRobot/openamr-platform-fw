/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

#include "stm32h7xx_nucleo.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern UART_HandleTypeDef huart3;
extern ADC_HandleTypeDef hadc1;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define CYCLE_OUT_Pin GPIO_PIN_0
#define CYCLE_OUT_GPIO_Port GPIOG
#define MAKE_OUT_Pin GPIO_PIN_1
#define MAKE_OUT_GPIO_Port GPIOG
#define RESET_DIAG_IN_Pin GPIO_PIN_3
#define RESET_DIAG_IN_GPIO_Port GPIOF
#define RESET_DIAG_IN_EXTI_IRQn EXTI3_IRQn
#define STOP_CH1_IN_Pin GPIO_PIN_14
#define STOP_CH1_IN_GPIO_Port GPIOD
#define STOP_CH1_IN_EXTI_IRQn EXTI15_10_IRQn
#define STOP_CH2_IN_Pin GPIO_PIN_15
#define STOP_CH2_IN_GPIO_Port GPIOD
#define STOP_CH2_IN_EXTI_IRQn EXTI15_10_IRQn
#define IMU_INT1_IN_Pin GPIO_PIN_12
#define IMU_INT1_IN_GPIO_Port GPIOG
#define IMU_INT1_IN_EXTI_IRQn EXTI15_10_IRQn
#define IMU_CS_Pin GPIO_PIN_11
#define IMU_CS_GPIO_Port GPIOE
#define SWDIO_Pin GPIO_PIN_13
#define SWDIO_GPIO_Port GPIOA
#define SWCLK_Pin GPIO_PIN_14
#define SWCLK_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

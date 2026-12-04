/* SPDX-License-Identifier: MIT */
/*
 * Base I/O glue (lane A2, RC2-F08/F09): CTL-017 lift link on FDCAN3, the I8
 * base status, and (with OAMR_BASE_UROS) the micro-ROS node on USART3.
 *
 * Without OAMR_BASE_UROS the module still decodes the lift link and builds
 * the status records, but nothing is published and USART3 stays with the
 * diagnostics stream (Evans #78).
 */
#ifndef APP_BASE_IO_H
#define APP_BASE_IO_H

#include "oamr/base_status.h"
#include "oamr/lift_aux.h"
#include "stm32h7xx_hal.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

bool app_base_io_init(uint32_t reset_flags, uint64_t drive_init_us);
void app_base_io_poll(void);
/* Foreground-only request for the trusted host integration. No default
 * caller. An accepted request is queued and can expire before submission. */
bool app_base_io_request_aux(bool light_on, uint8_t duty, bool getac_enable);
oamr_lift_aux_report_t app_base_io_aux_report(void);
#ifdef OAMR_BASE_UROS
/* Called from PendSV, with higher-priority UART and CAN interrupts enabled. */
void app_base_io_drive_service(void);
extern volatile uint32_t app_base_io_max_control_interval_ms;
#endif

/* USART3 callbacks; only used with OAMR_BASE_UROS. */
void app_base_io_uart_rx(UART_HandleTypeDef *huart);
void app_base_io_uart_error(UART_HandleTypeDef *huart);
bool app_base_io_owns_usart3(void);

const oamr_lift_link_t *app_base_io_lift(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_BASE_IO_H */

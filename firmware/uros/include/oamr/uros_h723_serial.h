/* SPDX-License-Identifier: MIT */
#ifndef OAMR_UROS_H723_SERIAL_H
#define OAMR_UROS_H723_SERIAL_H

/* Lab USART3 publication periods at the default 115200 baud. See
 * docs/architecture/h723-serial-telemetry.md for the framing budget. */
#define OAMR_H723_STATUS_PERIOD_MS 250U
#define OAMR_H723_AUX_PERIOD_MS 500U
#define OAMR_H723_ODOM_PERIOD_MS 1000U
#define OAMR_H723_IMU_PERIOD_MS 1000U
#define OAMR_H723_RANGE_PERIOD_MS 1000U
#define OAMR_H723_DEBUG_PERIOD_MS 1000U

#endif

/* SPDX-License-Identifier: MIT */
#ifndef APP_IMU_H
#define APP_IMU_H

#include "oamr/base_status.h"
#include "oamr/icm42688.h"

/* SPI and initialization delays run in the foreground only. */
void app_imu_poll(uint64_t now_us);
oamr_bs_sensor_t app_imu_snapshot(uint64_t now_us, oamr_icm_sample_t *sample);

#endif

/* SPDX-License-Identifier: MIT */
/* Option B additions to app_drive.h, for the micro-ROS glue (app_base_io.c).
 * Built only with the zd_pwm_encoder profile. */
#ifndef APP_DRIVE_ZD_H
#define APP_DRIVE_ZD_H

#include "oamr/zd_app.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_drive_zd_cmd_vel(const double twist[6]);
void app_drive_zd_tune(const double twist[6]);
void app_drive_zd_enc_cal(const float *data, uint32_t n);
void app_drive_zd_host_link(bool up);
void app_drive_zd_debug(oamr_zd_debug_t *debug);
void app_drive_zd_odom(oamr_zd_odom_t *odom);

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_ZD_H */

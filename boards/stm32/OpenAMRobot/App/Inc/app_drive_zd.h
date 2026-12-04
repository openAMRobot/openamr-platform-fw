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
/* Separate readiness fields (also in oamr_zd_debug_t.ready). */
void app_drive_zd_readiness(oamr_zd_readiness_t *ready);

/* RAM block read by a debugger or Renode by symbol (app_zd_readiness). */
#define APP_ZD_READINESS_MAGIC 0x5A445244U /* "ZDRD" */
typedef struct
{
  uint32_t magic;
  uint32_t init_status;          /* oamr_status_t of oamr_zd_app_init (1 = OK) */
  uint32_t app_init_ok;
  uint32_t encoder_source;       /* oamr_zd_enc_source_t: 1 real, 2 fake */
  uint32_t encoder_source_ready;
  uint32_t encoders_ready;
  uint32_t observation_fresh[2];
  uint32_t observation_age_ms[2]; /* 0xFFFFFFFF: never sampled */
  uint32_t encoder_suspect[2];   /* OAMR_ZD_SUSPECT_* */
  uint32_t output_state;         /* oamr_zd_output_state_t: 0 NOT_READY, 1 READY, 2 UNCERTAIN */
  uint32_t output_real;          /* 0: no-output adapter */
  uint32_t outputs_enabled;
  uint32_t permit_present;
  uint32_t permit_granted;
} app_zd_readiness_block_t;

extern volatile app_zd_readiness_block_t app_zd_readiness;

#ifdef __cplusplus
}
#endif

#endif /* APP_DRIVE_ZD_H */

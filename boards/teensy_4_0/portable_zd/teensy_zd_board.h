/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_BOARD_H
#define TEENSY_ZD_BOARD_H

#include "oamr/zd_session.h"
#include "teensy_zd_i2c_guard.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    oamr_zd_app_t app;
    oamr_drive_safety_hooks_t hooks;
    oamr_zd_output_provider_t provider;
    uint32_t boot_disabled;
    uint32_t fault_vectors_ok; /* every fatal vector carries the motor kill (T1) */
    uint32_t publish_errors;
    uint64_t odom_taken_us; /* stamp of the last odometry sample handed out */
    /* Only these small scalars are shared with the 1 ms safety ISR. */
    volatile uint64_t safety_now_us;
    volatile uint64_t safety_cmd_us;
    volatile uint64_t safety_host_us;
    volatile uint64_t safety_tick_us;
    volatile uint32_t safety_cutoffs;
    volatile uint32_t safety_cutoff_mask;
    volatile uint32_t safety_hw_last; /* free-running counter at the last callback */
    volatile uint32_t safety_hw_rem;  /* sub-microsecond counter remainder */
    volatile uint32_t safety_max_gap_us;
    volatile uint32_t safety_events;    /* deadline/clock violations seen, latched or not */
    volatile uint32_t safety_seen_mask; /* causes seen while already latched */
    volatile uint8_t safety_running;
    volatile uint8_t safety_isr_latched;
    uint8_t safety_main_latched;
#ifdef OAMR_TEENSY_HOST_TEST
    /* Test-only event hook: production leaves it NULL and adds no behavior. */
    void (*safety_rearm_hook)(void *ctx);
    void *safety_rearm_hook_ctx;
#endif
} teensy_zd_board_t;

extern teensy_zd_board_t teensy_zd;
/* Every I2Cdev::readBytes of the image (linked wrapper, T7). */
extern oamr_i2c_stats_t teensy_zd_i2c;

/* First call in setup(), before any other initialisation: configures the
 * six motor pins inactive and installs the fault-context motor kill. Also
 * called by teensy_zd_board_setup(); repeating it is harmless. */
void teensy_zd_board_safe_start(void);

/* Call before IMU, micro-ROS or other potentially blocking initialisation.
 * Constructs the real PWM/GPIO adapter and confirms both wheels disabled. */
void teensy_zd_board_setup(void);

/* Normal 50 Hz control call from the main loop. An independent 1 ms PIT ISR
 * cuts physical outputs if this loop, a command or the host misses its deadline. */
void teensy_zd_board_tick(void);

bool teensy_zd_cmd_vel(const double twist[6]);
void teensy_zd_tune(const double twist[6]);
void teensy_zd_enc_cal(const float *data, uint32_t count);
void teensy_zd_set_enabled(bool enable);
void teensy_zd_host_link(bool up);
void teensy_zd_host_activity(void);

bool teensy_zd_outputs_enabled(void);
uint32_t teensy_zd_inhibit(void);
void teensy_zd_debug(oamr_zd_debug_t *debug);
void teensy_zd_odom(oamr_zd_odom_t *odom);
/* True once per new valid odometry sample no older than two control periods;
 * *age_us is its age on the board clock. Otherwise odom is marked invalid with
 * zero velocity and must not be published (no restamping of cached poses). */
bool teensy_zd_odom_take(oamr_zd_odom_t *odom, uint64_t *age_us);

#ifdef __cplusplus
}
#endif

#endif

/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_IMU_HEALTH_H
#define TEENSY_ZD_IMU_HEALTH_H
/* Stuck/stale IMU detection (bench 17 Dec, finding 9: the MPU6500 froze,
 * /imu/data_raw kept a constant 2.278 rad/s yaw rate with zero spread and the
 * EKF turned the odometry ~14 deg/s). A sample is withheld (not published)
 * when its I2C reads were short/failed or slow, and while the sensor is
 * stuck: OAMR_IMU_STUCK_SAMPLES consecutive samples identical in all six
 * axes. A live MPU6500 never repeats its accelerometer words exactly that
 * long (LSB noise), and the gyro deadband zeroes only the gyro at rest.
 * A stuck sensor or OAMR_IMU_FAIL_LIMIT bad reads in a row request a bounded
 * recovery (Wire re-init and sensor restart, no recalibration): at most one
 * attempt per OAMR_IMU_RECOVERY_PERIOD_MS and OAMR_IMU_RECOVERY_MAX in total.
 * Publication resumes with the first sample that differs. Host-testable. */
#include <stdbool.h>
#include <stdint.h>

#define OAMR_IMU_STUCK_SAMPLES 25u /* 0.5 s at 50 Hz */
#define OAMR_IMU_FAIL_LIMIT 5u
#define OAMR_IMU_RECOVERY_PERIOD_MS 2000u
#define OAMR_IMU_RECOVERY_MAX 5u

typedef struct {
    double last[6];
    bool have_last;
    uint32_t same;       /* consecutive samples equal to the previous one */
    uint32_t bad_streak; /* consecutive short/failed/slow reads */
    bool stuck;
    uint32_t stuck_events;
    uint32_t withheld;
    uint32_t published;
    uint32_t recoveries;
    uint32_t recoveries_ok;
    uint32_t last_recovery_ms;
} oamr_imu_health_t;

#ifdef __cplusplus
extern "C" {
#endif

/* One read attempt. v = gyro x,y,z then accel x,y,z as published. Returns
 * true when this sample may be published. */
static inline bool oamr_imu_health_sample(oamr_imu_health_t *h, const double v[6], bool read_ok)
{
    unsigned i;
    bool equal = h->have_last;
    if (!read_ok) {
        ++h->bad_streak;
        ++h->withheld;
        return false;
    }
    h->bad_streak = 0u;
    for (i = 0u; i < 6u && equal; ++i) {
        if (v[i] != h->last[i]) equal = false;
    }
    for (i = 0u; i < 6u; ++i) h->last[i] = v[i];
    h->have_last = true;
    if (equal) {
        ++h->same;
        if (!h->stuck && h->same + 1u >= OAMR_IMU_STUCK_SAMPLES) {
            h->stuck = true;
            ++h->stuck_events;
        }
    } else {
        h->same = 0u;
        h->stuck = false;
    }
    if (h->stuck) {
        ++h->withheld;
        return false;
    }
    ++h->published;
    return true;
}

static inline bool oamr_imu_health_fault(const oamr_imu_health_t *h)
{
    return h->stuck || h->bad_streak >= OAMR_IMU_FAIL_LIMIT;
}

static inline bool oamr_imu_recovery_due(const oamr_imu_health_t *h, uint32_t now_ms)
{
    return oamr_imu_health_fault(h) && h->recoveries < OAMR_IMU_RECOVERY_MAX &&
           (h->recoveries == 0u ||
            (uint32_t)(now_ms - h->last_recovery_ms) >= OAMR_IMU_RECOVERY_PERIOD_MS);
}

/* After an attempt: the stuck flag stays until a differing sample arrives. */
static inline void oamr_imu_recovery_done(oamr_imu_health_t *h, uint32_t now_ms, bool ok)
{
    ++h->recoveries;
    if (ok) ++h->recoveries_ok;
    h->last_recovery_ms = now_ms;
    h->bad_streak = 0u;
}

#ifdef __cplusplus
}
#endif

#endif

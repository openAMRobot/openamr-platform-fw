/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_IMU_HEALTH_H
#define TEENSY_ZD_IMU_HEALTH_H
/* IMU sample validity (bench 17 Dec finding 9 and Astra fix3 review: the
 * MPU6500 yaw rate stuck at 2.278 rad/s while other axes still moved; the EKF
 * fused it and odometry turned ~14 deg/s). Host-testable; used by the sketch.
 *
 * A sample is published only if ALL of these hold:
 *  - every I2C read behind it returned its full length and took <= 2 ms;
 *  - the boot gyro calibration was accepted (oamr_imu_cal_accept);
 *  - the first OAMR_IMU_WARMUP samples after boot or a sensor restart are over;
 *  - no axis is stale. Per axis, independently:
 *      gyro: a NON-ZERO processed value repeated exactly OAMR_IMU_GYRO_REPEAT
 *            times in a row. The driver deadband sets |w| < 0.01 rad/s to
 *            exactly 0, so a repeated 0 is legitimate rest and is not counted.
 *            A live MPU6500 gyro has a noise of several LSB (1 LSB = 1/131
 *            deg/s at +-250 deg/s), so three identical non-zero words in a row
 *            are rare (order 1e-3 per sample) and cost one short gap.
 *      accel: any value repeated OAMR_IMU_ACCEL_REPEAT times in a row (accel
 *            noise is tens of LSB at 16384 LSB/g, also at rest).
 *    A stale axis is released only after OAMR_IMU_RELEASE consecutive
 *    samples on that axis that are not such a repeat (a changing value, or
 *    a gyro deadband zero);
 *  - every gyro axis is within +-OAMR_IMU_GYRO_MAX_RAD_S (below the +-250
 *    deg/s = 4.36 rad/s full scale: a saturated or out-of-range word is not
 *    a measurement).
 * Withheld samples are not published at all (no zero, no cached copy), so
 * the EKF cannot fuse them; the published message reports orientation as
 * unavailable (REP 145: orientation_covariance[0] = -1).
 *
 * A stale axis or OAMR_IMU_FAIL_LIMIT bad reads in a row request a bounded
 * sensor restart (Wire re-init, sensor init, calibration kept): at most one
 * per OAMR_IMU_RECOVERY_PERIOD_MS and OAMR_IMU_RECOVERY_MAX per boot. */
#include <stdbool.h>
#include <stdint.h>

#define OAMR_IMU_GYRO_REPEAT 3u
#define OAMR_IMU_ACCEL_REPEAT 10u
#define OAMR_IMU_RELEASE 5u
#define OAMR_IMU_WARMUP 2u
#define OAMR_IMU_GYRO_MAX_RAD_S 4.3
#define OAMR_IMU_FAIL_LIMIT 5u
#define OAMR_IMU_RECOVERY_PERIOD_MS 2000u
#define OAMR_IMU_RECOVERY_MAX 5u
/* Calibration acceptance: |bias| within the MPU6500 zero-rate offset range
 * with margin (+-5 deg/s typ. spec = 0.087 rad/s), and two consecutive
 * 40-sample calibrations agreeing within 0.01 rad/s per axis (the deadband):
 * motion or a stuck sensor during calibration shows as disagreement. */
#define OAMR_IMU_BIAS_MAX_RAD_S 0.15
#define OAMR_IMU_BIAS_AGREE_RAD_S 0.01
/* Slow-read backoff (T3): no read for this long after a read over 2 ms. */
#define OAMR_IMU_BACKOFF_MS 1000u

enum {
    OAMR_IMU_WITHHELD_READ = 1u << 0,   /* short/failed/slow read */
    OAMR_IMU_WITHHELD_CAL = 1u << 1,    /* calibration not accepted */
    OAMR_IMU_WITHHELD_WARMUP = 1u << 2,
    OAMR_IMU_WITHHELD_STALE = 1u << 3,  /* at least one axis stale */
    OAMR_IMU_WITHHELD_RANGE = 1u << 4,  /* gyro out of range */
};

typedef struct {
    double last[6];
    uint32_t repeat[6];  /* consecutive exact repeats (gyro: non-zero only) */
    uint32_t changing[6]; /* consecutive changes while stale */
    bool stale[6];
    bool have_last;
    bool cal_ok;
    uint32_t warmup;     /* samples still to withhold */
    uint32_t bad_streak; /* consecutive bad reads */
    uint32_t last_reason; /* OAMR_IMU_WITHHELD_* of the last sample, 0 = published */
    uint32_t stale_events;
    uint32_t stale_axes;  /* bit i: axis i stale now (gyro x,y,z, accel x,y,z) */
    uint32_t withheld;
    uint32_t eligible;    /* samples that passed (not a delivery count) */
    uint32_t recoveries;
    uint32_t recoveries_ok;
    uint32_t last_recovery_ms;
} oamr_imu_health_t;

typedef struct {
    bool active;
    uint32_t since_ms;
} oamr_imu_backoff_t;

#ifdef __cplusplus
extern "C" {
#endif

static inline double oamr_imu_abs(double v) { return v < 0.0 ? -v : v; }

static inline void oamr_imu_health_init(oamr_imu_health_t *h, bool cal_ok)
{
    unsigned i;
    for (i = 0u; i < 6u; ++i) {
        h->last[i] = 0.0;
        h->repeat[i] = 0u;
        h->changing[i] = 0u;
        h->stale[i] = false;
    }
    h->have_last = false;
    h->cal_ok = cal_ok;
    h->warmup = OAMR_IMU_WARMUP;
    h->bad_streak = 0u;
    h->last_reason = 0u;
    h->stale_events = 0u;
    h->stale_axes = 0u;
    h->withheld = 0u;
    h->eligible = 0u;
    h->recoveries = 0u;
    h->recoveries_ok = 0u;
    h->last_recovery_ms = 0u;
}

/* Two consecutive calibrations b1, b2 (rad/s, x y z) and the short I2C reads
 * seen while taking them. */
static inline bool oamr_imu_cal_accept(const double b1[3], const double b2[3],
                                       uint32_t short_reads)
{
    unsigned i;
    if (short_reads != 0u) return false;
    for (i = 0u; i < 3u; ++i) {
        if (!(oamr_imu_abs(b1[i]) <= OAMR_IMU_BIAS_MAX_RAD_S) ||
            !(oamr_imu_abs(b2[i]) <= OAMR_IMU_BIAS_MAX_RAD_S) ||
            !(oamr_imu_abs(b1[i] - b2[i]) <= OAMR_IMU_BIAS_AGREE_RAD_S)) {
            return false;
        }
    }
    return true;
}

/* One read attempt. v = gyro x,y,z (rad/s) then accel x,y,z (m/s^2) as the
 * driver returns them. Returns true when this sample may be published. */
static inline bool oamr_imu_health_sample(oamr_imu_health_t *h, const double v[6], bool read_ok)
{
    unsigned i;
    uint32_t reason = 0u;
    uint32_t axes = 0u;
    if (!read_ok) {
        ++h->bad_streak;
        ++h->withheld;
        h->last_reason = OAMR_IMU_WITHHELD_READ;
        return false;
    }
    h->bad_streak = 0u;
    for (i = 0u; i < 6u; ++i) {
        const bool same = h->have_last && v[i] == h->last[i];
        const bool counts = same && (i >= 3u || v[i] != 0.0);
        h->repeat[i] = counts ? h->repeat[i] + 1u : 0u;
        if (!h->stale[i]) {
            const uint32_t limit = i < 3u ? OAMR_IMU_GYRO_REPEAT : OAMR_IMU_ACCEL_REPEAT;
            if (h->repeat[i] + 1u >= limit) {
                h->stale[i] = true;
                h->changing[i] = 0u;
                ++h->stale_events;
            }
        } else if (counts) {
            /* Only a repeat that could start a fault resets the release: a
             * repeated deadband zero is rest (fix3.2 item 4), so a false trip
             * is released once the axis is back at rest. */
            h->changing[i] = 0u;
        } else if (++h->changing[i] >= OAMR_IMU_RELEASE) {
            h->stale[i] = false;
        }
        if (h->stale[i]) axes |= 1u << i;
        h->last[i] = v[i];
    }
    h->have_last = true;
    h->stale_axes = axes;
    if (!h->cal_ok) reason |= OAMR_IMU_WITHHELD_CAL;
    if (h->warmup != 0u) {
        --h->warmup;
        reason |= OAMR_IMU_WITHHELD_WARMUP;
    }
    if (axes != 0u) reason |= OAMR_IMU_WITHHELD_STALE;
    for (i = 0u; i < 3u; ++i) {
        if (!(oamr_imu_abs(v[i]) <= OAMR_IMU_GYRO_MAX_RAD_S)) reason |= OAMR_IMU_WITHHELD_RANGE;
    }
    h->last_reason = reason;
    if (reason != 0u) {
        ++h->withheld;
        return false;
    }
    ++h->eligible;
    return true;
}

static inline bool oamr_imu_health_fault(const oamr_imu_health_t *h)
{
    return h->stale_axes != 0u || h->bad_streak >= OAMR_IMU_FAIL_LIMIT;
}

static inline bool oamr_imu_recovery_due(const oamr_imu_health_t *h, uint32_t now_ms)
{
    return oamr_imu_health_fault(h) && h->recoveries < OAMR_IMU_RECOVERY_MAX &&
           (h->recoveries == 0u ||
            (uint32_t)(now_ms - h->last_recovery_ms) >= OAMR_IMU_RECOVERY_PERIOD_MS);
}

/* After an attempt: stale axes stay stale until they change again, and the
 * restarted sensor gets a fresh warm-up. */
static inline void oamr_imu_recovery_done(oamr_imu_health_t *h, uint32_t now_ms, bool ok)
{
    ++h->recoveries;
    if (ok) ++h->recoveries_ok;
    h->last_recovery_ms = now_ms;
    h->bad_streak = 0u;
    h->warmup = OAMR_IMU_WARMUP;
}

/* Slow-read backoff with an explicit active flag and unsigned elapsed time:
 * correct across the 2^31 and 2^32 millis() boundaries (item 3). */
static inline void oamr_imu_backoff_start(oamr_imu_backoff_t *b, uint32_t now_ms)
{
    b->active = true;
    b->since_ms = now_ms;
}

static inline bool oamr_imu_backoff_blocks(oamr_imu_backoff_t *b, uint32_t now_ms)
{
    if (b->active && (uint32_t)(now_ms - b->since_ms) >= OAMR_IMU_BACKOFF_MS) b->active = false;
    return b->active;
}

#ifdef __cplusplus
}
#endif

#endif

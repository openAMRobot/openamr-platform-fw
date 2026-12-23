/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_I2C_GUARD_H
#define TEENSY_ZD_I2C_GUARD_H
/* I2C transaction accounting for the IMU (T7). The pinned MPU9250 driver
 * decodes its buffer whatever I2Cdev::readBytes returned. The board links a
 * wrapper around that function (-Wl,--wrap, see build.sh) which records every
 * short or failed read here; the sketch publishes an IMU sample only if no
 * short read happened while it was taken. Host-testable. */
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t reads;
    uint32_t short_reads; /* returned count != requested length (incl. -1) */
} oamr_i2c_stats_t;

#ifdef __cplusplus
extern "C" {
#endif

static inline int8_t oamr_i2c_note(oamr_i2c_stats_t *s, int8_t got, uint8_t want)
{
    ++s->reads;
    if ((int)got != (int)want) ++s->short_reads;
    return got;
}

static inline uint32_t oamr_i2c_mark(const oamr_i2c_stats_t *s)
{
    return s->short_reads;
}

/* True when every read since mark returned its full length. */
static inline bool oamr_i2c_clean_since(const oamr_i2c_stats_t *s, uint32_t mark)
{
    return s->short_reads == mark;
}

#ifdef __cplusplus
}
#endif

#endif

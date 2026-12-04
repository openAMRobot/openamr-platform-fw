/* SPDX-License-Identifier: MIT */
#ifndef OAMR_UROS_TIME_H
#define OAMR_UROS_TIME_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint64_t valid_since_us;
    uint64_t epoch_offset_us;
} oamr_uros_time_t;

static inline bool oamr_uros_time_sync(oamr_uros_time_t *clock, uint64_t monotonic_us,
                                      uint64_t epoch_us)
{
    if (monotonic_us == 0u || epoch_us <= monotonic_us ||
        epoch_us / 1000000u > INT32_MAX) {
        return false;
    }
    if (clock->valid_since_us == 0u) {
        clock->valid_since_us = monotonic_us;
    }
    clock->epoch_offset_us = epoch_us - monotonic_us;
    return true;
}

static inline bool oamr_uros_time_stamp(const oamr_uros_time_t *clock, uint64_t captured_us,
                                       uint64_t now_us, uint64_t *epoch_us)
{
    const uint64_t max_epoch_us = ((uint64_t)INT32_MAX + 1u) * 1000000u - 1u;
    if (clock->valid_since_us == 0u || captured_us < clock->valid_since_us ||
        captured_us > now_us || captured_us > max_epoch_us - clock->epoch_offset_us) {
        return false;
    }
    *epoch_us = captured_us + clock->epoch_offset_us;
    return true;
}

static inline bool oamr_uros_time_sample(const oamr_uros_time_t *clock, bool valid,
                                        uint64_t captured_us, uint64_t now_us,
                                        uint64_t *last_us, uint64_t *epoch_us)
{
    if (!valid || captured_us <= *last_us ||
        !oamr_uros_time_stamp(clock, captured_us, now_us, epoch_us)) {
        return false;
    }
    *last_us = captured_us;
    return true;
}

#endif

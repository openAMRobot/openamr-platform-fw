/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZD_SESSION_TYPES_H
#define OAMR_ZD_SESSION_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* C linkage on the function-pointer types is required when a C++ caller
 * supplies its board callbacks through these structures. */
typedef bool (*oamr_zd_read_counter_fn)(void *ctx, uint8_t wheel, uint32_t *raw);

typedef enum {
    OAMR_ZD_DIR_NONE = 0,
    OAMR_ZD_DIR_FWD = 1,
    OAMR_ZD_DIR_REV = 2
} oamr_zd_dir_t;

typedef enum {
    OAMR_ZD_EVT_BOOT = 1,
    OAMR_ZD_EVT_APPLY = 2,
    OAMR_ZD_EVT_DISABLE = 3,
    OAMR_ZD_EVT_HOST_UP = 4,
    OAMR_ZD_EVT_HOST_DOWN = 5,
    OAMR_ZD_EVT_CMD_REJECTED = 6,
    OAMR_ZD_EVT_CMD_STALE = 7
} oamr_zd_event_t;

typedef struct {
    bool (*apply)(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare, uint32_t period,
                  uint64_t now_us);
    bool (*disable_all)(void *ctx, uint64_t now_us);
    void (*note)(void *ctx, oamr_zd_event_t event, uint32_t detail, uint64_t now_us);
    void *ctx;
} oamr_zd_output_ops_t;

#ifdef __cplusplus
}
#endif

#endif

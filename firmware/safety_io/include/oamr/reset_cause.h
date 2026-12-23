/* SPDX-License-Identifier: MIT */
#ifndef OAMR_RESET_CAUSE_H
#define OAMR_RESET_CAUSE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Why the controller started. The board supplies two operations: read (and
 * clear) the hardware reset flags, and decode them into one cause. The record
 * is captured once per boot, before anything else can clear the flags.
 */
typedef enum {
    OAMR_RESET_UNKNOWN = 0,
    OAMR_RESET_POWER_ON = 1,
    OAMR_RESET_BROWN_OUT = 2,
    OAMR_RESET_PIN = 3,
    OAMR_RESET_WATCHDOG = 4,
    OAMR_RESET_WINDOW_WATCHDOG = 5,
    OAMR_RESET_SOFTWARE = 6,
    OAMR_RESET_LOW_POWER = 7
} oamr_reset_cause_t;

typedef struct {
    /* Return the raw hardware flags and clear them so the next reset is not mixed in. */
    uint32_t (*read_and_clear)(void *ctx);
    /* Pure: raw flags to one cause. */
    oamr_reset_cause_t (*decode)(uint32_t raw_flags);
    void *ctx;
} oamr_reset_source_t;

typedef struct {
    oamr_reset_cause_t cause;
    uint32_t raw_flags;
    bool valid;
} oamr_reset_record_t;

/*
 * Reads the source once and stores the result. Returns false (and leaves the
 * record unchanged, without reading the source) if the record is already
 * valid or an argument is NULL. A zero-initialised record is not valid.
 */
bool oamr_reset_record_capture(oamr_reset_record_t *record, const oamr_reset_source_t *source);

const char *oamr_reset_cause_name(oamr_reset_cause_t cause);

/* Resets that mean the firmware or supply did not choose to restart. */
bool oamr_reset_cause_is_unplanned(oamr_reset_cause_t cause);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_RESET_CAUSE_H */

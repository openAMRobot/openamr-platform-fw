/* SPDX-License-Identifier: MIT */
#ifndef OAMR_MOTION_INTERLOCK_H
#define OAMR_MOTION_INTERLOCK_H
/*
 * The base motion interlock: wheel commands are rejected unless FRESH, current-session ArmStatus says that both arms are STOWED and idle
 * (not moving, no trajectory, jog or stopping, controllers healthy). Missing or stale ArmStatus is a denial. LANE H: needs two human
 * approvals, one of them Evans.
 *
 * It uses the arm evidence that the lift permit producer holds (oamr_base_permit_arm_reason: one source, one freshness limit, one set of
 * rules for the interlock and for the permit), and nothing else: it does not look at the wheels, the link or the base fault, and it does
 * not touch the permit. It is a check, called when a wheel command is about to be passed on; it has no memory of earlier commands and
 * never restores or replays one.
 *
 * BENCH PROFILE "no arms fitted" (Stage 1, arms unplugged): when bench_no_arms is set the ArmStatus check of THIS interlock is skipped,
 * and only this one. The lift permit is not changed by it: with no ArmStatus the permit stays denied with ARM_STATUS_MISSING, and with
 * ArmStatus it is judged as always. The build refuses the profile in a deploy build (Config/oamr_lift_config.h, CMake). Every skipped
 * check is counted, so the bench profile is visible in the status (board_lift_record) and not only at boot.
 *
 * The E-stop is hardwired (PNOZ s3 and two AF26, Architecture E) and never depends on this code.
 *
 * Pure C11, no HAL, no clock calls.
 */
#include "oamr/base_permit.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_INTERLOCK_ALLOW = 0,                /* fresh ArmStatus: both arms STOWED and idle */
    OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS = 1,  /* the bench profile skipped the ArmStatus check */
    OAMR_INTERLOCK_DENY_NOT_CONFIGURED = 2,
    OAMR_INTERLOCK_DENY_ARM_STATUS_MISSING = 3,
    OAMR_INTERLOCK_DENY_ARM_STATUS_STALE = 4,
    OAMR_INTERLOCK_DENY_ARM_POSE_UNSAFE = 5,
    OAMR_INTERLOCK_DENY_ARM_MOTION_ACTIVE = 6,
    OAMR_INTERLOCK_DENY_ARM_CONTROLLER_FAULT = 7,
    OAMR_INTERLOCK_DECISION_COUNT = 8
} oamr_interlock_decision_t;

typedef struct {
    bool bench_no_arms;
    oamr_interlock_decision_t last;
    uint32_t checks;
    uint32_t allowed;        /* ALLOW and ALLOW_BENCH_NO_ARMS */
    uint32_t denied;
    uint32_t bench_skips;    /* checks that were allowed only because the bench profile skipped the ArmStatus check */
    uint32_t by_decision[OAMR_INTERLOCK_DECISION_COUNT];
} oamr_motion_interlock_t;

void oamr_motion_interlock_init(oamr_motion_interlock_t *il, bool bench_no_arms);

/* The decision alone, no counters: for status reports. */
oamr_interlock_decision_t oamr_motion_interlock_peek(const oamr_motion_interlock_t *il, const oamr_base_permit_t *evidence, uint64_t now_us);

/* One check at now_us against the arm evidence of the permit producer. A pure decision plus counters. */
oamr_interlock_decision_t oamr_motion_interlock_check(oamr_motion_interlock_t *il, const oamr_base_permit_t *evidence, uint64_t now_us);

static inline bool oamr_interlock_allows(oamr_interlock_decision_t d)
{
    return d == OAMR_INTERLOCK_ALLOW || d == OAMR_INTERLOCK_ALLOW_BENCH_NO_ARMS;
}

const char *oamr_interlock_decision_name(oamr_interlock_decision_t d);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_MOTION_INTERLOCK_H */

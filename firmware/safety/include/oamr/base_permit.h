/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_PERMIT_H
#define OAMR_BASE_PERMIT_H
/*
 * Base-side lift permit producer (platform-fw #20, rev 5 5.5, #50 permit_base).
 *
 * LANE H. Needs two human approvals, one of them Evans; not to be flashed before approval.
 *
 * The base controller asserts the CTL-017 lift permit only while it holds fresh, current-session evidence that the base is stopped,
 * both arms and the bimanual pose are STOWED, not moving and not faulted, no base fault, and the CTL-017 link is up. Every unknown
 * denies: missing parameters (NOT_CONFIGURED), wrong session, invalid, duplicate or out-of-order ArmStatus drops the sample. A permit that
 * goes from true to false raises stop_request for that tick.
 *
 * "The base is stopped" is NOT decided here. There is ONE base_stopped rule in the firmware (firmware/base_status, oamr_base_stopped_t,
 * board_base_stopped(): both wheels below one setting for one hold time, from valid drive feedback; Evans, 18 Dec, decision 5), and the board
 * hands its result in as a stop evidence (oamr_base_permit_base_stop). This module has no wheel speed, no limit and no hold time of its own.
 *
 * Port of BasePermitModel in tools/spec/model.py (platform-fw #84, branch night-shift/fw3-safety-base-2026-12-03, blob of
 * firmware/safety/src/base_permit.c): the reasons and the rejection strings are those of the model. What differs from #84:
 *   - POSES: the approved_poses mask (CONFLICT C8) is gone. Only STOWED is a permitted pose (Alex, 12 Dec, OD-6). CARRY stays a pose
 *     CLASS that the evidence can carry, and it is never permitted; CARRY is future work.
 *   - THE STOP CRITERIA (the v / w limits, the hold time, the wheel sources with their sessions and freshness) are not in this module. The
 *     model of #84 computes them from wheel samples; the vector driver (tests/host/safety/permit_vector_driver.c) carries that computation
 *     in its own harness (tests/host/safety/wheel_stop_harness.h) and hands the result to this module as the stop evidence, so the vectors
 *     of #84 still run unchanged against the code that is in the firmware, and no second base_stopped rule is in the firmware.
 *   - base_stopped is kept (the stop evidence says stopped), so that the record and /base/aux_status can show it.
 *   - oamr_base_permit_arm_reason() exposes the arm part of the evaluation to the motion interlock.
 *
 * Pure C11, no HAL, no clock calls. Times are microseconds of a monotonic clock passed in.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A pose class as the evidence carries it. Only STOWED is permitted (OD-6). */
typedef enum {
    OAMR_POSE_UNKNOWN = 0,
    OAMR_POSE_STOWED,
    OAMR_POSE_CARRY,
    OAMR_POSE_OTHER,
    OAMR_POSE_COUNT
} oamr_pose_t;

typedef enum {
    OAMR_PERMIT_OK = 0,
    OAMR_PERMIT_BOOT,
    OAMR_PERMIT_NOT_CONFIGURED,
    OAMR_PERMIT_BASE_FEEDBACK_INVALID,
    OAMR_PERMIT_BASE_MOVING,
    OAMR_PERMIT_BASE_STOP_NOT_QUALIFIED,
    OAMR_PERMIT_ARM_STATUS_MISSING,
    OAMR_PERMIT_ARM_STATUS_STALE,
    OAMR_PERMIT_ARM_CONTROLLER_FAULT,
    OAMR_PERMIT_ARM_MOTION_ACTIVE,
    OAMR_PERMIT_ARM_POSE_UNSAFE,
    OAMR_PERMIT_BASE_FAULT,
    OAMR_PERMIT_CTL017_LINK_LOST,
    OAMR_PERMIT_REASON_COUNT
} oamr_permit_reason_t;

typedef enum {
    OAMR_REJ_WRONG_SESSION = 0,
    OAMR_REJ_INVALID,
    OAMR_REJ_DUPLICATE,
    OAMR_REJ_OUT_OF_ORDER
} oamr_reject_t;

/* The evidence sources this module accepts (sessions, sequences). The wheels are not one: see above. */
typedef enum { OAMR_SRC_ARMS = 0, OAMR_SRC_COUNT } oamr_permit_src_t;

/*
 * What the base stop rule says, once per pass (the board maps board_base_stopped() and its feedback validity to it):
 *   UNKNOWN        no evidence yet, or the wheel feedback is not valid or not fresh: unknown is never stopped (BASE_FEEDBACK_INVALID)
 *   MOVING         valid feedback, a wheel is not below the limit now (BASE_MOVING)
 *   NOT_QUALIFIED  valid feedback, both wheels below the limit now, the hold time is not complete (BASE_STOP_NOT_QUALIFIED)
 *   STOPPED        the shared rule says stopped
 */
typedef enum {
    OAMR_STOP_EVIDENCE_UNKNOWN = 0,
    OAMR_STOP_EVIDENCE_MOVING,
    OAMR_STOP_EVIDENCE_NOT_QUALIFIED,
    OAMR_STOP_EVIDENCE_STOPPED
} oamr_base_stop_evidence_t;

/* Parameters. configured = false keeps the permit false with NOT_CONFIGURED (default: no value is ruled). */
typedef struct {
    bool configured;
    uint32_t arm_stale_us; /* TODO(Evans) with the manipulation owners */
} oamr_base_permit_cfg_t;

typedef struct {
    oamr_pose_t pose;
    bool moving;
    bool fault;
} oamr_arm_status_t;

typedef struct {
    uint32_t session; /* 0: none established */
    bool has_seq;
    uint32_t last_seq;
    bool has_sample;
    uint64_t rx_us;
    oamr_arm_status_t left, right;
    oamr_pose_t bimanual;
} oamr_permit_source_t;

#define OAMR_PERMIT_MAX_REJECTIONS 8u

typedef struct {
    oamr_base_permit_cfg_t cfg;
    oamr_permit_source_t src[OAMR_SRC_COUNT];
    oamr_base_stop_evidence_t stop;
    bool permit;
    bool base_stopped; /* the stop evidence says STOPPED (configured; independent of the arms and the link) */
    bool base_fault;
    bool ctl_link_ok;
    oamr_permit_reason_t reason;
    bool stop_request;
    uint8_t rej_n;
    uint8_t rej_src[OAMR_PERMIT_MAX_REJECTIONS];
    uint8_t rej_why[OAMR_PERMIT_MAX_REJECTIONS];
} oamr_base_permit_t;

void oamr_base_permit_init(oamr_base_permit_t *p, const oamr_base_permit_cfg_t *cfg);
/* Base controller reboot: all evidence and sessions forgotten, permit false. */
void oamr_base_permit_boot(oamr_base_permit_t *p);
/* Start of a tick: clears the rejection list. */
void oamr_base_permit_begin(oamr_base_permit_t *p);
void oamr_base_permit_source_session(oamr_base_permit_t *p, oamr_permit_src_t src, uint32_t session);
/* The stop evidence of this tick. It stays until the next call: the caller gives it once per pass. */
void oamr_base_permit_base_stop(oamr_base_permit_t *p, oamr_base_stop_evidence_t evidence);
void oamr_base_permit_arms(oamr_base_permit_t *p, uint32_t session, uint32_t seq, bool valid, const oamr_arm_status_t *left,
                           const oamr_arm_status_t *right, oamr_pose_t bimanual, uint64_t now_us);
void oamr_base_permit_base_fault(oamr_base_permit_t *p, bool active);
void oamr_base_permit_ctl017_link(oamr_base_permit_t *p, bool ok);
/* End of a tick: recompute permit, reason, base_stopped and stop_request. */
void oamr_base_permit_evaluate(oamr_base_permit_t *p, uint64_t now_us);

/*
 * The arm part of the evaluation alone, for the motion interlock: OAMR_PERMIT_OK when fresh, current-session evidence says both arms
 * and the bimanual pose are STOWED, not moving and not faulted; otherwise the reason (ARM_STATUS_MISSING, ARM_STATUS_STALE,
 * ARM_CONTROLLER_FAULT, ARM_MOTION_ACTIVE, ARM_POSE_UNSAFE) or NOT_CONFIGURED (no arm freshness limit). It does not depend on the
 * wheels, the base fault or the link, and does not change the state.
 */
oamr_permit_reason_t oamr_base_permit_arm_reason(const oamr_base_permit_t *p, uint64_t now_us);

extern const char *const oamr_permit_reason_names[OAMR_PERMIT_REASON_COUNT];
extern const char *const oamr_reject_names[4];

#ifdef __cplusplus
}
#endif
#endif /* OAMR_BASE_PERMIT_H */

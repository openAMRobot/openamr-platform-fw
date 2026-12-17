/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_PERMIT_H
#define OAMR_BASE_PERMIT_H
/*
 * Base-side lift permit producer (platform-fw #20, rev 5 5.5, #50 permit_base).
 *
 * LANE H. Needs two human approvals, one of them Evans; not to be flashed before approval.
 *
 * The base controller asserts the CTL-017 lift permit only while it holds fresh, current-session evidence that the base is stopped
 * (both wheels, for the full hold time), both arms and the bimanual pose are STOWED, not moving and not faulted, no base fault, and
 * the CTL-017 link is up. Every unknown denies: missing parameters (NOT_CONFIGURED), wrong session, invalid, duplicate or
 * out-of-order evidence drop the sample of that source. A permit that goes from true to false raises stop_request for that tick.
 *
 * Port of BasePermitModel in tools/spec/model.py (platform-fw #84, branch night-shift/fw3-safety-base-2026-12-03, blob of
 * firmware/safety/src/base_permit.c): the reasons and the rejection strings are those of the model, so the vectors of
 * tests/spec/vectors replay unchanged. What differs from #84 (the only changes):
 *   - POSES: the approved_poses mask (CONFLICT C8) is gone. Only STOWED is a permitted pose (Alex, 12 Dec, OD-6). CARRY stays a pose
 *     CLASS that the evidence can carry, and it is never permitted; CARRY is future work.
 *   - STOP CRITERION: stop_wheel_max (a limit on each wheel's own speed, in the unit of the wheel samples) is added next to the
 *     v / w limits of the model. Each criterion that is configured (limit above 0) must hold; at least one must be configured. The
 *     board configures the per-wheel criterion only (E-01 rev 5: both wheels below 1 rpm for 500 ms); the vectors configure the v / w
 *     criterion only, so they run unchanged.
 *   - base_stopped is kept (stopped qualification complete, wheels fresh), so that /base/aux_status can publish it.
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

typedef enum { OAMR_SRC_LEFT = 0, OAMR_SRC_RIGHT, OAMR_SRC_ARMS, OAMR_SRC_COUNT } oamr_permit_src_t;

/* Parameters. configured = false keeps the permit false with NOT_CONFIGURED (default: no value is ruled). */
typedef struct {
    bool configured;
    float stop_v_max;        /* v criterion: |(vl + vr) / 2| below this, in the unit of the samples (vectors: m/s). 0 = criterion off */
    float stop_w_max;        /* w criterion: |(vr - vl) / track| below this (vectors: rad/s). 0 = off. With stop_v_max and track_m */
    float stop_wheel_max;    /* per-wheel criterion: |v| of each wheel below this, in the unit of the samples. 0 = off */
    uint32_t stop_hold_us;   /* the criteria must hold continuously this long (E-01 rev 5: 500 ms, provisional pending B5) */
    uint32_t wheel_stale_us; /* TODO(Evans) */
    uint32_t arm_stale_us;   /* TODO(Evans) with the manipulation owners */
    float track_m;           /* TODO(Evans) drivetrain geometry; needed only by the v / w criterion */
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
    float v; /* wheel: speed of the wheel, the unit of the configured limits */
    oamr_arm_status_t left, right;
    oamr_pose_t bimanual;
} oamr_permit_source_t;

#define OAMR_PERMIT_MAX_REJECTIONS 8u

typedef struct {
    oamr_base_permit_cfg_t cfg;
    oamr_permit_source_t src[OAMR_SRC_COUNT];
    bool permit;
    bool have_stopped_since;
    uint64_t stopped_since_us;
    bool base_stopped; /* wheels fresh, every configured criterion met for the whole hold time (independent of the arms and the link) */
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
void oamr_base_permit_wheel(oamr_base_permit_t *p, oamr_permit_src_t side, uint32_t session, uint32_t seq, bool valid, float v,
                            uint64_t now_us);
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

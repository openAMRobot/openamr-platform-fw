/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_PERMIT_H
#define OAMR_BASE_PERMIT_H
/*
 * Base-side lift permit producer (platform-fw #20, rev 5 5.5, #50 permit_base).
 *
 * LANE H DRAFT. Needs two human approvals, one of them Evans; not to be
 * flashed before approval.
 *
 * The base controller asserts the CTL-017 lift permit only while it holds
 * fresh, current-session evidence that the base is stopped (both wheels, for
 * the full hold time), both arms and the bimanual pose are in an approved
 * pose, not moving and not faulted, no base fault, and the CTL-017 link is up.
 * Every unknown denies: missing parameters (NOT_CONFIGURED), wrong session,
 * invalid, duplicate or out-of-order evidence drop the sample of that source.
 * A permit that goes from true to false raises stop_request for that tick.
 * Port of BasePermitModel in tools/spec/model.py; reasons and rejection
 * strings are identical so the #50 vectors replay unchanged.
 *
 * Pure C11, no HAL. Times are microseconds of a monotonic clock.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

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

typedef enum {
  OAMR_SRC_LEFT = 0,
  OAMR_SRC_RIGHT,
  OAMR_SRC_ARMS,
  OAMR_SRC_COUNT
} oamr_permit_src_t;

/* Ruling parameters (see docs/safety/base-safety-path.md). configured=false
 * keeps the permit false with NOT_CONFIGURED (default: no values are ruled). */
typedef struct {
  bool configured;
  float stop_v_max;        /* m/s, PROPOSED #20: 0.01 */
  float stop_w_max;        /* rad/s, PROPOSED #20: 0.02 */
  uint32_t stop_hold_us;   /* PROPOSED #20: 500000 */
  uint32_t wheel_stale_us; /* TODO(Evans) */
  uint32_t arm_stale_us;   /* TODO(Evans) with manipulation owners */
  float track_m;           /* TODO(Evans) drivetrain geometry */
  uint8_t approved_poses;  /* bit mask of oamr_pose_t, CONFLICT C8 */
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
  float v; /* wheel: m/s at the wheel */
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
  bool base_fault;
  bool ctl_link_ok;
  oamr_permit_reason_t reason;
  bool stop_request;
  uint8_t rej_n;
  uint8_t rej_src[OAMR_PERMIT_MAX_REJECTIONS];
  uint8_t rej_why[OAMR_PERMIT_MAX_REJECTIONS];
} oamr_base_permit_t;

void oamr_base_permit_init(oamr_base_permit_t *p,
                           const oamr_base_permit_cfg_t *cfg);
/* Base controller reboot: all evidence and sessions forgotten, permit false. */
void oamr_base_permit_boot(oamr_base_permit_t *p);
/* Start of a tick: clears the rejection list. */
void oamr_base_permit_begin(oamr_base_permit_t *p);
void oamr_base_permit_source_session(oamr_base_permit_t *p,
                                     oamr_permit_src_t src, uint32_t session);
void oamr_base_permit_wheel(oamr_base_permit_t *p, oamr_permit_src_t side,
                            uint32_t session, uint32_t seq, bool valid, float v,
                            uint64_t now_us);
void oamr_base_permit_arms(oamr_base_permit_t *p, uint32_t session,
                           uint32_t seq, bool valid,
                           const oamr_arm_status_t *left,
                           const oamr_arm_status_t *right, oamr_pose_t bimanual,
                           uint64_t now_us);
void oamr_base_permit_base_fault(oamr_base_permit_t *p, bool active);
void oamr_base_permit_ctl017_link(oamr_base_permit_t *p, bool ok);
/* End of a tick: recompute permit, reason and stop_request. */
void oamr_base_permit_evaluate(oamr_base_permit_t *p, uint64_t now_us);

extern const char *const oamr_permit_reason_names[OAMR_PERMIT_REASON_COUNT];
extern const char *const oamr_reject_names[4];

#ifdef __cplusplus
}
#endif
#endif /* OAMR_BASE_PERMIT_H */

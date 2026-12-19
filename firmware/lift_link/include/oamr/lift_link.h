/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_LINK_H
#define OAMR_LIFT_LINK_H
/*
 * The CTL-017 lift link of the base controller (FDCAN3, CANopen, 500 kbit/s): the base controller is the NMT master, the heartbeat
 * producer and the ONLY producer of the lift permit; CTL-017 (node 0x10) is the final local gate. LANE H: needs two human approvals,
 * one of them Evans; nothing is powered with it before approval.
 *
 * Contract: openamr-upperbody-fw docs/ctl017_permit_contract.md (blob 99ff07cb, last changed in commit 5352d52) and
 * docs/ctl017_object_dictionary.md (blob 362c3a45, last changed in commit aa8485d), both as on the branch
 * night-shift/fw9-lift-motion-fix2-2026-12-16 (head 5ad4996). This file does not redefine them; every number below names its source.
 *
 *   permit frame, base to CTL-017 (RPDO3 of node 0x10, COB-ID 0x410, 6 bytes; decision of 15 Dec, I8 Lift Permit design v0):
 *       byte 0     flag      u8   1 = permit, 0 = no permit (contract section 4.5: any other value is no permit; the producer sends 0 or 1)
 *       bytes 1-2  boot id   u16  the low 16 bits of the I8 boot_id, little endian (CANopen PDO data is little endian, as the OD says of
 *                                 TPDO1 in its section 3; the contract itself does not state the byte order: see docs/safety/h723-lift-permit.md)
 *       bytes 3-4  sequence  u16  +1 per frame transmitted by this boot, wrapping 65535 to 0; the first frame of a boot is 1
 *       byte 5     reason    u8   the table below (contract section 4.6)
 *   period 50 ms (setting; the contract leaves the period to the producer, section 4.4); CTL-017 treats the permit as stale after 200 ms
 *   (setting of CTL-017, 0x1402:05; the timeout of the CONSUMER, never merged with the period or with the heartbeat timeout).
 *
 *   NMT master (OD sections 1 and 2): the base controller sends NMT start (0x000: 0x01 0x10) when CTL-017's heartbeat says it is not
 *     operational (boot-up 0x00, pre-operational 0x7F, stopped 0x04), because the PDOs run in OPERATIONAL only. It sends nothing else
 *     on 0x000.
 *   heartbeat producer (OD section 2: CTL-017 consumes 0x701, exactly one byte, a valid NMT state): the boot-up message 0x00 once, then
 *     0x05 (operational) every period (setting; 100 ms is the proposal, TODO(Evans)). CTL-017's consumer time is 300 ms (D15).
 *   heartbeat consumer of 0x710 (OD section 2: the base controller watches the node, lost after 300 ms, D15).
 *   TPDO1 LiftStatus (0x190, 8 bytes, OD section 3): received and kept (state, flags, position, active stop, last_seq, cmd_result,
 *     status_counter). status_counter supervision, OD section 2 (D15): a gap of more than 3 frames is lost; the status is trusted again
 *     after 3 frames in sequence. TPDO2 (0x290) and EMCY (0x090) are counted and the EMCY code kept; no decision rests on them.
 *   NEVER SENT: RPDO1 LiftCommand (0x210) and RPDO2 AuxCommand (0x310). This module has no function that builds them: the base
 *     controller starts or restarts no lift motion, and restoring the permit replays nothing.
 *
 * The link is "alive" (oamr_lift_link_alive) when ALL hold: the heartbeat of node 0x10 is within its consumer timeout, the last
 * heartbeat said OPERATIONAL, and the TPDO1 status is in sequence and not older than the status timeout. The heartbeat consumer timeout,
 * the status timeout and the permit period (with CTL-017's permit stale time) are separate settings and are never merged.
 *
 * Pure C11, no HAL, no clock calls: time is passed in. Frames go out through the caller's send function (success = the controller
 * accepted the frame, as in firmware/canopen). ACCEPTANCE IS NOT DELIVERY (independent firmware audit, 19 Dec spot-check, finding H3): with the delivery-aware
 * transmit of the board (cfg.send_class and cfg.tx_status, oamr/lift_tx.h) a withdrawal is DELIVERED only when the controller reports the transmission of the
 * deny frame, and no later grant is sent before that is known.
 */
#include "oamr/base_permit.h"
#include "oamr/co_frame.h"
#include "oamr/co_hb_consumer.h"
#include "oamr/lift_tx.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_LIFT_PERMIT_LEN 6u
#define OAMR_LIFT_COB_NMT 0x000u
#define OAMR_LIFT_COB_EMCY_BASE 0x080u      /* + node: 0x090 for node 0x10 */
#define OAMR_LIFT_COB_TPDO1_BASE 0x180u     /* + node: 0x190 LiftStatus */
#define OAMR_LIFT_COB_TPDO2_BASE 0x280u     /* + node: 0x290 LiftStatus2 */
#define OAMR_LIFT_COB_HEARTBEAT_BASE 0x700u /* + node: 0x710 CTL-017, 0x701 the base controller */
#define OAMR_LIFT_NMT_STATE_OPERATIONAL 0x05u

/* The reason codes of the permit frame: I8 Lift Permit design v0 (Evans, 15 Dec 2026), contract section 4.6. CTL-017 copies the value
 * to 0x2104:02 and does not interpret it. */
typedef enum {
    OAMR_LIFT_REASON_NONE = 0,
    OAMR_LIFT_REASON_UNKNOWN = 1,
    OAMR_LIFT_REASON_BASE_MOVING = 2,
    OAMR_LIFT_REASON_BASE_FEEDBACK_INVALID = 3,
    OAMR_LIFT_REASON_ARM_STATUS_MISSING = 4,
    OAMR_LIFT_REASON_ARM_STATUS_STALE = 5,
    OAMR_LIFT_REASON_ARM_POSE_UNSAFE = 6,
    OAMR_LIFT_REASON_ARM_MOTION_ACTIVE = 7,
    OAMR_LIFT_REASON_ARM_CONTROLLER_FAULT = 8,
    OAMR_LIFT_REASON_BASE_FAULT = 9,
    OAMR_LIFT_REASON_CTL017_LINK_LOST = 10,
    OAMR_LIFT_REASON_COUNT = 11
} oamr_lift_reason_t;

/*
 * The wire reason of an internal permit reason (oamr_permit_reason_t). OK is NONE. BOOT and NOT_CONFIGURED are UNKNOWN. BASE_MOVING and
 * BASE_STOP_NOT_QUALIFIED (the base has not been below the limit for the whole hold time yet) are BASE_MOVING: "not stopped". While
 * unknown_hold is true a denied permit is reported as UNKNOWN whatever the internal reason (a report only: the decision to deny does
 * not depend on it).
 */
oamr_lift_reason_t oamr_lift_reason_from_permit(oamr_permit_reason_t reason, bool unknown_hold);
const char *oamr_lift_reason_name(oamr_lift_reason_t reason);

/* Frame layout. encode: 6 bytes. decode: false unless dlc is 6 and the flag is 0 or 1 (the fields are still filled when dlc >= 6). */
void oamr_lift_permit_encode(uint8_t out[OAMR_LIFT_PERMIT_LEN], bool permit, uint16_t boot_id, uint16_t sequence, oamr_lift_reason_t reason);
bool oamr_lift_permit_decode(const uint8_t *data, uint8_t dlc, bool *permit, uint16_t *boot_id, uint16_t *sequence, uint8_t *reason);

typedef struct {
    uint8_t node_id;                 /* CTL-017: 0x10 (OD section 1) */
    uint8_t base_node_id;            /* the base controller: 0x01 (OD section 1) */
    uint16_t permit_cob_id;          /* 0x410 (RPDO3 of node 0x10) */
    uint64_t permit_period_us;       /* 50 ms */
    uint64_t hb_consumer_timeout_us; /* 300 ms (D15) */
    uint64_t hb_producer_period_us;  /* 100 ms, TODO(Evans) */
    uint64_t status_timeout_us;      /* TPDO1 older than this = status lost; TODO(Evans) */
    uint64_t nmt_retry_us;           /* NMT start repeated this often while the node is not operational; TODO(Evans) */
    uint8_t tpdo1_gap_limit;         /* 3 (D15) */
    uint8_t tpdo1_resync_frames;     /* 3 (D15) */
    uint16_t boot_id;                /* low 16 bits of the I8 boot_id */
    oamr_co_send_fn send;
    void *send_ctx;
    /* The delivery-aware transmit (the board sets both; they share send_ctx). When send_class is set it is used for EVERY frame, with the class of the frame
     * (permit grant, permit deny, other); it hands back the token, the identity of the accepted frame, that tx_status is asked about (the tracker of firmware/transport gives it); tx_status tells what became of the frame of a token (pending, transmitted,
     * not sent). When send_class is NULL the plain send is used and ACCEPTANCE IS TAKEN FOR TRANSMISSION: host models only, never the board. */
    bool (*send_class)(void *ctx, const oamr_co_frame_t *frame, oamr_lift_tx_class_t cls, uint64_t now_us, uint32_t *token);
    oamr_lift_tx_status_t (*tx_status)(void *ctx, uint32_t token, uint64_t now_us);
} oamr_lift_link_cfg_t;

/* TPDO1 LiftStatus as received (OD section 3). */
typedef struct {
    uint8_t state; /* 0 INIT, 1 UNHOMED, 2 HOMING, 3 IDLE, 4 MOVING, 5 STOPPING, 6 FAULT */
    uint8_t flags;
    uint16_t position;
    uint8_t active_stop_id;
    uint8_t last_seq;
    uint8_t cmd_result; /* 0xFF = no command since start-up (OD section 6) */
    uint8_t status_counter;
} oamr_lift_status_t;

/* How many accepted denies are followed at once (a deny is held, not forgotten, while all places are taken). */
#define OAMR_LIFT_DENY_TRACKED 4u

typedef struct {
    oamr_lift_link_cfg_t cfg;
    bool configured;
    oamr_co_hb_consumer_t hb;
    /* producer side */
    bool bootup_sent;
    uint64_t next_hb_us;
    uint64_t next_permit_us;
    uint64_t last_nmt_us;
    bool nmt_sent_once;
    uint16_t seq;
    bool flag;
    uint8_t reason;
    bool deny_pending;   /* a withdrawal (1 to 0) whose DENY frame has not been accepted by the controller yet: latched, see oamr_lift_link_set_permit() */
    uint8_t deny_reason; /* the reason of that withdrawal, latched with it; never 0 (0 is only for a grant) */
    bool deny_inflight;  /* at least one deny frame was ACCEPTED by the controller and its transmission is not known yet (deny_n != 0): no permit frame is sent meanwhile */
    uint8_t deny_n;      /* the accepted denies whose fate is not known yet, in the order they were accepted: the ledger (a second withdrawal does not forget the first) */
    uint32_t deny_tokens[OAMR_LIFT_DENY_TRACKED];
    uint32_t deny_newest; /* the token of the LATEST accepted deny: the one that carries the latest denial reason */
    uint64_t deny_retry_us; /* a deny that the controller did not send is queued again not before this time (a fifth of the permit period), so that a controller that never reports does not turn it into a flood */
    /* TPDO1 */
    oamr_lift_status_t status;
    bool status_seen;
    uint64_t status_rx_us;
    bool counter_seen;
    uint8_t last_counter;
    uint8_t run;
    bool in_sync;
    /* counters, for the board record */
    uint32_t permit_frames;
    uint32_t permit_withdraw_frames; /* DENY frames ACCEPTED by the CAN controller for a latched withdrawal (into the TX FIFO: no proof that the bus delivered it or that CTL-017 acted) */
    uint32_t permit_withdraw_transmitted; /* of those, the ones whose transmission the controller reported (TXBTO): the DELIVERED withdrawals. Not an acknowledgement from CTL-017 */
    uint32_t permit_withdraw_lost;        /* accepted denies that the controller cancelled or flushed or no longer knows: the latest of them is sent again. LEDGER: accepted = transmitted + lost + deny_n */
    uint32_t permit_deny_held;            /* passes in which a latched deny waited because all places of the ledger were taken */
    uint32_t permit_grants_withheld;      /* passes in which a permit frame was due and withheld because the deny of a withdrawal was not known to be transmitted */
    uint32_t permit_tx_failed;
    uint32_t hb_frames;
    uint32_t nmt_starts;
    uint32_t tpdo1_frames;
    uint32_t tpdo1_gaps;   /* gaps seen, tolerated or not */
    uint32_t tpdo1_losses; /* transitions to "not in sequence" */
    uint32_t tpdo2_frames;
    uint32_t emcy_frames;
    uint16_t last_emcy_code;
    uint32_t malformed;
    uint32_t unexpected;
    uint32_t grants;      /* transitions of the permit flag from 0 to 1 */
    uint32_t withdrawals; /* transitions from 1 to 0 */
} oamr_lift_link_t;

/* false (and the link stays inert: nothing is sent) for a bad node or COB-ID, a zero period or timeout, or no send function. */
bool oamr_lift_link_init(oamr_lift_link_t *l, const oamr_lift_link_cfg_t *cfg, uint64_t now_us);

/* Every frame received on the lift bus, with the local receipt time. */
void oamr_lift_link_on_frame(oamr_lift_link_t *l, const oamr_co_frame_t *f, uint64_t rx_us);

/*
 * The decision to put in the permit frame from now on. A change from 1 to 0 LATCHES a pending deny and its reason: the next poll sends a frame at once, and
 * until a frame that says "no permit" has been accepted by the controller NO other permit frame is sent, whatever the flag is by then (a send that was
 * refused, and the evidence that recovered meanwhile, must not turn the withdrawal into a grant on the wire). Only later frames follow the live flag.
 * A deny frame never carries the reason 0 (0 is only for a grant): reason NONE with a denial is sent as UNKNOWN.
 * ACCEPTED is not DELIVERED: after the deny frame is accepted, the link waits for the controller to report its transmission (cfg.tx_status) before it sends any
 * other permit frame, a grant included; a deny that is cancelled or flushed is sent again (a new frame, a new sequence). The reason of the deny is the one latched at
 * the LATEST 1-to-0 transition: a flapping decision keeps the latest denial reason, not the first.
 */
void oamr_lift_link_set_permit(oamr_lift_link_t *l, bool permit, oamr_lift_reason_t reason);

/* The link is alive (see above). Non-const: it classifies the heartbeat. */
bool oamr_lift_link_alive(oamr_lift_link_t *l, uint64_t now_us);

/* Once per pass: heartbeat, NMT start, the permit frame. A frame the controller does not accept is retried at the next call. */
void oamr_lift_link_poll(oamr_lift_link_t *l, uint64_t now_us);

#ifdef __cplusplus
}
#endif
#endif /* OAMR_LIFT_LINK_H */

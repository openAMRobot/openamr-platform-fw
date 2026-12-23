/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LIFT_BLOCKING_H
#define OAMR_LIFT_BLOCKING_H
/*
 * The base faults and inhibits that block the lift permit (lane H: needs two human approvals, one of them Evans; the SET is Evans's and Alex's decision, listed in
 * docs/safety/h723-lift-permit.md section 11). Pure C11, no HAL: the board hands in what it read in the main-loop pass, and the permit takes the result as its
 * blocking_fault input (reason BASE_FAULT).
 *
 * The set (independent firmware audit, 19 Dec spot-check, "Lift: the minimum change to the blocking decision"):
 *   DRIVE_RECORD  the drive path's own fault record is non-zero (the ZLAC backend: refused configuration, a heartbeat lost for good, bus-off, a read-back mismatch, ...)
 *   Y32           the safety chain contacts are not confirmed closed (open or unknown)
 *   LIFT_BUS_OFF  FDCAN3 is bus-off
 *   FW6           FW-6: the battery inhibit, which includes "FW-6 has no state yet" (board_bms_motion_inhibit())
 *   SUPERVISOR    the motion supervisor's fault latch or a fault reset still pending (it is cleared only by a fault reset request, not by the fault going away)
 *   DRIVE_FAULT   the current drive fault evidence: the drive's fault inhibit (a statusword fault, an EMCY of the drive, or an invalid or stale statusword) or a drive fault code.
 *                 The status message's drive_fault alone is not enough: it leaves out the statusword.
 *   MOTION_VIEW   the supervisor's view could not be read in this pass (the state read failed, or the view is older than one permit period): the answer is "blocked"
 *   HOST          the host heartbeat observer of the motion path says the host is not alive in this pass: never seen, or older than its timeout (500 ms by default; a CHANGED
 *                 host_hb_seq within it). This is the eighth cause, an explicit owner decision (Evans, 19 Dec: lifting needs a live host). It is NOT the operator or UI heartbeat and
 *                 NOT the freshness of /cmd_vel.
 * NOT in the set (and not to be added without the owners): "base enabled", stale wheel commands, the freshness of /cmd_vel and the operator (UI) heartbeat, the lift's own
 * deny bit, the supervisor's state, and the node EMCY of the lift bus (counted by the link, not examined: it is not a drive EMCY). The eight causes above are the whole set;
 * test_lift_blocking_contract.c reads this comment and section 11 of the design document against the bits.
 */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_LIFT_BLOCK_DRIVE_RECORD 0x01u
#define OAMR_LIFT_BLOCK_Y32 0x02u
#define OAMR_LIFT_BLOCK_LIFT_BUS_OFF 0x04u
#define OAMR_LIFT_BLOCK_FW6 0x08u
#define OAMR_LIFT_BLOCK_SUPERVISOR 0x10u
#define OAMR_LIFT_BLOCK_DRIVE_FAULT 0x20u
#define OAMR_LIFT_BLOCK_MOTION_VIEW 0x40u
#define OAMR_LIFT_BLOCK_HOST 0x80u

/* OAMR_DRIVE_INHIBIT_FAULT of firmware/drive/include/oamr/drive_safety_hooks.h (the board asserts the two are equal at compile time). */
#define OAMR_LIFT_DRIVE_FAULT_INHIBIT_BIT 0x0040u

typedef struct {
    bool drive_record_fault;  /* board_drive_record.fault != 0 */
    bool y32_not_closed;      /* board_io_y32_contacts() != BOARD_Y32_CLOSED */
    bool lift_bus_off;        /* can3_stats.bus_off != 0 */
    bool fw6_inhibit;         /* board_bms_motion_inhibit() */
    bool supervisor_latched;  /* sup.fault_latched || sup.fr_pending */
    bool drive_fault;         /* oamr_lift_drive_fault_evidence() of the backend state */
    bool motion_view_valid;   /* the view of the motion path was read in this pass; false = blocked */
    bool host_lost;           /* !host_alive of the current pass: the host heartbeat has never been seen, or is older than its timeout */
} oamr_lift_blocking_in_t;

/* Non-zero when something blocks; the bits say what (OAMR_LIFT_BLOCK_*). */
uint32_t oamr_lift_blocking_causes(const oamr_lift_blocking_in_t *in);

/* The current drive fault evidence of the backend state: the fault inhibit bit (a statusword fault, an EMCY, an invalid or stale statusword) or a drive fault code. Any
 * other inhibit bit (heartbeat, command, feedback, read-back, bus, configuration) is not drive fault evidence. */
bool oamr_lift_drive_fault_evidence(uint32_t inhibit, uint32_t drive_fault_code);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_BLOCKING_H */

/* SPDX-License-Identifier: MIT */
#ifndef OAMR_DRIVE_SAFETY_HOOKS_H
#define OAMR_DRIVE_SAFETY_HOOKS_H

/*
 * Drive safety hooks: the only interface between the drive path (lane A3)
 * and the safety path (lane H).
 *
 * Owner of every implementation: Evans (lane H). Draft implementations come
 * from the safety package (fw3-safety-base) for Evans to review; two human
 * approvals, one of them Evans, before anything is flashed on a robot.
 *
 * SAFETY STUB: no permit provider on main. The drive stays disabled until an
 * approved safety PR supplies one.
 *
 * What the drive path does on its own (lane A3) and never delegates:
 *   - computes wheel targets, applies the 0.5 m/s ceiling and the rate limits;
 *   - sends the velocity target RPDO every control tick; the values are zero
 *     unless permit() returned OAMR_DRIVE_PERMIT_GRANTED in the same tick AND
 *     command_fresh() returned true for the command used in the same tick;
 *   - reads and reports: SDO uploads, heartbeat age, EMCY, TPDOs, bus state.
 * What the drive path never does (lane H, behind these hooks only):
 *   - write controlword 6040h, send any NMT command, quick stop, fault reset;
 *   - decide whether motion is allowed, react to stale commands, heartbeat
 *     loss, drive faults or bus-off beyond reporting them;
 *   - touch a brake, a contactor, an E-stop or a hardware watchdog.
 * The hardwired E-stop (K1/K2) is outside firmware. Nothing here replaces it.
 *
 * Calling context: every hook is called from the drive control tick only
 * (one thread, no interrupt), at most once per hook per tick, in this order:
 *   1. report_fault()  for every new drive fault event of the tick (0..n),
 *   2. command_fresh() once for the command the tick would use,
 *   3. permit()        once, with the view built in this tick,
 *   4. request_state() at most once, only when the backend's state view
 *                      differs from the last request (see below).
 * Hooks must return within 50 us on the target (budget, section 5 of
 * docs/architecture/drive-option-a.md) and must not call back into the drive.
 *
 * Units: time in microseconds of the drive path's monotonic clock (the same
 * now_us that oamr_drive_control_tick() receives; on the board HAL_GetTick()
 * times 1000), speeds in rad/s at the wheel, positive = robot forward.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_DRIVE_PERMIT_DENIED = 0, /* zero is the safe value: memset, missing hook */
    OAMR_DRIVE_PERMIT_GRANTED = 0x5AA5u /* a single-bit error cannot produce it */
} oamr_drive_permit_t;

/* Why the drive path itself would refuse, whatever the permit says. A non-zero
 * value always forces zero targets; the permit provider sees it to report. */
#define OAMR_DRIVE_INHIBIT_NO_PROVIDER 0x0001u    /* no hooks registered (PR 1) */
#define OAMR_DRIVE_INHIBIT_PROFILE 0x0002u        /* build/config profile mismatch */
#define OAMR_DRIVE_INHIBIT_CONFIG 0x0004u         /* invalid geometry, limits, units */
#define OAMR_DRIVE_INHIBIT_READBACK 0x0008u       /* boot read-back not all MATCH */
#define OAMR_DRIVE_INHIBIT_HEARTBEAT 0x0010u      /* heartbeat not ALIVE */
#define OAMR_DRIVE_INHIBIT_BUS 0x0020u            /* bus-off, error passive, tx failure */
#define OAMR_DRIVE_INHIBIT_FAULT 0x0040u          /* statusword fault, EMCY, 603Fh != 0 */
#define OAMR_DRIVE_INHIBIT_FEEDBACK 0x0080u       /* wheel feedback not valid */
#define OAMR_DRIVE_INHIBIT_COMMAND 0x0100u        /* no command or command_fresh() false */
#define OAMR_DRIVE_INHIBIT_NOT_IMPLEMENTED 0x0200u /* backend slot without code */

/* Read-only snapshot the permit provider decides on. Built by the backend in
 * the tick that calls permit(). */
typedef struct {
    uint64_t now_us;
    uint32_t inhibit;          /* OAMR_DRIVE_INHIBIT_* bits seen by the drive path */
    bool readback_all_match;   /* every pinned object read and MATCH */
    bool heartbeat_alive;      /* consumer class ALIVE */
    uint64_t heartbeat_age_us; /* now - last heartbeat; UINT64_MAX if never */
    uint8_t nmt_state;         /* last heartbeat state (0, 4, 5, 7Fh), 0xFF = none */
    uint16_t statusword;       /* last valid 6041h, low 16 bits */
    bool statusword_valid;
    uint8_t cia402_state;      /* oamr_402_state_t of the ZLAC decoder, 0 = unknown */
    bool bus_off;
    bool left_feedback_valid;
    bool right_feedback_valid;
    float left_target_rad_s;   /* what the tick would send if granted */
    float right_target_rad_s;
} oamr_drive_safety_view_t;

/* CiA 402 state the drive path would like; lane H decides and acts. */
typedef enum {
    OAMR_DRIVE_REQ_DISABLED = 0, /* switch on disabled / ready; never operation enabled */
    OAMR_DRIVE_REQ_OPERATION_ENABLED = 1
} oamr_drive_state_request_t;

typedef enum {
    OAMR_DRIVE_FAULT_NONE = 0,
    OAMR_DRIVE_FAULT_HEARTBEAT_LOST,  /* ALIVE or WAITING -> LOST */
    OAMR_DRIVE_FAULT_BUS_OFF,         /* FDCAN bus-off entered */
    OAMR_DRIVE_FAULT_BUS_RECOVERED,   /* bus-off left, read-back restarted */
    OAMR_DRIVE_FAULT_EMCY,            /* EMCY with error code != 0 */
    OAMR_DRIVE_FAULT_STATUSWORD,      /* statusword fault bit set */
    OAMR_DRIVE_FAULT_READBACK,        /* read-back finished not all MATCH */
    OAMR_DRIVE_FAULT_DRIVE_RESTART,   /* boot-up heartbeat seen after start */
    OAMR_DRIVE_FAULT_FEEDBACK_LOST    /* a wheel's feedback became invalid */
} oamr_drive_fault_kind_t;

typedef struct {
    oamr_drive_fault_kind_t kind;
    uint64_t at_us;
    uint32_t detail; /* EMCY: error code | register << 16; READBACK: first object
                        index << 8 | subindex; others 0 */
} oamr_drive_fault_report_t;

/*
 * Hook table. Every member may be NULL; the drive path then uses the safe
 * answer given per member. ctx is passed back unchanged.
 */
typedef struct {
    void *ctx;

    /* permit: is the drive allowed to receive non-zero wheel targets in this
     * tick? Safe answer when NULL or any value but GRANTED: DENIED.
     * Contract: pure decision on the view and the provider's own inputs; no
     * CAN traffic. GRANTED with view->inhibit != 0 is ignored by the drive
     * path (targets stay zero) and counted as permit_overridden.
     * Test vectors the implementation must pass (see tests/host/drive):
     *   V1 inhibit = NO_PROVIDER only            -> provider is never called
     *   V2 readback_all_match = false             -> DENIED
     *   V3 heartbeat_alive = false                -> DENIED
     *   V4 bus_off = true                         -> DENIED
     *   V5 statusword fault bit (0x0008)          -> DENIED
     *   V6 either *_feedback_valid = false        -> DENIED
     *   V7 all of the above healthy, provider's own conditions met -> GRANTED */
    oamr_drive_permit_t (*permit)(void *ctx, const oamr_drive_safety_view_t *view);

    /* command_fresh: is the command stamped command_us fresh at now_us?
     * Safe answer when NULL: false (targets zero). The freshness limit is the
     * provider's parameter (TODO(Evans): no recorded value). command_us == 0
     * means no command received and must give false. Clock going back
     * (now_us < command_us) must give false. */
    bool (*command_fresh)(void *ctx, uint64_t command_us, uint64_t now_us);

    /* report_fault: one call per new event, edge triggered (the drive path
     * keeps the level in its own status). Safe behaviour when NULL: the event
     * is only counted in the drive status. The provider decides the reaction. */
    void (*report_fault)(void *ctx, const oamr_drive_fault_report_t *report);

    /* request_state: the drive path asks for a CiA 402 state; the provider
     * owns the controlword and NMT and decides whether to act. Called only on
     * a change of the request. Safe behaviour when NULL: nothing happens and
     * the drive stays in whatever state it is (pre-operational after boot,
     * PDOs ignored). The drive path asks for OPERATION_ENABLED only while
     * inhibit == 0. */
    void (*request_state)(void *ctx, oamr_drive_state_request_t request);
} oamr_drive_safety_hooks_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_DRIVE_SAFETY_HOOKS_H */

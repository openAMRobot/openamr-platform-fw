/* SPDX-License-Identifier: MIT */
#ifndef OAMR_LOOP_GATE_H
#define OAMR_LOOP_GATE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Gate for the watchdog refresh. Each pass of the main loop runs its checks
 * and reports each result; the watchdog may be refreshed at the end of the
 * pass only if every required check reported and passed. A check that did not
 * run, or reported a failure, withholds the refresh, so a loop that is alive
 * but no longer doing its job is reset like one that is hung.
 *
 * Each check is one bit. Bits are board-independent names for the checks that
 * a phase adds; the set a board requires is its own configuration.
 */
typedef enum {
    OAMR_LOOP_CHECK_CLOCK = (1u << 0),    /* the monotonic clock produced a time */
    OAMR_LOOP_CHECK_INPUTS = (1u << 1),   /* reserved: stop and RESET input read */
    OAMR_LOOP_CHECK_SENSE = (1u << 2),    /* reserved: A and M conversion pair fresh */
    OAMR_LOOP_CHECK_COMMS = (1u << 3)     /* reserved: serial/CAN service ran */
} oamr_loop_check_t;

typedef struct {
    uint32_t required;
    uint32_t reported;
    uint32_t failed;
    bool invalid;
} oamr_loop_gate_t;

/* required is the set of OAMR_LOOP_CHECK_* bits that must pass every pass. */
void oamr_loop_gate_init(oamr_loop_gate_t *gate, uint32_t required);

/* Start a pass: clears what was reported and failed in the previous one. */
void oamr_loop_gate_begin(oamr_loop_gate_t *gate);

/*
 * Report one check of this pass. check must be exactly one bit; anything else
 * (zero or several bits) marks the gate invalid for this pass. A check that
 * failed stays failed for the pass even if it is reported again as passed.
 */
void oamr_loop_gate_report(oamr_loop_gate_t *gate, uint32_t check, bool passed);

/*
 * True only if the gate has a non-empty required set, every required check
 * reported this pass, none failed (required or not) and the gate is valid.
 * A NULL or empty gate returns false.
 */
bool oamr_loop_gate_may_refresh(const oamr_loop_gate_t *gate);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LOOP_GATE_H */

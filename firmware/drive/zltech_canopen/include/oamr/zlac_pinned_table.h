/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZLAC_PINNED_TABLE_H
#define OAMR_ZLAC_PINNED_TABLE_H

/*
 * The one pinned ZLAC8015D configuration table (decision D-24, platform-fw
 * #68). Every entry is read by SDO upload at boot, after a drive restart and
 * after bus-off recovery. Nothing in it is ever written by this firmware.
 *
 * Kinds:
 *   COMPARE  read and compared under mask; MATCH needed for the drive path.
 *   PENDING  awaiting an Evans ruling: read and reported raw with the size
 *            the drive states, never compared, never counted as a match.
 *            While any PENDING entry exists the read-back summary is PENDING
 *            and the drive stays inhibited (READBACK). Moving an entry from
 *            PENDING to COMPARE is the ruling; it is a one-line change here.
 *
 * Source column: vendor "ZLAC8015D CANopen Communication Routine" V1.07
 * (2025-07-16 issue), page numbers of that PDF. V4.2 specifics are not in it.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { OAMR_ZLAC_PIN_COMPARE = 1, OAMR_ZLAC_PIN_PENDING = 2 } oamr_zlac_pin_kind_t;

typedef struct {
    uint16_t index;
    uint8_t subindex;
    uint8_t size; /* expected stated size in bytes; 0 = not checked (PENDING) */
    uint32_t mask;
    uint32_t expected;
    oamr_zlac_pin_kind_t kind;
    const char *name;   /* short, for the status line */
    const char *source; /* document and page, or the ruling it waits for */
} oamr_zlac_pin_t;

#define OAMR_ZLAC_PINNED_MAX 32u

/* The table and its length. Never NULL. */
const oamr_zlac_pin_t *oamr_zlac_pinned_table(uint8_t *count);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZLAC_PINNED_TABLE_H */

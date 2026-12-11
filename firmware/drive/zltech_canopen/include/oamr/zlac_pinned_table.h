/* SPDX-License-Identifier: MIT */
#ifndef OAMR_ZLAC_PINNED_TABLE_H
#define OAMR_ZLAC_PINNED_TABLE_H

/*
 * The one pinned ZLAC8015D configuration table (decision D-24, platform-fw
 * #68). Every entry is read by SDO upload at boot, after a drive restart and
 * after bus-off recovery.
 *
 * Writing (Option A, firmware owner decision): an entry with write = true
 * has an owner value. When the backend's configure_drive option is on, it is
 * written by SDO expedited download if the read-back found it different, and
 * every write is followed by an upload of the same object that must equal
 * the written value. Identity (1018h) is never written. PDO mapping entries
 * are written in the CiA 301 order: sub-index 0 = 0, the mapping entries,
 * then sub-index 0 = count. Entries without write = true are only read.
 *
 * Kinds:
 *   COMPARE  read and compared under mask; MATCH needed for the drive path.
 *   PENDING  awaiting an Evans ruling: read and reported raw with the size
 *            the drive states, never compared, never counted as a match.
 *            While any PENDING entry exists the read-back summary is PENDING
 *            and the drive stays inhibited (READBACK). Moving an entry from
 *            PENDING to COMPARE is the ruling; it is a one-line change here,
 *            or a named option at run time (oamr_zlac_rulings_t in
 *            oamr/zlac_backend.h), off by default.
 *
 * Source column: vendor "ZLAC8015D CANopen Communication Routine" V1.07
 * (2025-07-16 issue), page numbers of that PDF. V4.2 specifics are not in it.
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    OAMR_ZLAC_PIN_COMPARE = 1,
    OAMR_ZLAC_PIN_PENDING = 2,
    OAMR_ZLAC_PIN_REPORT = 3 /* set only by a ruling: read, reported, never compared */
} oamr_zlac_pin_kind_t;

typedef struct {
    uint16_t index;
    uint8_t subindex;
    uint8_t size; /* expected stated size in bytes; 0 = not checked (PENDING) */
    uint32_t mask;
    uint32_t expected;
    oamr_zlac_pin_kind_t kind;
    const char *name;   /* short, for the status line */
    const char *source; /* document and page, or the ruling it waits for */
    bool write;         /* owner value: written when configure_drive is on */
} oamr_zlac_pin_t;

#define OAMR_ZLAC_PINNED_MAX 32u

/* The table and its length. Never NULL. */
const oamr_zlac_pin_t *oamr_zlac_pinned_table(uint8_t *count);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZLAC_PINNED_TABLE_H */

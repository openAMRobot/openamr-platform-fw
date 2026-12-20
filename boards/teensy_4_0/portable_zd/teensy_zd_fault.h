/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_FAULT_H
#define TEENSY_ZD_FAULT_H
/* Which RAM vectors carry the fault-context motor kill (T1). Every exception
 * and interrupt slot that would enter the core's crash handler directly gets
 * the kill entry first: the default handler (all fault vectors, NMI and every
 * unattached IRQ) and the core's thermal panic ISR (IRQ 64, vector 80), which
 * is itself only a tail call into the crash handler. The original handler is
 * kept per slot in chain[], indexed by exception number (IPSR), so the crash
 * report still sees the original exception. Slots 0 (initial SP) and 1 (reset)
 * are never taken through VTOR and are left alone. Host-testable. */
#include <stdbool.h>
#include <stdint.h>

#define OAMR_FAULT_FIRST_VECTOR 2u
#define OAMR_FAULT_THERMAL_VECTOR (16u + 64u) /* IRQ_TEMPERATURE_PANIC */

typedef void (*oamr_vector_t)(void);

#ifndef OAMR_FAULT_BARRIER
#define OAMR_FAULT_BARRIER() ((void)0)
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* True for a slot whose present handler must be wrapped. */
static inline bool oamr_fault_slot_fatal(oamr_vector_t handler, oamr_vector_t crash,
                                         oamr_vector_t panic)
{
    return handler == crash || (panic != 0 && handler == panic);
}

/* Wraps every fatal slot of table[0..n) with entry, saving the original in
 * chain[slot]. Idempotent: a slot that already holds entry keeps its chain.
 * Returns the number of slots that hold entry afterwards. */
static inline unsigned oamr_fault_wrap_vectors(volatile oamr_vector_t *table, unsigned n,
                                               oamr_vector_t crash, oamr_vector_t panic,
                                               oamr_vector_t entry, oamr_vector_t *chain)
{
    unsigned v;
    unsigned wrapped = 0u;
    for (v = OAMR_FAULT_FIRST_VECTOR; v < n; ++v) {
        oamr_vector_t h = table[v];
        if (h == entry) {
            ++wrapped;
            continue;
        }
        if (!oamr_fault_slot_fatal(h, crash, panic)) continue;
        chain[v] = h; /* chain first: the slot is live as soon as it is written */
        OAMR_FAULT_BARRIER();
        table[v] = entry;
        ++wrapped;
    }
    return wrapped;
}

/* True when no slot can enter the crash handler without the kill first, and
 * every wrapped slot chains to a non-null original. */
static inline bool oamr_fault_vectors_safe(const volatile oamr_vector_t *table, unsigned n,
                                           oamr_vector_t crash, oamr_vector_t panic,
                                           oamr_vector_t entry, const oamr_vector_t *chain)
{
    unsigned v;
    for (v = OAMR_FAULT_FIRST_VECTOR; v < n; ++v) {
        oamr_vector_t h = table[v];
        if (oamr_fault_slot_fatal(h, crash, panic)) return false;
        if (h == entry && chain[v] == 0) return false;
    }
    return true;
}

#ifdef __cplusplus
}
#endif

#endif

/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BYTE_RING_H
#define OAMR_BYTE_RING_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Lock-free byte ring buffer for exactly one producer and one consumer (for
 * example an interrupt service routine that stores received bytes and the main
 * loop that reads them). Pure C11: no HAL, no register access, no allocation.
 *
 * - The storage size is a power of two (at least 2, at most 2^31 bytes). The
 *   caller owns the storage.
 * - The producer owns head, the consumer owns tail; both are free-running 32-bit
 *   counters that wrap at 2^32. The number of bytes held is head - tail (unsigned
 *   subtraction), which is correct across the wrap because the size is at most
 *   2^31. The slot of an index is index & (size - 1).
 * - A full ring never overwrites unread data: the producer drops the new byte
 *   and counts it in overflow. Nothing in the ring is lost silently.
 * - Memory order: the producer writes the byte, then publishes head with
 *   release; the consumer reads head with acquire before it reads the byte, and
 *   publishes tail with release after it has copied the byte out, so the
 *   producer never reuses a slot early. A single-core MCU with an ISR as the
 *   producer needs no more (no interrupt masking). Several producers or several
 *   consumers are not supported.
 */
typedef struct {
    uint8_t *storage;
    uint32_t mask;              /* size - 1 */
    _Atomic uint32_t head;      /* next index to write; written by the producer only */
    _Atomic uint32_t tail;      /* next index to read; written by the consumer only */
    _Atomic uint32_t overflow;  /* bytes dropped because the ring was full; written by the producer only */
} oamr_byte_ring_t;

/* True if n is a power of two in 2 .. 2^31, the sizes the ring accepts. */
#define OAMR_BYTE_RING_SIZE_VALID(n) \
    (((n) - 2u) <= (0x80000000u - 2u) && (((n) & ((n) - 1u)) == 0u)) /* 2 <= n <= 2^31 and one bit set */

/* Binds the ring to its storage and empties it. Returns false (and leaves the ring unusable) for a NULL pointer or a
 * size that OAMR_BYTE_RING_SIZE_VALID rejects. Not thread-safe: call before the producer starts. */
bool oamr_byte_ring_init(oamr_byte_ring_t *ring, uint8_t *storage, uint32_t size);

/* Producer side. Stores one byte; returns false and counts an overflow if the ring is full. */
bool oamr_byte_ring_put(oamr_byte_ring_t *ring, uint8_t byte);

/* Producer side. Stores up to len bytes; returns how many were stored. The rest are counted in overflow. */
uint32_t oamr_byte_ring_write(oamr_byte_ring_t *ring, const uint8_t *data, uint32_t len);

/* Consumer side. Takes one byte; returns false if the ring is empty. */
bool oamr_byte_ring_get(oamr_byte_ring_t *ring, uint8_t *byte);

/* Consumer side. Copies up to max bytes into dst; returns how many were copied. */
uint32_t oamr_byte_ring_read(oamr_byte_ring_t *ring, uint8_t *dst, uint32_t max);

/* Bytes held (exact for the consumer; a lower bound for the producer), free space, capacity. */
uint32_t oamr_byte_ring_count(const oamr_byte_ring_t *ring);
uint32_t oamr_byte_ring_free(const oamr_byte_ring_t *ring);
uint32_t oamr_byte_ring_capacity(const oamr_byte_ring_t *ring);

/* Number of bytes dropped because the ring was full, since init. */
uint32_t oamr_byte_ring_overflow(const oamr_byte_ring_t *ring);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BYTE_RING_H */

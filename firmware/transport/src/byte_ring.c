/* SPDX-License-Identifier: MIT */
#include "oamr/byte_ring.h"

#include <stddef.h>

bool oamr_byte_ring_init(oamr_byte_ring_t *ring, uint8_t *storage, uint32_t size)
{
    if (ring == NULL) {
        return false;
    }
    ring->storage = NULL;
    ring->mask = 0u;
    atomic_store_explicit(&ring->head, 0u, memory_order_relaxed);
    atomic_store_explicit(&ring->tail, 0u, memory_order_relaxed);
    atomic_store_explicit(&ring->overflow, 0u, memory_order_relaxed);
    if (storage == NULL || !OAMR_BYTE_RING_SIZE_VALID(size)) {
        return false;
    }
    ring->storage = storage;
    ring->mask = size - 1u;
    return true;
}

bool oamr_byte_ring_put(oamr_byte_ring_t *ring, uint8_t byte)
{
    const uint32_t head = atomic_load_explicit(&ring->head, memory_order_relaxed);
    const uint32_t tail = atomic_load_explicit(&ring->tail, memory_order_acquire);

    if (ring->storage == NULL) {
        return false;
    }
    if ((uint32_t)(head - tail) > ring->mask) {
        /* Full: size bytes are unread. Drop the new byte, never an unread one. */
        atomic_store_explicit(&ring->overflow, atomic_load_explicit(&ring->overflow, memory_order_relaxed) + 1u,
                              memory_order_relaxed);
        return false;
    }
    ring->storage[head & ring->mask] = byte;
    atomic_store_explicit(&ring->head, head + 1u, memory_order_release);
    return true;
}

uint32_t oamr_byte_ring_write(oamr_byte_ring_t *ring, const uint8_t *data, uint32_t len)
{
    uint32_t stored = 0u;

    if (data == NULL) {
        return 0u;
    }
    while (stored < len) {
        if (!oamr_byte_ring_put(ring, data[stored])) {
            /* put counted this byte; count the remaining bytes of the call as dropped as well */
            atomic_store_explicit(&ring->overflow,
                                  atomic_load_explicit(&ring->overflow, memory_order_relaxed) + (len - stored - 1u),
                                  memory_order_relaxed);
            break;
        }
        stored++;
    }
    return stored;
}

bool oamr_byte_ring_get(oamr_byte_ring_t *ring, uint8_t *byte)
{
    const uint32_t tail = atomic_load_explicit(&ring->tail, memory_order_relaxed);
    const uint32_t head = atomic_load_explicit(&ring->head, memory_order_acquire);

    if (ring->storage == NULL || byte == NULL || head == tail) {
        return false;
    }
    *byte = ring->storage[tail & ring->mask];
    atomic_store_explicit(&ring->tail, tail + 1u, memory_order_release);
    return true;
}

uint32_t oamr_byte_ring_read(oamr_byte_ring_t *ring, uint8_t *dst, uint32_t max)
{
    uint32_t n = 0u;

    if (dst == NULL) {
        return 0u;
    }
    while (n < max && oamr_byte_ring_get(ring, &dst[n])) {
        n++;
    }
    return n;
}

uint32_t oamr_byte_ring_count(const oamr_byte_ring_t *ring)
{
    const uint32_t head = atomic_load_explicit(&ring->head, memory_order_acquire);
    const uint32_t tail = atomic_load_explicit(&ring->tail, memory_order_acquire);

    return head - tail;
}

uint32_t oamr_byte_ring_capacity(const oamr_byte_ring_t *ring)
{
    return ring->storage == NULL ? 0u : ring->mask + 1u;
}

uint32_t oamr_byte_ring_free(const oamr_byte_ring_t *ring)
{
    return oamr_byte_ring_capacity(ring) - oamr_byte_ring_count(ring);
}

uint32_t oamr_byte_ring_overflow(const oamr_byte_ring_t *ring)
{
    return atomic_load_explicit(&ring->overflow, memory_order_relaxed);
}

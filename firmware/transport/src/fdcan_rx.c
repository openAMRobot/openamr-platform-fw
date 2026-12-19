/* SPDX-License-Identifier: MIT */
#include "oamr/fdcan_rx.h"

#include <stddef.h>
#include <string.h>

#define R0_XTD (UINT32_C(1) << 30)
#define R0_RTR (UINT32_C(1) << 29)
#define R0_ID_MASK UINT32_C(0x1FFFFFFF)
#define R1_FDF (UINT32_C(1) << 21)
#define R1_DLC_SHIFT 16u
#define R1_DLC_MASK UINT32_C(0xF)
#define HEADER_WORDS 2u

oamr_fdcan_rx_status_t oamr_fdcan_rx_decode(const volatile uint32_t *element, uint32_t element_words, oamr_fdcan_rx_frame_t *out)
{
    uint32_t r0;
    uint32_t r1;
    uint32_t dlc;
    uint32_t capacity;
    uint32_t i;

    if (out == NULL) {
        return OAMR_FDCAN_RX_REJECT_ARGS;
    }
    (void)memset(out, 0, sizeof(*out));
    if (element == NULL || element_words < HEADER_WORDS) {
        return OAMR_FDCAN_RX_REJECT_ARGS;
    }
    r0 = element[0];
    r1 = element[1];
    out->extended = (r0 & R0_XTD) != 0u;
    out->remote = (r0 & R0_RTR) != 0u;
    out->id = out->extended ? (r0 & R0_ID_MASK) : ((r0 & R0_ID_MASK) >> 18);
    dlc = (r1 >> R1_DLC_SHIFT) & R1_DLC_MASK;
    out->dlc = (uint8_t)dlc;
    if ((r1 & R1_FDF) != 0u) {
        return OAMR_FDCAN_RX_REJECT_FORMAT;
    }
    /* The data capacity is the smaller of the configured element and the destination. */
    capacity = (element_words - HEADER_WORDS) * 4u;
    if (capacity > OAMR_FDCAN_RX_DATA_MAX) {
        capacity = OAMR_FDCAN_RX_DATA_MAX;
    }
    if (dlc > OAMR_FDCAN_RX_DATA_MAX || dlc > capacity) {
        return OAMR_FDCAN_RX_REJECT_LENGTH;
    }
    if (out->remote) {
        return OAMR_FDCAN_RX_OK; /* a remote frame has no data; the caller rejects it by its flag */
    }
    for (i = 0u; i < dlc; ++i) {
        const uint32_t word = element[HEADER_WORDS + (i / 4u)];

        out->data[i] = (uint8_t)((word >> (8u * (i % 4u))) & 0xFFu);
    }
    return OAMR_FDCAN_RX_OK;
}

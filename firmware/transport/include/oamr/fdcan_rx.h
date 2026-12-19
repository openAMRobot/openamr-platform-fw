/* SPDX-License-Identifier: MIT */
#ifndef OAMR_FDCAN_RX_H
#define OAMR_FDCAN_RX_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The decode of one FDCAN receive element (Rx FIFO or Rx buffer), checked BEFORE any payload byte is copied (independent firmware audit, 18 Dec, finding H6).
 *
 * The element in the message RAM is two header words and the data words (RM0468 Rev 3, section 61.4.18 "FDCAN Rx buffer and FIFO element", Table 516; the same layout in the
 * Bosch M_CAN User's Manual 3.3.1, Table 49):
 *   R0  ESI [31]  XTD [30]  RTR [29]  ID [28:0]   (a standard identifier is ID [28:18])
 *   R1  ANMF [31]  FIDX [30:24]  FDF [21]  BRS [20]  DLC [19:16]  RXTS [15:0]
 *   R2.. the data bytes, DB0 in the least significant byte of R2
 * The DLC field is stored as RECEIVED: 0 to 8 are 0 to 8 data bytes; 9 to 15 are 8 data bytes for a classic frame and 12/16/20/24/32/48/64 for an FD frame. So an element of a classic
 * frame can hold a DLC of 9 to 15. A reader that turns the DLC into a length by the FD table (the vendor HAL: DLCtoBytes[DLC] in HAL_FDCAN_GetRxMessage) copies up to 64 bytes out
 * of an element that has room for 8 and into a destination of 8: it overruns both. This decoder never trusts the DLC: it checks the format (FDF clear: the controller is configured
 * for classic frames), the DLC against the data capacity of the configured element ((element_words - 2) words) and against the destination (OAMR_FDCAN_RX_DATA_MAX), and only
 * then copies. An element that fails is rejected (the caller acknowledges it, so the FIFO does not stay blocked, and counts it). Policy: a DLC of 9 to 15 is out of contract on
 * these buses (CANopen and the Daly BMS use 0 to 8) and is rejected, as the application check always did, but now before any copy.
 */
#define OAMR_FDCAN_RX_DATA_MAX 8u

typedef enum {
    OAMR_FDCAN_RX_OK = 0,
    OAMR_FDCAN_RX_REJECT_FORMAT, /* an FD frame (FDF set) in a classic configuration */
    OAMR_FDCAN_RX_REJECT_LENGTH, /* DLC above 8, or above the element or the destination capacity, or an element without header words */
    OAMR_FDCAN_RX_REJECT_ARGS
} oamr_fdcan_rx_status_t;

typedef struct {
    uint32_t id;
    bool extended;
    bool remote;
    uint8_t dlc;
    uint8_t data[OAMR_FDCAN_RX_DATA_MAX];
} oamr_fdcan_rx_frame_t;

/*
 * element: the first word of the element in the message RAM; element_words: the configured size of an element in words (4 for 8 data bytes, FDCAN_DATA_BYTES_8).
 * Reads at most element_words words, and only the header words when the element is rejected. *out is zeroed first and holds the identifier and flags even when rejected.
 */
oamr_fdcan_rx_status_t oamr_fdcan_rx_decode(const volatile uint32_t *element, uint32_t element_words, oamr_fdcan_rx_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_FDCAN_RX_H */

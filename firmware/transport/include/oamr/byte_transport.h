/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BYTE_TRANSPORT_H
#define OAMR_BYTE_TRANSPORT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The byte path between the base controller and its host (the micro-ROS client of a later step): the one interface
 * behind which the bench UART (USART3 through the ST-LINK virtual COM port) and the robot UART differ. The board
 * port fills it in (boards/stm32/OpenAMRobot/App/Src/board_transport.c); the code above it knows nothing about
 * which UART, which pins or which HAL call is behind it. Pure C, no HAL.
 *
 * read      Never blocks. Copies up to max received bytes into dst and returns how many.
 * write     Sends len bytes, waiting at most a bounded time (it must never be able to outlast the watchdog period);
 *           returns how many bytes were sent, fewer than len on a timeout.
 * available Bytes that read would return now.
 * dropped   Bytes lost since start because the receive buffer was full.
 * errors    Receive errors since start (overrun, framing, noise and parity, all counted in the board port).
 */
typedef struct {
    void *ctx;
    uint32_t (*read)(void *ctx, uint8_t *dst, uint32_t max);
    uint32_t (*write)(void *ctx, const uint8_t *src, uint32_t len);
    uint32_t (*available)(void *ctx);
    uint32_t (*dropped)(void *ctx);
    uint32_t (*errors)(void *ctx);
} oamr_byte_transport_t;

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BYTE_TRANSPORT_H */

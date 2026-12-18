/* SPDX-License-Identifier: MIT */
#ifndef BOARD_UROS_H
#define BOARD_UROS_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The micro-ROS client of the base controller (Phase 2, step 2.4): the session to the agent over the UART byte transport (board_transport.c; framed XRCE-DDS, no DMA, no
 * IDLE flag), /base/status and /base/aux_status published from board_base_status, /cmd_vel, /base/host_heartbeat and /base/enable_request subscribed into the host struct
 * of step 2.2 part B (board_host_if). Built only when libmicroros is given to CMake (OAMR_MICROROS_LIB_DIR); without it every function here is an empty stub and the image has no
 * ROS code at all.
 *
 * How it lives in a main loop with no RTOS: board_uros_poll() runs after a full pass of the loop (board_loop_service). Everything that waits for the agent (the session
 * creation, a ping, a reliable publish, the destruction of an entity) waits inside the transport's read and write, and those run board_loop_service() while they wait: the
 * CAN, the drive, the supervisor, the Y32 stop and the watchdog refresh go on, with the same checks, whatever the agent does. A hang that never reaches the transport
 * is a hang of the loop: the watchdog resets the controller.
 */
#define BOARD_UROS_RECORD_MAGIC UINT32_C(0x55524F53) /* "UROS" */
#define BOARD_UROS_RECORD_VERSION UINT32_C(1)

typedef enum {
  BOARD_UROS_STATE_DISABLED = 0,    /* built without libmicroros */
  BOARD_UROS_STATE_WAIT_AGENT = 1,
  BOARD_UROS_STATE_CONNECTED = 2
} board_uros_state_t;

typedef enum {
  BOARD_UROS_REC_MAGIC = 0,
  BOARD_UROS_REC_VERSION = 1,
  BOARD_UROS_REC_STATE = 2,
  BOARD_UROS_REC_SESSIONS = 3,          /* sessions created since boot */
  BOARD_UROS_REC_CREATE_FAILURES = 4,
  BOARD_UROS_REC_AGENT_LOSSES = 5,      /* connected -> lost */
  BOARD_UROS_REC_PINGS = 6,
  BOARD_UROS_REC_PING_FAILURES = 7,
  BOARD_UROS_REC_STATUS_PUBLISHED = 8,
  BOARD_UROS_REC_AUX_PUBLISHED = 9,
  BOARD_UROS_REC_PUBLISH_ERRORS = 10,
  BOARD_UROS_REC_CMD_VEL_RX = 11,       /* messages received on /cmd_vel */
  BOARD_UROS_REC_HEARTBEAT_RX = 12,
  BOARD_UROS_REC_ENABLE_RX = 13,
  BOARD_UROS_REC_TX_BYTES = 14,         /* bytes the UART sent */
  BOARD_UROS_REC_RX_BYTES = 15,         /* bytes the UART received */
  BOARD_UROS_REC_TX_REFUSED = 16,       /* bytes that did not fit in the transmit ring */
  BOARD_UROS_REC_WRITE_TIMEOUTS = 17,
  BOARD_UROS_REC_LAST_ERROR = 18,       /* the last rcl return code that was not OK, negated 0 */
  BOARD_UROS_REC_LAST_STAGE = 19,       /* the stage of the creation that failed last (0 none) */
  BOARD_UROS_REC_DESTROY_ERRORS = 20,   /* entity teardowns in which a call failed */
  BOARD_UROS_REC_FAULT_RESET_RX = 21,   /* messages received on the fault reset request topic (provisional name) */
  BOARD_UROS_REC_WORDS = 32
} board_uros_rec_index_t;

extern volatile uint32_t board_uros_record[BOARD_UROS_REC_WORDS];

void board_uros_init(void);
void board_uros_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_UROS_H */

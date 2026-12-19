/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BASE_CONFIG_H
#define OAMR_BASE_CONFIG_H

#include <stdint.h>

/*
 * The base controller's status topics and its micro-ROS session (Phase 2, step 2.4). Settings are whole-number CMake cache variables (the same mechanism as
 * oamr_drive_config.h: NAME_BUILD, range-checked here).
 */

/* The frozen contract of I8 (decisions 9 and 10 of openamrobot-interfaces, PR #38): /base/status 10 Hz, stale after 0.5 s; /base/aux_status 5 Hz, stale after 0.6 s.
 * The stale limits are the CONSUMER's; the periods are the producer's. */
#define OAMR_BASE_STATUS_PERIOD_MS 100u
#define OAMR_BASE_AUX_PERIOD_MS 200u
#define OAMR_BASE_STATUS_STALE_MS 500u
#define OAMR_BASE_AUX_STALE_MS 600u

/*
 * base_stopped (PROVISIONAL pending B5; settings, not recorded values): both wheels below this speed for this long, from the drive's velocity feedback.
 * OAMR_BASE_STOPPED_RPM_X100 is in hundredths of a r/min (100 = 1 r/min), OAMR_BASE_STOPPED_HOLD_MS in ms.
 */
#ifdef OAMR_BASE_STOPPED_RPM_X100_BUILD
#define OAMR_BASE_STOPPED_RPM_X100_VALUE OAMR_BASE_STOPPED_RPM_X100_BUILD
#else
#define OAMR_BASE_STOPPED_RPM_X100_VALUE 100
#endif
#ifdef OAMR_BASE_STOPPED_HOLD_MS_BUILD
#define OAMR_BASE_STOPPED_HOLD_MS_VALUE OAMR_BASE_STOPPED_HOLD_MS_BUILD
#else
#define OAMR_BASE_STOPPED_HOLD_MS_VALUE 500
#endif
#if OAMR_BASE_STOPPED_RPM_X100_VALUE < 1 || OAMR_BASE_STOPPED_RPM_X100_VALUE > 1000 || OAMR_BASE_STOPPED_HOLD_MS_VALUE < 20 || OAMR_BASE_STOPPED_HOLD_MS_VALUE > 10000
#error "OAMR_BASE_STOPPED_RPM_X100 must be 1 to 1000 and OAMR_BASE_STOPPED_HOLD_MS 20 to 10000"
#endif

/* controller_id of BaseStatus: the board of this port (the Teensy of Gate A says "teensy_gate_a"). */
#define OAMR_BASE_CONTROLLER_ID "stm32h723_gate_b"

/* The firmware version string of BaseStatus: the CMake configure step passes the commit of the tree (OAMR_FIRMWARE_VERSION_BUILD), "unknown" without git. */
#ifdef OAMR_FIRMWARE_VERSION_BUILD
#define OAMR_FIRMWARE_VERSION OAMR_FIRMWARE_VERSION_BUILD
#else
#define OAMR_FIRMWARE_VERSION "unknown"
#endif

/*
 * The micro-ROS session (board_uros.c). The topics are the I8 ones for the two status messages (reliable, transient-local, depth 1). The four subscriptions are
 * PROVISIONAL names (to be aligned with the host owners; interfaces #51 is the proposed UI operator heartbeat for C7, NOT the Jetson to H723 session): the I8 challenge/response and the session epoch are not in this phase (owner, 18 Dec); the host side of this step is a counter each:
 *   /cmd_vel                geometry_msgs/Twist   best effort; each message is one command (cmd_seq + 1 in the host struct)
 *   /base/host_heartbeat    std_msgs/UInt32       reliable; the COUNTER is copied into host_hb_seq: a repeated value is no heartbeat
 *   /base/enable_request    std_msgs/UInt32       reliable; the COUNTER is copied into enable_seq: a change is one request, a repeated value is nothing
 *   /base/fault_reset_request  std_msgs/UInt32    reliable; the COUNTER is copied into fault_reset_seq: a change is one fault reset request (never an enable)
 */
#define OAMR_UROS_NODE_NAME "base_controller"
#define OAMR_UROS_TOPIC_STATUS "/base/status"
#define OAMR_UROS_TOPIC_AUX "/base/aux_status"
#define OAMR_UROS_TOPIC_CMD_VEL "/cmd_vel"
#define OAMR_UROS_TOPIC_HOST_HEARTBEAT "/base/host_heartbeat"
#define OAMR_UROS_TOPIC_ENABLE_REQUEST "/base/enable_request"
#define OAMR_UROS_TOPIC_FAULT_RESET_REQUEST "/base/fault_reset_request" /* PROVISIONAL name, like the two above: to be aligned with the host owners (interfaces #51 is the C7 UI operator heartbeat, not this session) */

/* The agent is looked for every second; once connected it is pinged every second and lost after two pings without an answer. Times in ms. */
#define OAMR_UROS_AGENT_RETRY_MS 1000u
#define OAMR_UROS_PING_PERIOD_MS 1000u
#define OAMR_UROS_PING_TIMEOUT_MS 40
#define OAMR_UROS_PING_MISSES 2u
/* The creation of the session and of the entities: the library waits at most this long for the agent to confirm ONE entity (the session, the node, a publisher, a subscription, ...). It is a value of the BUILD of
 * libmicroros (tools/uros/colcon.meta, RMW_UXRCE_ENTITY_CREATION_TIMEOUT), not a setting of the firmware: these two macros repeat the values of that build, board_uros.c checks them against the library's generated
 * config.h (a changed key or a library built with other values stops the build), and tools/ci/check_uros_rmw_config.py checks colcon.meta, the generated config.h and this file against each other in CI.
 * The wait runs board_loop_service() (t_read in board_uros.c), so the safety path goes on whatever the agent does. The destroy wait is in the library too; the firmware sets the destroy session timeout of the context
 * to 0 (board_uros.c), so a teardown does not wait for an agent that is gone.
 * Until 19 Dec this header said 200 ms (OAMR_UROS_SESSION_TIMEOUT_MS) but nothing used the macro and the library ran at its default of 1000 ms; the effective value is kept at 1000 ms.
 * TODO(Evans): decide whether the creation of one entity should be bounded at 200 ms instead of 1000 ms (a creation that the agent never answers then fails five times faster; a slow agent on a loaded Jetson might fail
 * a creation that 1000 ms would have allowed). Changing it means changing colcon.meta and this macro together and rebuilding the library. */
#define OAMR_UROS_ENTITY_CREATION_TIMEOUT_MS 1000
#define OAMR_UROS_ENTITY_DESTROY_BUILD_MS 1000
/* The transmit ring of the UART (bytes, a power of two) and the longest wait of a write for room in it (ms). */
/* A publish on a reliable stream returns an error unless the agent has confirmed it within this time (rmw_publish: uxr_run_session_until_confirm_delivery). The wait is a pass of
 * board_loop_service(), so the safety path goes on; a message that is not confirmed in time stays pending and is sent again. */
#define OAMR_UROS_PUBLISH_TIMEOUT_MS 20
/* Publishes that fail for this long in a row (ms) end the session, like two pings without an answer: one slow confirmation of a loaded agent is not a lost agent. */
#define OAMR_UROS_PUBLISH_STALL_MS 5000u
#define OAMR_UROS_TX_RING_BYTES 2048u
#define OAMR_UROS_WRITE_TIMEOUT_MS 200u

#endif /* OAMR_BASE_CONFIG_H */

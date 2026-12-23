/* SPDX-License-Identifier: MIT */
#include "board_uros.h"

#include "board_base_status.h"
#include "board_clock.h"
#include "board_host_if.h"
#include "board_loop.h"
#include "board_transport.h"
#include "main.h"
#include "oamr/stage_seq.h"
#include "oamr_base_config.h"

volatile uint32_t board_uros_record[BOARD_UROS_REC_WORDS];

#if defined(OAMR_MICROROS_ENABLED) && OAMR_MICROROS_ENABLED

#include <builtin_interfaces/msg/duration.h>
#include <geometry_msgs/msg/twist.h>
#include <openamr_base_msgs/msg/base_aux_status.h>
#include <openamr_base_msgs/msg/base_status.h>
#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microxrcedds_c/config.h>
#include <std_msgs/msg/u_int32.h>
#include <uxr/client/transport.h>

#include <string.h>
#include <time.h>

/* The timeouts of the library are decided when libmicroros is built (tools/uros/colcon.meta). The firmware's numbers must be the ones the library was built with: a key that the build ignores, or a library
 * built elsewhere with other values, stops this build here (finding H5; the effective values were 1000 ms while the header said 200 ms). */
_Static_assert(RMW_UXRCE_ENTITY_CREATION_TIMEOUT == OAMR_UROS_ENTITY_CREATION_TIMEOUT_MS, "libmicroros was built with another entity creation timeout than oamr_base_config.h says (tools/uros/colcon.meta)");
_Static_assert(RMW_UXRCE_ENTITY_DESTROY_TIMEOUT == OAMR_UROS_ENTITY_DESTROY_BUILD_MS, "libmicroros was built with another entity destroy timeout than oamr_base_config.h says (tools/uros/colcon.meta)");

/* The slots of the library are static pools (tools/uros/colcon.meta): the client uses one node, two publishers and four subscriptions, so the pools have no spare slot. A creation that finds no slot fails at that
 * stage every time it is tried, and the controller never connects: a library with fewer slots than this file creates stops the build (micro-ros-status.md section 7b). */
#define BOARD_UROS_NODES 1
#define BOARD_UROS_PUBLISHERS 2
#define BOARD_UROS_SUBSCRIPTIONS 4
_Static_assert(RMW_UXRCE_MAX_NODES >= BOARD_UROS_NODES, "libmicroros has fewer node slots than board_uros.c creates");
_Static_assert(RMW_UXRCE_MAX_PUBLISHERS >= BOARD_UROS_PUBLISHERS, "libmicroros has fewer publisher slots than board_uros.c creates");
_Static_assert(RMW_UXRCE_MAX_SUBSCRIPTIONS >= BOARD_UROS_SUBSCRIPTIONS, "libmicroros has fewer subscription slots than board_uros.c creates");

static uint64_t clock_us(void)
{
  uint64_t t = 0U;

  (void)board_clock_now_us(&t);
  return t;
}

static uint32_t us32(uint64_t v)
{
  return (v > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)v;
}

/* While a creation runs, the longest time between two passes of board_loop_service() is kept: the creation waits only inside the transport, so this is the longest time in which the safety path and the
 * watchdog refresh were not run because of the client. */
static bool creating;
static uint64_t last_service_us;

static void note_service_gap(uint64_t now)
{
  if (creating)
  {
    const uint32_t gap = us32(now - last_service_us);

    if (gap > board_uros_record[BOARD_UROS_REC_CREATE_MAX_GAP_US])
    {
      board_uros_record[BOARD_UROS_REC_CREATE_MAX_GAP_US] = gap;
    }
    last_service_us = now;
  }
}

static void service(void)
{
  note_service_gap(clock_us());
  board_loop_service();
}

/* ---- the transport: framed XRCE over the UART ---------------------------------------------------------------------------------------------------------------- */

static uint32_t write_timeouts;

static bool t_open(struct uxrCustomTransport *transport)
{
  (void)transport;
  return true; /* the UART is initialised at boot; ping and session open and close it without effect */
}

static bool t_close(struct uxrCustomTransport *transport)
{
  (void)transport;
  return true;
}

static size_t t_write(struct uxrCustomTransport *transport, const uint8_t *buf, size_t len, uint8_t *err)
{
  size_t sent = 0U;
  const uint32_t start = HAL_GetTick();

  (void)transport;
  while (sent < len)
  {
    const uint32_t n = board_transport_tx_write(buf + sent, (uint32_t)(len - sent));

    sent += n;
    if (sent >= len)
    {
      break;
    }
    if (n == 0U)
    {
      if ((HAL_GetTick() - start) > OAMR_UROS_WRITE_TIMEOUT_MS)
      {
        write_timeouts++;
        *err = 1U;
        return sent;
      }
      service(); /* the ring is full: the interrupt empties it, the loop goes on meanwhile */
    }
  }
  return sent;
}

static size_t t_read(struct uxrCustomTransport *transport, uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
  const oamr_byte_transport_t *tp = board_transport_get();
  const uint32_t start = HAL_GetTick();
  uint32_t n = tp->read(tp->ctx, buf, (uint32_t)len);

  (void)transport;
  (void)err;
  while (n == 0U && timeout > 0 && (HAL_GetTick() - start) < (uint32_t)timeout)
  {
    service(); /* waiting for the agent is a pass of the main loop */
    n = tp->read(tp->ctx, buf, (uint32_t)len);
  }
  return n;
}

/* ---- the clock the library asks for ---------------------------------------------------------------------------------------------------------------------------- */

int clock_gettime(clockid_t clock_id, struct timespec *tp)
{
  uint64_t us = 0U;

  (void)clock_id;
  (void)board_clock_now_us(&us);
  tp->tv_sec = (time_t)(us / UINT64_C(1000000));
  tp->tv_nsec = (long)((us % UINT64_C(1000000)) * UINT64_C(1000));
  return 0;
}

/* ---- the entities ----------------------------------------------------------------------------------------------------------------------------------------------- */

static rcl_allocator_t allocator;
static rclc_support_t support;
static rcl_node_t node;
static rcl_publisher_t pub_status;
static rcl_publisher_t pub_aux;
static rcl_subscription_t sub_cmd_vel;
static rcl_subscription_t sub_heartbeat;
static rcl_subscription_t sub_enable;
static rcl_subscription_t sub_fault_reset;
static rclc_executor_t executor;
static oamr_stage_seq_t stages;
static bool support_done;
static uint64_t support_done_us;

static geometry_msgs__msg__Twist msg_cmd_vel;
static std_msgs__msg__UInt32 msg_heartbeat;
static std_msgs__msg__UInt32 msg_enable;
static std_msgs__msg__UInt32 msg_fault_reset;

static openamr_base_msgs__msg__BaseStatus msg_status;
static openamr_base_msgs__msg__BaseFault msg_faults[OAMR_BASE_FAULT_MAX];
static openamr_base_msgs__msg__BaseSubsystemStatus msg_subsystems[OAMR_BASE_SUBSYSTEM_MAX];
static openamr_base_msgs__msg__BaseMotionConstraint msg_constraints[OAMR_BASE_CONSTRAINT_MAX];
static char controller_id_buf[32];
static char firmware_version_buf[32];
static char frame_id_buf[1];

static openamr_base_msgs__msg__BaseAuxStatus msg_aux;
static openamr_base_msgs__msg__BaseSubsystemStatus msg_reserved[8];
static char aux_frame_id_buf[1];

#define CHECK_RC(stage, call)                                    \
  do                                                             \
  {                                                              \
    board_uros_record[BOARD_UROS_REC_CREATE_STAGE_NOW] = (stage); \
    const rcl_ret_t rc_ = (call);                                \
    if (rc_ != RCL_RET_OK)                                       \
    {                                                            \
      board_uros_record[BOARD_UROS_REC_LAST_ERROR] = (uint32_t)(-(int32_t)rc_); \
      board_uros_record[BOARD_UROS_REC_LAST_STAGE] = (stage);    \
      return false;                                              \
    }                                                            \
  } while (0)

static void set_string(rosidl_runtime_c__String *s, char *buf, size_t capacity, const char *text)
{
  size_t n = strlen(text);

  if (n >= capacity)
  {
    n = capacity - 1U;
  }
  (void)memcpy(buf, text, n);
  buf[n] = '\0';
  s->data = buf;
  s->size = n;
  s->capacity = capacity;
}

/* The messages are static: nothing is allocated for them, the sequences point at arrays of the capacity of the message (16, 16 and 8). */
static void messages_init(void)
{
  (void)memset(&msg_status, 0, sizeof(msg_status));
  (void)memset(msg_faults, 0, sizeof(msg_faults));
  (void)memset(msg_subsystems, 0, sizeof(msg_subsystems));
  (void)memset(msg_constraints, 0, sizeof(msg_constraints));
  set_string(&msg_status.header.frame_id, frame_id_buf, sizeof(frame_id_buf), "");
  set_string(&msg_status.controller_id, controller_id_buf, sizeof(controller_id_buf), OAMR_BASE_CONTROLLER_ID);
  set_string(&msg_status.firmware_version, firmware_version_buf, sizeof(firmware_version_buf), OAMR_FIRMWARE_VERSION);
  msg_status.faults.data = msg_faults;
  msg_status.faults.capacity = OAMR_BASE_FAULT_MAX;
  msg_status.subsystems.data = msg_subsystems;
  msg_status.subsystems.capacity = OAMR_BASE_SUBSYSTEM_MAX;
  msg_status.constraints.data = msg_constraints;
  msg_status.constraints.capacity = OAMR_BASE_CONSTRAINT_MAX;

  (void)memset(&msg_aux, 0, sizeof(msg_aux));
  (void)memset(msg_reserved, 0, sizeof(msg_reserved));
  set_string(&msg_aux.header.frame_id, aux_frame_id_buf, sizeof(aux_frame_id_buf), "");
  msg_aux.reserved_inputs.data = msg_reserved;
  msg_aux.reserved_inputs.size = 0U;
  msg_aux.reserved_inputs.capacity = 8U;
}

static void ms_to_duration(builtin_interfaces__msg__Duration *d, uint32_t ms)
{
  d->sec = (int32_t)(ms / 1000U);
  d->nanosec = (uint32_t)(ms % 1000U) * 1000000U;
}

static void fill_status_message(const oamr_base_status_t *s)
{
  uint32_t i;
  openamr_base_msgs__msg__BaseStatus *m = &msg_status;

  m->contract_version = s->contract_version;
  m->boot_id = s->boot_id;
  m->sequence = s->sequence;
  m->monotonic_us = s->monotonic_us;
  m->powered_debug = s->powered_debug;
  m->state = s->state;
  m->operating_state = s->operating_state;
  m->readiness = s->readiness;
  m->ui_stop_active = s->ui_stop_active;
  m->host_stop_active = s->host_stop_active;
  m->command_acceptance = s->command_acceptance;
  m->recovery = s->recovery;
  m->first_reason = s->first_reason;
  m->reason_mask = s->reason_mask;
  m->session_epoch_counter = s->session_epoch_counter;
  m->reboot_request_pending = s->reboot_request_pending;
  m->host_link = s->host_link;
  m->applied_command_state = s->applied_command_state;
  m->applied_linear_x_mps = s->applied_linear_x_mps;
  m->applied_angular_z_radps = s->applied_angular_z_radps;
  ms_to_duration(&m->applied_command_age, s->applied_command_age_ms);
  m->safety_ok = s->safety_ok;
  m->base_estop_pressed = s->base_estop_pressed;
  m->reset_pressed = s->reset_pressed;
  m->reset_required = s->reset_required;
  m->charge_inhibit_active = s->charge_inhibit_active;
  m->charger_fault = s->charger_fault;
  m->safety_diagnosis = s->safety_diagnosis;
  for (i = 0U; i < s->n_faults && i < OAMR_BASE_FAULT_MAX; ++i)
  {
    msg_faults[i].code = s->faults[i].code;
    msg_faults[i].severity = s->faults[i].severity;
    msg_faults[i].source = s->faults[i].source;
    msg_faults[i].lifecycle = s->faults[i].lifecycle;
    msg_faults[i].condition_active = s->faults[i].condition_active;
    msg_faults[i].recovery_required = s->faults[i].recovery_required;
    msg_faults[i].inhibits_motion = s->faults[i].inhibits_motion;
  }
  m->faults.size = s->n_faults;
  m->fault_list_overflow = s->fault_list_overflow;
  for (i = 0U; i < s->n_subsystems && i < OAMR_BASE_SUBSYSTEM_MAX; ++i)
  {
    msg_subsystems[i].subsystem = s->subsystems[i].subsystem;
    msg_subsystems[i].state = s->subsystems[i].state;
    ms_to_duration(&msg_subsystems[i].data_age, s->subsystems[i].data_age_ms);
    msg_subsystems[i].fault_code = s->subsystems[i].fault_code;
  }
  m->subsystems.size = s->n_subsystems;
  for (i = 0U; i < s->n_constraints && i < OAMR_BASE_CONSTRAINT_MAX; ++i)
  {
    msg_constraints[i].type = s->constraints[i].type;
    msg_constraints[i].value = s->constraints[i].value;
    msg_constraints[i].reason = s->constraints[i].reason;
  }
  m->constraints.size = s->n_constraints;
  m->reset_cause = s->reset_cause;
  m->reset_flags_raw = s->reset_flags_raw;
}

static void fill_aux_message(const oamr_base_aux_t *a)
{
  msg_aux.contract_version = a->contract_version;
  msg_aux.boot_id = a->boot_id;
  msg_aux.sequence = a->sequence;
  msg_aux.monotonic_us = a->monotonic_us;
  msg_aux.lift_permit = a->lift_permit;
  msg_aux.lift_permit_reason_code = a->lift_permit_reason_code;
  msg_aux.lift_permit_max_age_ms = a->lift_permit_max_age_ms;
}

/* ---- the subscriptions fill the host struct of step 2.2 part B (payload first, then the counter) -------------------------------------------- */

static void on_cmd_vel(const void *msg_in)
{
  const geometry_msgs__msg__Twist *m = (const geometry_msgs__msg__Twist *)msg_in;

  board_host_if.linear_mps = (float)m->linear.x;
  board_host_if.angular_rps = (float)m->angular.z;
  board_host_if.cmd_seq = board_host_if.cmd_seq + 1U;
  board_uros_record[BOARD_UROS_REC_CMD_VEL_RX]++;
}

static void on_heartbeat(const void *msg_in)
{
  const std_msgs__msg__UInt32 *m = (const std_msgs__msg__UInt32 *)msg_in;

  board_host_if.host_hb_seq = m->data; /* the host's counter: a value that does not change is no heartbeat */
  board_uros_record[BOARD_UROS_REC_HEARTBEAT_RX]++;
}

static void on_enable(const void *msg_in)
{
  const std_msgs__msg__UInt32 *m = (const std_msgs__msg__UInt32 *)msg_in;

  board_host_if.enable_seq = m->data; /* the host's counter: a change is one request, the same value again is nothing */
  board_uros_record[BOARD_UROS_REC_ENABLE_RX]++;
}

static void on_fault_reset(const void *msg_in)
{
  const std_msgs__msg__UInt32 *m = (const std_msgs__msg__UInt32 *)msg_in;

  board_host_if.fault_reset_seq = m->data; /* the host's counter: a change is one fault reset request; it never enables, and an enable never resets a fault */
  board_uros_record[BOARD_UROS_REC_FAULT_RESET_RX]++;
}

/* The release of one stage, called by the teardown for the stages that exist, highest first. */
static bool release_stage(void *ctx, uint32_t stage)
{
  rcl_ret_t rc = RCL_RET_OK;

  (void)ctx;
  switch (stage)
  {
  case BOARD_UROS_STAGE_EXECUTOR:
    rc = rclc_executor_fini(&executor);
    break;
  case BOARD_UROS_STAGE_SUB_FAULT_RESET:
    rc = rcl_subscription_fini(&sub_fault_reset, &node);
    break;
  case BOARD_UROS_STAGE_SUB_ENABLE:
    rc = rcl_subscription_fini(&sub_enable, &node);
    break;
  case BOARD_UROS_STAGE_SUB_HEARTBEAT:
    rc = rcl_subscription_fini(&sub_heartbeat, &node);
    break;
  case BOARD_UROS_STAGE_SUB_CMD_VEL:
    rc = rcl_subscription_fini(&sub_cmd_vel, &node);
    break;
  case BOARD_UROS_STAGE_PUB_AUX:
    rc = rcl_publisher_fini(&pub_aux, &node);
    break;
  case BOARD_UROS_STAGE_PUB_STATUS:
    rc = rcl_publisher_fini(&pub_status, &node);
    break;
  case BOARD_UROS_STAGE_NODE:
    rc = rcl_node_fini(&node);
    break;
  case BOARD_UROS_STAGE_SUPPORT:
    rc = rclc_support_fini(&support);
    break;
  default:
    break;
  }
  return rc == RCL_RET_OK;
}

static void destroy_entities(void)
{
  if (oamr_stage_seq_any(&stages))
  {
    /* The agent may be gone: entity destruction does not wait for it (the session timeout of the context is 0). Only the stages that were created are released, in the reverse order of their
     * creation; a failure is counted and the teardown goes on with the rest. */
    if (oamr_stage_seq_teardown(&stages, release_stage, NULL) != 0U)
    {
      board_uros_record[BOARD_UROS_REC_DESTROY_ERRORS]++;
    }
    board_uros_record[BOARD_UROS_REC_TEARDOWNS]++;
  }
}

static bool create_entities(void)
{
  rmw_qos_profile_t latched = rmw_qos_profile_default;

  latched.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
  latched.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
  latched.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
  latched.depth = 1U;

  allocator = rcl_get_default_allocator();
  oamr_stage_seq_init(&stages, (uint32_t)BOARD_UROS_STAGE_COUNT);
  CHECK_RC(1U, rclc_support_init(&support, 0, NULL, &allocator));
  support_done_us = clock_us();
  support_done = true;
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_SUPPORT); /* from here the teardown releases what exists */
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
  CHECK_RC(2U, rclc_node_init_default(&node, OAMR_UROS_NODE_NAME, "", &support));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_NODE);
  CHECK_RC(3U, rclc_publisher_init(&pub_status, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(openamr_base_msgs, msg, BaseStatus), OAMR_UROS_TOPIC_STATUS, &latched));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_PUB_STATUS);
  CHECK_RC(4U, rclc_publisher_init(&pub_aux, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(openamr_base_msgs, msg, BaseAuxStatus), OAMR_UROS_TOPIC_AUX, &latched));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_PUB_AUX);
  /* The QoS of the contract is reliable: rmw_publish returns an error when the agent has not confirmed the message within this time (0 would make every publish an error). The wait
   * runs board_loop_service() (t_read), so it is bounded and the safety path goes on. */
  (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&pub_status), OAMR_UROS_PUBLISH_TIMEOUT_MS);
  (void)rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&pub_aux), OAMR_UROS_PUBLISH_TIMEOUT_MS);
  CHECK_RC(5U, rclc_subscription_init(&sub_cmd_vel, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), OAMR_UROS_TOPIC_CMD_VEL, &rmw_qos_profile_sensor_data));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_SUB_CMD_VEL);
  CHECK_RC(6U, rclc_subscription_init_default(&sub_heartbeat, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), OAMR_UROS_TOPIC_HOST_HEARTBEAT));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_SUB_HEARTBEAT);
  CHECK_RC(7U, rclc_subscription_init_default(&sub_enable, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), OAMR_UROS_TOPIC_ENABLE_REQUEST));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_SUB_ENABLE);
  CHECK_RC(12U, rclc_subscription_init_default(&sub_fault_reset, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), OAMR_UROS_TOPIC_FAULT_RESET_REQUEST));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_SUB_FAULT_RESET);
  CHECK_RC(8U, rclc_executor_init(&executor, &support.context, (size_t)BOARD_UROS_SUBSCRIPTIONS, &allocator));
  (void)oamr_stage_seq_created(&stages, (uint32_t)BOARD_UROS_STAGE_EXECUTOR);
  CHECK_RC(9U, rclc_executor_add_subscription(&executor, &sub_cmd_vel, &msg_cmd_vel, on_cmd_vel, ON_NEW_DATA));
  CHECK_RC(10U, rclc_executor_add_subscription(&executor, &sub_heartbeat, &msg_heartbeat, on_heartbeat, ON_NEW_DATA));
  CHECK_RC(11U, rclc_executor_add_subscription(&executor, &sub_enable, &msg_enable, on_enable, ON_NEW_DATA));
  CHECK_RC(13U, rclc_executor_add_subscription(&executor, &sub_fault_reset, &msg_fault_reset, on_fault_reset, ON_NEW_DATA));
  return true;
}

/* ---- the session ---------------------------------------------------------------------------------------------------------------------------------------------------- */

static board_uros_state_t state = BOARD_UROS_STATE_WAIT_AGENT;
static uint64_t last_try_us;
static uint64_t last_ping_us;
static uint32_t ping_misses;
static uint32_t publish_error_streak;
static uint64_t last_publish_ok_us;

/* The creation, timed in parts: the session (rclc_support_init) and the entities that follow it. */
static bool create_session(void)
{
  const uint64_t t0 = clock_us();
  uint64_t t1;
  bool ok;

  support_done = false;
  last_service_us = t0;
  creating = true;
  board_uros_record[BOARD_UROS_REC_ATTEMPTS]++;
  ok = create_entities();
  board_uros_record[BOARD_UROS_REC_STAGES_CREATED] = oamr_stage_seq_mask(&stages);
  t1 = clock_us();
  note_service_gap(t1);
  creating = false;
  board_uros_record[BOARD_UROS_REC_CREATE_STAGE_NOW] = 0U;
  if (support_done)
  {
    board_uros_record[BOARD_UROS_REC_SUPPORT_INIT_US] = us32(support_done_us - t0);
    board_uros_record[BOARD_UROS_REC_ENTITIES_US] = us32(t1 - support_done_us);
  }
  else
  {
    board_uros_record[BOARD_UROS_REC_SUPPORT_INIT_US] = us32(t1 - t0);
    board_uros_record[BOARD_UROS_REC_ENTITIES_US] = 0U;
  }
  if (us32(t1 - t0) > board_uros_record[BOARD_UROS_REC_CREATE_US_MAX])
  {
    board_uros_record[BOARD_UROS_REC_CREATE_US_MAX] = us32(t1 - t0);
  }
  return ok;
}

/* A publish on a reliable stream that the agent does not confirm within OAMR_UROS_PUBLISH_TIMEOUT_MS returns an error although the message is in the stream. The message is then kept
 * (msg_status or msg_aux is not touched until the next fill) and sent again before any newer one, so that the sequence never skips: a consumer may see a repeat, never a gap. */
static bool status_retry;
static bool aux_retry;

static bool publish_status_message(void)
{
  const rcl_ret_t rc = rcl_publish(&pub_status, &msg_status, NULL);

  if (rc == RCL_RET_OK)
  {
    board_uros_record[BOARD_UROS_REC_STATUS_PUBLISHED]++;
    publish_error_streak = 0U;
    last_publish_ok_us = clock_us();
    return true;
  }
  board_uros_record[BOARD_UROS_REC_LAST_ERROR] = (uint32_t)(-(int32_t)rc);
  board_uros_record[BOARD_UROS_REC_LAST_STAGE] = 100U;
  board_uros_record[BOARD_UROS_REC_PUBLISH_ERRORS]++;
  publish_error_streak++;
  return false;
}

static bool publish_aux_message(void)
{
  const rcl_ret_t rc = rcl_publish(&pub_aux, &msg_aux, NULL);

  if (rc == RCL_RET_OK)
  {
    board_uros_record[BOARD_UROS_REC_AUX_PUBLISHED]++;
    publish_error_streak = 0U;
    last_publish_ok_us = clock_us();
    return true;
  }
  board_uros_record[BOARD_UROS_REC_LAST_ERROR] = (uint32_t)(-(int32_t)rc);
  board_uros_record[BOARD_UROS_REC_LAST_STAGE] = 101U;
  board_uros_record[BOARD_UROS_REC_PUBLISH_ERRORS]++;
  publish_error_streak++;
  return false;
}

static void publish_pending(void)
{
  if (status_retry)
  {
    status_retry = !publish_status_message();
  }
  if (!status_retry && board_base_status_pending())
  {
    fill_status_message(board_base_status_msg());
    board_base_status_published();
    status_retry = !publish_status_message();
  }
  if (aux_retry)
  {
    aux_retry = !publish_aux_message();
  }
  if (!aux_retry && board_base_aux_pending())
  {
    fill_aux_message(board_base_aux_msg());
    board_base_aux_published();
    aux_retry = !publish_aux_message();
  }
}

static void lose_agent(void)
{
  board_uros_record[BOARD_UROS_REC_AGENT_LOSSES]++;
  destroy_entities();
  state = BOARD_UROS_STATE_WAIT_AGENT;
  last_try_us = clock_us();
  ping_misses = 0U;
  publish_error_streak = 0U;
  status_retry = false;
  aux_retry = false;
}

void board_uros_clock_lost(void)
{
  status_retry = false;
  aux_retry = false;
  board_base_status_drop_pending();
}

void board_uros_init(void)
{
  board_uros_record[BOARD_UROS_REC_MAGIC] = BOARD_UROS_RECORD_MAGIC;
  board_uros_record[BOARD_UROS_REC_VERSION] = BOARD_UROS_RECORD_VERSION;
  messages_init();
  (void)rmw_uros_set_custom_transport(true, NULL, t_open, t_close, t_write, t_read);
  state = BOARD_UROS_STATE_WAIT_AGENT;
  board_uros_record[BOARD_UROS_REC_STATE] = (uint32_t)state;
}

static void update_record(void)
{
  board_uros_record[BOARD_UROS_REC_STATE] = (uint32_t)state;
  board_uros_record[BOARD_UROS_REC_TX_BYTES] = board_transport_tx_bytes();
  board_uros_record[BOARD_UROS_REC_RX_BYTES] = board_transport_rx_bytes();
  board_uros_record[BOARD_UROS_REC_TX_REFUSED] = board_transport_tx_refused();
  board_uros_record[BOARD_UROS_REC_WRITE_TIMEOUTS] = write_timeouts;
}

void board_uros_poll(void)
{
  const uint64_t now = clock_us();

  switch (state)
  {
  case BOARD_UROS_STATE_WAIT_AGENT:
    if ((now - last_try_us) >= (uint64_t)OAMR_UROS_AGENT_RETRY_MS * UINT64_C(1000))
    {
      last_try_us = now;
      if (rmw_uros_ping_agent(OAMR_UROS_PING_TIMEOUT_MS, 1U) == RMW_RET_OK)
      {
        board_uros_record[BOARD_UROS_REC_HANDSHAKE_US] = us32(clock_us() - now);
        if (create_session())
        {
          board_uros_record[BOARD_UROS_REC_SESSIONS]++;
          state = BOARD_UROS_STATE_CONNECTED;
          last_ping_us = clock_us();
          last_publish_ok_us = last_ping_us;
          ping_misses = 0U;
        }
        else
        {
          board_uros_record[BOARD_UROS_REC_CREATE_FAILURES]++;
          destroy_entities();
        }
      }
    }
    break;
  case BOARD_UROS_STATE_CONNECTED:
    (void)rclc_executor_spin_some(&executor, 0U);
    publish_pending();
    if (publish_error_streak > 0U && (clock_us() - last_publish_ok_us) >= (uint64_t)OAMR_UROS_PUBLISH_STALL_MS * UINT64_C(1000))
    {
      lose_agent();
      break;
    }
    if ((clock_us() - last_ping_us) >= (uint64_t)OAMR_UROS_PING_PERIOD_MS * UINT64_C(1000))
    {
      last_ping_us = clock_us();
      board_uros_record[BOARD_UROS_REC_PINGS]++;
      if (rmw_uros_ping_agent(OAMR_UROS_PING_TIMEOUT_MS, 1U) == RMW_RET_OK)
      {
        ping_misses = 0U;
      }
      else
      {
        board_uros_record[BOARD_UROS_REC_PING_FAILURES]++;
        ping_misses++;
        if (ping_misses >= OAMR_UROS_PING_MISSES)
        {
          lose_agent();
        }
      }
    }
    break;
  case BOARD_UROS_STATE_DISABLED:
  default:
    break;
  }
  update_record();
}

#else /* no libmicroros: the status is still filled (board_base_status), nothing is published */

void board_uros_init(void)
{
  board_uros_record[BOARD_UROS_REC_MAGIC] = BOARD_UROS_RECORD_MAGIC;
  board_uros_record[BOARD_UROS_REC_VERSION] = BOARD_UROS_RECORD_VERSION;
  board_uros_record[BOARD_UROS_REC_STATE] = (uint32_t)BOARD_UROS_STATE_DISABLED;
}

void board_uros_poll(void)
{
}

void board_uros_clock_lost(void)
{
  board_base_status_drop_pending(); /* nothing is published, but a message built before the loss is not left pending either */
}

#endif

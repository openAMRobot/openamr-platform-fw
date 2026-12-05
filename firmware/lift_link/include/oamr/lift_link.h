/* SPDX-License-Identifier: MIT */
/*
 * CTL-017 lift node link on FDCAN3 (node 0x10, 500 kbit/s).
 *
 * Wire source: openamr-upperbody-fw docs/ctl017_object_dictionary.md on
 * night-shift/fw2-ctl017-infra-2026-11-14 (8dc7236e, upperbody-fw #17):
 * TPDO1 LiftStatus 0x190 (8 bytes), TPDO2 LiftStatus2 0x290 (8 bytes),
 * EMCY 0x090, heartbeat 0x710 (1 byte NMT state), RPDO1 LiftCommand 0x210
 * (3 bytes), RPDO2 AuxCommand 0x310 (3 bytes). Little-endian.
 *
 * This module decodes and encodes only. It never decides lift motion: the
 * LiftCommand encoder exists as a tested codec for lane H (PR 2). The
 * AuxCommand (head light, Getac power) is not a safety function and may be
 * sent on host request. The permit object (RPDO3) has no fixed COB-ID or
 * layout yet (upperbody-fw docs/ctl017_permit_contract.md) and is not
 * encoded here: TODO(Evans).
 */
#ifndef OAMR_LIFT_LINK_H
#define OAMR_LIFT_LINK_H

#include "oamr/can_frame.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_LIFT_NODE_ID 0x10u
#define OAMR_LIFT_COB_EMCY (0x080u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_COB_TPDO1 (0x180u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_COB_TPDO2 (0x280u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_COB_RPDO1 (0x200u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_COB_RPDO2 (0x300u + OAMR_LIFT_NODE_ID)
#define OAMR_LIFT_COB_HEARTBEAT (0x700u + OAMR_LIFT_NODE_ID)
/* CiA 301 NMT command: COB-ID 0x000, [command, node id]. */
#define OAMR_LIFT_COB_NMT 0x000u
#define OAMR_LIFT_NMT_CMD_START 0x01u
/* NMT start supervision: at most this many starts per boot-up or entry into
 * PRE-OPERATIONAL, at least this far apart. A node that stays
 * PRE-OPERATIONAL after the last retry is left alone until it boots again
 * or the link is lost and regained. */
#define OAMR_LIFT_NMT_START_MAX_TRIES 3u
#define OAMR_LIFT_NMT_START_RETRY_US UINT64_C(1000000)

#define OAMR_LIFT_POSITION_UNKNOWN 0xFFFFu
#define OAMR_LIFT_STOP_NONE 0xFFu
#define OAMR_LIFT_CMD_RESULT_NONE 0xFFu

#define OAMR_LIFT_FLAG_POSITION_VALID 0x01u
#define OAMR_LIFT_FLAG_AT_STOP 0x02u
#define OAMR_LIFT_FLAG_MOVING 0x04u
#define OAMR_LIFT_FLAG_LOWER_LIMIT 0x08u
#define OAMR_LIFT_FLAG_UPPER_LIMIT 0x10u
#define OAMR_LIFT_FLAG_FAULT_PRESENT 0x20u
#define OAMR_LIFT_FLAG_MOTOR_POWER 0x40u
#define OAMR_LIFT_FLAG_RECOVERY_REQUIRED 0x80u

#define OAMR_LIFT_AUX_F09 0x01u
#define OAMR_LIFT_AUX_HEAD_LIGHT_ON 0x02u
#define OAMR_LIFT_AUX_GETAC_ON 0x04u

/* NMT states carried in the heartbeat byte (CiA 301). */
#define OAMR_LIFT_NMT_BOOTUP 0x00u
#define OAMR_LIFT_NMT_STOPPED 0x04u
#define OAMR_LIFT_NMT_OPERATIONAL 0x05u
#define OAMR_LIFT_NMT_PREOPERATIONAL 0x7Fu

typedef enum {
    OAMR_LIFT_STATE_INIT = 0,
    OAMR_LIFT_STATE_UNHOMED = 1,
    OAMR_LIFT_STATE_HOMING = 2,
    OAMR_LIFT_STATE_IDLE = 3,
    OAMR_LIFT_STATE_MOVING = 4,
    OAMR_LIFT_STATE_STOPPING = 5,
    OAMR_LIFT_STATE_FAULT = 6
} oamr_lift_state_t;

typedef enum {
    OAMR_LIFT_OP_STOP = 0,
    OAMR_LIFT_OP_MOVE_TO_STOP = 1,
    OAMR_LIFT_OP_CLEAR_FAULT = 2,
    OAMR_LIFT_OP_START_HOMING = 3
} oamr_lift_op_t;

typedef enum {
    OAMR_LIFT_RX_STATUS = 0,
    OAMR_LIFT_RX_STATUS2,
    OAMR_LIFT_RX_EMCY,
    OAMR_LIFT_RX_HEARTBEAT,
    OAMR_LIFT_RX_FOREIGN,   /* another COB-ID or not an 11-bit data frame */
    OAMR_LIFT_RX_MALFORMED  /* lift COB-ID, wrong DLC or invalid value */
} oamr_lift_rx_t;

/* Link health as reported in the base status. UNKNOWN until the first
 * heartbeat; LOST after the heartbeat timeout. */
typedef enum {
    OAMR_LIFT_LINK_UNKNOWN = 0,
    OAMR_LIFT_LINK_OK = 1,
    OAMR_LIFT_LINK_LOST = 2
} oamr_lift_link_state_t;

typedef struct {
    /* Heartbeat timeout; D15 proposal 300 ms. TODO(Evans) confirm. 0 = invalid. */
    uint32_t heartbeat_timeout_ms;
    /* TPDO1 status_counter gap limit (D15: 3) and resync count (D15: 3). */
    uint8_t counter_gap_limit;
    uint8_t counter_resync_frames;
} oamr_lift_link_config_t;

typedef struct {
    uint8_t state;
    uint8_t flags;
    uint16_t position_raw; /* 0.1 mm; 0xFFFF unknown */
    uint8_t active_stop_id;
    uint8_t last_seq;
    uint8_t cmd_result;
    uint8_t status_counter;
} oamr_lift_status_t;

typedef struct {
    uint8_t inputs;
    uint8_t target_stop_id;
    uint16_t motor_current_ma;
    int16_t velocity_raw; /* 0.1 mm/s, positive up */
    uint8_t faults_f01_f08;
    uint8_t aux_flags;
} oamr_lift_status2_t;

typedef struct {
    uint16_t code;
    uint8_t error_register;
    uint8_t vendor[5];
} oamr_lift_emcy_t;

typedef struct {
    uint32_t status_frames;
    uint32_t status2_frames;
    uint32_t emcy_frames;
    uint32_t heartbeat_frames;
    uint32_t malformed_frames;
    uint32_t counter_gaps;     /* TPDO1 status_counter jumped by more than the limit */
    uint32_t heartbeat_losses; /* OK -> LOST transitions */
    uint32_t bootups;          /* boot-up messages seen */
} oamr_lift_counters_t;

/* Bounded NMT start of the lift node (OAMR_LIFT_NODE_NMT_START). Pure state;
 * the caller sends the frame. */
typedef struct {
    bool enabled;
    bool armed;          /* node announced boot-up or PRE-OPERATIONAL */
    uint8_t tries;       /* starts sent since armed */
    uint64_t last_try_us;
    uint32_t starts_sent;
} oamr_lift_nmt_start_t;

typedef struct {
    oamr_lift_link_config_t config;
    bool configured;
    oamr_lift_link_state_t link;
    uint8_t nmt_state;
    uint64_t last_heartbeat_us;
    bool status_valid;
    bool counter_in_sync;
    uint8_t resync_left;
    oamr_lift_status_t status;
    uint64_t status_us;
    bool status2_valid;
    oamr_lift_status2_t status2;
    uint64_t status2_us;
    bool emcy_seen;
    oamr_lift_emcy_t last_emcy;
    oamr_lift_counters_t counters;
    oamr_lift_nmt_start_t nmt_start;
} oamr_lift_link_t;

bool oamr_lift_link_config_valid(const oamr_lift_link_config_t *config);
/* Returns false and leaves the link unconfigured (everything UNKNOWN) if the
 * configuration is invalid. */
bool oamr_lift_link_init(oamr_lift_link_t *link, const oamr_lift_link_config_t *config);
oamr_lift_rx_t oamr_lift_link_rx(oamr_lift_link_t *link, const oamr_can_frame_t *frame,
                                 uint64_t now_us);
/* Advance the heartbeat supervision; call every control loop. */
void oamr_lift_link_poll(oamr_lift_link_t *link, uint64_t now_us);
/* True if the lift status may be reported as current: link OK, counter in
 * sync and a TPDO1 decoded since the link came up. */
bool oamr_lift_link_status_usable(const oamr_lift_link_t *link);

/* Enable the bounded NMT start (off after init). */
void oamr_lift_link_enable_nmt_start(oamr_lift_link_t *link, bool enabled);
/* Called every control loop after rx and poll. True with *out set to the NMT
 * start for node 0x10 when one is due: enabled, link OK, the last heartbeat
 * is boot-up or PRE-OPERATIONAL, fewer than OAMR_LIFT_NMT_START_MAX_TRIES
 * since the node entered that state, and OAMR_LIFT_NMT_START_RETRY_US since
 * the previous one. Counts the start as sent. */
bool oamr_lift_link_nmt_start_due(oamr_lift_link_t *link, uint64_t now_us,
                                  oamr_can_frame_t *out);
/* NMT "start remote node" for the lift node only: 0x000 [01 10]. */
void oamr_lift_encode_nmt_start(oamr_can_frame_t *out);

/* Pure codecs. Decoders return false on a wrong DLC or an out-of-range value. */
bool oamr_lift_decode_status(const uint8_t *data, uint8_t dlc, oamr_lift_status_t *out);
bool oamr_lift_decode_status2(const uint8_t *data, uint8_t dlc, oamr_lift_status2_t *out);
bool oamr_lift_decode_emcy(const uint8_t *data, uint8_t dlc, oamr_lift_emcy_t *out);

/* RPDO1 LiftCommand. stop_id 0..2 for MOVE_TO_STOP; for other ops any value
 * is sent as given (part of the content compare on the node). Lane H only. */
bool oamr_lift_encode_command(uint8_t seq, oamr_lift_op_t op, uint8_t stop_id,
                              oamr_can_frame_t *out);
/* RPDO2 AuxCommand: head light on/off, dim level 0..100 %, Getac enable. */
bool oamr_lift_encode_aux(bool head_light_on, uint8_t dim_percent, bool getac_enable,
                          oamr_can_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_LIFT_LINK_H */

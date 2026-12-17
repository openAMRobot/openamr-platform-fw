/* SPDX-License-Identifier: MIT */
#ifndef BOARD_DRIVE_H
#define BOARD_DRIVE_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The ZLAC8015D on CAN1, step 2.2 part A: boot configuration and nothing else. At boot (board_drive_init) the backend of #95
 * (firmware/drive/zltech_canopen) reads the pinned table and the board entries by SDO, enters the drive into pre-operational
 * if needed, writes what differs and has an owner value (2000h, 1017h, 2027h:03/:04, the PDO map: the RAM of the drive; never
 * the store object 2010h), reads each back, reads the whole table again, starts the drive's NMT (so that its heartbeat and
 * feedback PDOs run) and then STAYS DISABLED: no controlword, no target, no CiA 402 enable exists in this step. Any mismatch,
 * abort, timeout or a lost heartbeat latches a named fault (board_drive_record.fault) and the drive stays disabled.
 *
 * board_drive_record is the boot record, readable by symbol (a debugger, the Renode tests; SWO or a host log later): the
 * settings in use at boot and the progress. All fields are 32 bit, in this order (the tests read them by offset).
 */
#define BOARD_DRIVE_RECORD_MAGIC UINT32_C(0x5A4C4143) /* "ZLAC" */
#define BOARD_DRIVE_RECORD_VERSION UINT32_C(1)

typedef enum {
  BOARD_DRIVE_STATE_STARTING = 0,
  BOARD_DRIVE_STATE_CONFIGURING = 1,
  BOARD_DRIVE_STATE_CONFIGURED_DISABLED = 2, /* read-back all match, drive started (heartbeat alive), not enabled */
  BOARD_DRIVE_STATE_FAULT = 3
} board_drive_state_t;

typedef enum {
  BOARD_DRIVE_FAULT_NONE = 0,
  BOARD_DRIVE_FAULT_BACKEND_INIT = 1,      /* the configuration was refused by the backend */
  BOARD_DRIVE_FAULT_CAN_START = 2,         /* FDCAN1 did not start */
  BOARD_DRIVE_FAULT_SDO_ABORT = 3,         /* the drive aborted an SDO (abort code, first_bad) */
  BOARD_DRIVE_FAULT_SDO_TIMEOUT = 4,       /* no answer to an SDO request */
  BOARD_DRIVE_FAULT_READBACK_MISMATCH = 5, /* an object differs and the board has no value to write for it (first_bad, fail_read_value) */
  BOARD_DRIVE_FAULT_VERIFY = 6,            /* a written value did not read back */
  BOARD_DRIVE_FAULT_NMT_CONFIRM = 7,       /* the drive did not confirm pre-operational or operational */
  BOARD_DRIVE_FAULT_TX = 8,                /* a request could not be sent */
  BOARD_DRIVE_FAULT_STEPS = 9,             /* more writes than the sequence holds */
  BOARD_DRIVE_FAULT_HEARTBEAT_LOST = 10,   /* three missed drive heartbeats after the drive had been heard */
  BOARD_DRIVE_FAULT_BUS_OFF = 11,
  BOARD_DRIVE_FAULT_BLOCKED_FRAME = 12,    /* the frame guard refused a frame (2010h, 6040h or anything not allowed) */
  BOARD_DRIVE_FAULT_DRIVE_RESTARTED = 13   /* the drive sent its boot-up message after it had been configured: it lost its RAM settings */
} board_drive_fault_t;

/* enable_refused bits: why no enable would be given now. Part A has no enable at all. */
#define BOARD_DRIVE_REFUSED_RULINGS_OPEN 0x01U /* expected values of 2026h:03, 2030h:02/:07/:08 are placeholders (TODO(Evans)) */
#define BOARD_DRIVE_REFUSED_NOT_CONFIGURED 0x02U
#define BOARD_DRIVE_REFUSED_FAULT 0x04U
#define BOARD_DRIVE_REFUSED_NO_ENABLE_YET 0x08U /* the enable is part B */

typedef struct {
  uint32_t magic;
  uint32_t version;
  /* the settings in use at boot */
  uint32_t node_id;
  uint32_t comm_loss_ms;        /* 2000h */
  uint32_t heartbeat_period_ms; /* 1017h */
  uint32_t regen_3_dv;          /* 2027h:03, 0.1 V */
  uint32_t regen_4_dv;          /* 2027h:04, 0.1 V */
  uint32_t rulings_approved;
  /* progress */
  uint32_t state;
  uint32_t fault;       /* the current fault */
  uint32_t fault_first; /* the first fault since boot (latched) */
  uint32_t cfg_phase;   /* oamr_zlac_cfg_phase_t */
  uint32_t readback;    /* oamr_drive_readback_state_t */
  uint32_t first_bad;   /* index << 8 | sub-index of the object the fault is about */
  uint32_t fail_reason; /* OAMR_ZLAC_CFG_FAIL_* */
  uint32_t fail_abort_code;
  uint32_t fail_read_value;
  uint32_t heartbeat_class; /* oamr_co_hb_class_t */
  uint32_t nmt_state;       /* last heartbeat state (0xFF none) */
  uint32_t sdo_requests;    /* upload requests sent */
  uint32_t downloads_sent;
  uint32_t downloads_ok;
  uint32_t verify_ok;
  uint32_t nmt_start_sent;
  uint32_t nmt_preop_sent;
  uint32_t frames_sent;
  uint32_t tx_blocked;     /* frames refused by the guard */
  uint32_t tx_store_2010h; /* attempts to write 2010h (always 0) */
  uint32_t tx_controlword; /* attempts to write 6040h (always 0) */
  uint32_t enable_refused; /* BOARD_DRIVE_REFUSED_* */
  uint32_t polls;
  uint32_t fault_events; /* drive fault events taken from the backend */
} board_drive_record_t;

_Static_assert(sizeof(board_drive_record_t) == 128U, "the Renode tests read board_drive_record by offset");

extern board_drive_record_t board_drive_record;

/*
 * COMMISSIONING ONLY. Writes the drive's store object 2010h (its non-volatile memory) with the given value, once, when the drive is
 * configured, has no fault and is disabled. Nothing in the firmware calls this function: no boot path, no recovery path, no host
 * command (tests/host/base_io/test_image_rules.c fails if any source other than its own definition names it). It exists so that
 * storing the drive's settings is a separate act on explicit request, never a side effect; the first call belongs to a
 * commissioning build or a debugger session, after the owner has ruled what the drive's store command is (TODO(Evans)) and which
 * objects it keeps. The answer of the drive is not awaited. Returns false when it did not send.
 */
bool board_drive_commissioning_store(uint16_t value);
extern uint32_t board_drive_stores_2010h; /* how many times it sent: 0 in every image that is flashed */

/* After the clock and FDCAN1 init; starts the bus and the configuration. */
void board_drive_init(void);

/* Once per main-loop pass with the loop's time: frames in, state, the backend poll, the record. */
void board_drive_poll(uint64_t now_us);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_DRIVE_H */

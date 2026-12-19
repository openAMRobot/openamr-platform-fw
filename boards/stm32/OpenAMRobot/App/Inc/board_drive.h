/* SPDX-License-Identifier: MIT */
#ifndef BOARD_DRIVE_H
#define BOARD_DRIVE_H

#include "oamr/drive_backend.h"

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
#define BOARD_DRIVE_RECORD_VERSION UINT32_C(2)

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
  BOARD_DRIVE_FAULT_DRIVE_RESTARTED = 13,  /* the drive sent its boot-up message after it had been configured: it lost its RAM settings */
  BOARD_DRIVE_FAULT_HB_FALLBACK = 14,      /* 1017h written and verified (heartbeat fallback), no heartbeat within 3 periods */
  BOARD_DRIVE_FAULT_IDENTITY = 15,         /* the heartbeat fallback was wanted and 1018h:01 did not read as the expected device (abort, timeout or other value) */
  BOARD_DRIVE_FAULT_SIZE_MISMATCH = 16     /* an object came back with another data size than expected (the size of the expedited upload response) */
} board_drive_fault_t;

/* enable_refused bits: why no enable would be given now. Part A has no enable at all. */
#define BOARD_DRIVE_REFUSED_RULINGS_OPEN 0x01U /* expected values of 2026h:03, 2030h:02/:07/:08 are placeholders (TODO(Evans)) */
#define BOARD_DRIVE_REFUSED_NOT_CONFIGURED 0x02U
#define BOARD_DRIVE_REFUSED_FAULT 0x04U
/* 0x08 was "the enable is part B": retired. The enable and the reasons it is refused are the motion supervisor's (board_motion.h, OAMR_REJECT_*). */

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
  /* version 2 */
  uint32_t fault_first_object; /* index << 8 | sub-index of the object of the first fault since boot (0 when none or no object) */
  uint32_t fault_first_abort;  /* the abort code of the first fault */
  uint32_t sdo_timeouts;       /* requests of the read-back that timed out, retries included */
  uint32_t sdo_retries;        /* retries the read-back made */
  uint32_t readback_cycles;    /* complete passes over the table */
  uint32_t fault_count;        /* transitions into a fault since boot */
  uint32_t reserved[2];
} board_drive_record_t;

_Static_assert(sizeof(board_drive_record_t) == 160U, "the Renode tests read board_drive_record by offset");

/*
 * What the drive answered for EVERY object of the read-back table, by symbol, once per pass: the evidence of the first power-up (the owner
 * rules the placeholders from it). One entry per object, in the order of the table; board_drive_readback_count entries are valid.
 */
typedef struct {
  uint32_t key;        /* index << 8 | sub-index */
  uint32_t expected;   /* the value the board expects (0 for an object that is only reported, or whose ruling is open) */
  uint32_t value;      /* the value read (0 when there is no valid read) */
  uint32_t size;       /* the number of data bytes the drive stated (0 when there is no valid read) */
  uint32_t result;     /* oamr_zlac_pin_result_t: 0 none, 1 match, 2 mismatch, 3 size mismatch, 4 unverified, 5 pending, 6 reported */
  uint32_t abort_code; /* the abort code of the last read, 0 when none */
} board_drive_readback_t;

#define BOARD_DRIVE_READBACK_MAX 32U
extern board_drive_readback_t board_drive_readback[BOARD_DRIVE_READBACK_MAX];
extern uint32_t board_drive_readback_count;

extern board_drive_record_t board_drive_record;

/* The boot configuration is finished and the drive path has no fault: the drive is started and read back (what the supervisor asks before it enables). */
bool board_drive_configured(void);

/* The named fault of the drive path now (board_drive_fault_t, 0 = none). */
uint32_t board_drive_fault(void);

/* After the clock and FDCAN1 init; starts the bus and the configuration. */
void board_drive_init(void);

/* Once per main-loop pass with the loop's time: frames in, state, the backend poll, the record. */
void board_drive_poll(uint64_t now_us);

/*
 * The wheel feedback of both wheels (valid, speed in rad/s robot-forward, age) as the backend holds it at now_us, for the lift permit (lane H,
 * Phase 3): false before the drive path has started. A read only: it changes nothing.
 */
bool board_drive_wheel_feedback(uint64_t now_us, oamr_drive_wheel_feedback_t *left, oamr_drive_wheel_feedback_t *right);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_DRIVE_H */

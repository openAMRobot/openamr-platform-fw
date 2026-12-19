/* SPDX-License-Identifier: MIT */
#include "board_drive_cfg.h"

#include "oamr_drive_config.h"

#include <stddef.h>
#include <string.h>

#define EXPECT_MASK 0xFFFFu /* the board objects are 2 bytes (OAMR_ZLAC_OBJECT_SIZE) */

_Static_assert(OAMR_ZLAC_OBJECT_SIZE == 2u, "the masks below are for 2-byte objects");

/*
 * Entries that replace PENDING entries of the pinned table (an entry with the same index and sub-index replaces it) or are
 * appended (2027h:03/:04, 2030h:07/:08). write = true means the board writes the value when the drive differs (RAM of the drive,
 * read back after each write); write = false means read and compare only: a mismatch stays disabled (NOT_WRITABLE, named
 * fault with the index and the value read).
 */
static const oamr_zlac_pin_t extra[] = {
    {0x2000u, 0x00u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_COMM_LOSS_MS, OAMR_ZLAC_PIN_COMPARE, "comm_loss_ms",
     "owner: 2000h set to 200 to 300 ms, default 250; D-24 (platform-fw #68)", true},
    {0x1017u, 0x00u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_HEARTBEAT_PERIOD_MS, OAMR_ZLAC_PIN_COMPARE, "heartbeat_ms",
     "milliseconds, U16 (CiA 301); D-24 (platform-fw #68) proposes 100 ms, routine V1.07 p.27", true},
    {0x6041u, 0x00u, OAMR_ZLAC_OBJECT_SIZE, 0u, 0u, OAMR_ZLAC_PIN_COMPARE, "statusword_width",
     "width only: U16 in routine V1.07 p.41, V4.2 unconfirmed (TODO(Evans))", false},
    {0x2026u, 0x05u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_SPEED_RESOLUTION_EXPECTED, OAMR_ZLAC_PIN_COMPARE,
     "speed_resolution_05", "D-24 (platform-fw #68): must read 1; routine V1.07 p.36 (sub-index :05 or :06 is open)", false},
    {0x2026u, 0x06u, 0u, 0u, 0u, OAMR_ZLAC_PIN_REPORT, "speed_resolution_06",
     "read and reported only: p.36 calls :06 the velocity overshoot, the revision list the resolution", false},
    {0x2026u, 0x03u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_X0_STOP_REACTION_EXPECTED, OAMR_ZLAC_PIN_COMPARE,
     "x0_stop_reaction", "PLACEHOLDER, TODO(Evans): I/O emergency stop mode, routine V1.07 p.36", false},
    {0x2030u, 0x02u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_X0_FUNCTION_EXPECTED, OAMR_ZLAC_PIN_COMPARE, "x0_function",
     "PLACEHOLDER, TODO(Evans): X0 function (9 = emergency stop), routine V1.07 p.38", false},
    {0x2027u, 0x03u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_REGEN_3_DV, OAMR_ZLAC_PIN_COMPARE, "regen_3_dv",
     "switch-on (opening) regen threshold, 0.1 V: trial 286, H-06b, final value Evans's; CMake OAMR_ZLAC_REGEN_3_DV", true},
    {0x2027u, 0x04u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_REGEN_4_DV, OAMR_ZLAC_PIN_COMPARE, "regen_4_dv",
     "switch-off (closing) regen threshold, 0.1 V: trial 282, H-06b, final value Evans's; CMake OAMR_ZLAC_REGEN_4_DV", true},
    {0x2030u, 0x07u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_J3_FUNCTION_7_EXPECTED, OAMR_ZLAC_PIN_COMPARE,
     "j3_function_7", "PLACEHOLDER, TODO(Evans): configures the J3 brake output; the ZLAC documents contradict each other", false},
    {0x2030u, 0x08u, OAMR_ZLAC_OBJECT_SIZE, EXPECT_MASK, OAMR_ZLAC_J3_FUNCTION_8_EXPECTED, OAMR_ZLAC_PIN_COMPARE,
     "j3_function_8", "PLACEHOLDER, TODO(Evans): configures the J3 brake output; the ZLAC documents contradict each other", false},
};

const oamr_zlac_pin_t *board_drive_extra_pins(uint8_t *count)
{
  if (count != NULL)
  {
    *count = (uint8_t)(sizeof(extra) / sizeof(extra[0]));
  }
  return extra;
}

void board_drive_cfg_fill(oamr_zlac_config_t *cfg, oamr_co_send_fn send, void *send_ctx, uint64_t (*submission_us)(void *ctx),
                          bool (*ordered_tx_ready)(void *ctx))
{
  (void)memset(cfg, 0, sizeof(*cfg));
  cfg->node_id = OAMR_ZLAC_NODE_ID;
  cfg->left_sign = OAMR_WHEEL_LEFT_SIGN;   /* TODO(Evans): bench */
  cfg->right_sign = OAMR_WHEEL_RIGHT_SIGN; /* TODO(Evans): bench */
  cfg->units.target_divisor = OAMR_ZLAC_SPEED_RESOLUTION_EXPECTED; /* 2026h:05 reads 1 (compared at boot) */
  cfg->units.feedback_divisor = 10u;                               /* 606Ch is 0.1 r/min */
  cfg->units.max_target_rpm = OAMR_ZLAC_MAX_TARGET_RPM;
  cfg->sdo_timeout_us = OAMR_ZLAC_SDO_TIMEOUT_US;
  cfg->sdo_retries = OAMR_ZLAC_SDO_RETRIES;
  cfg->sdo_late_guard_us = OAMR_ZLAC_SDO_LATE_GUARD_US;
  cfg->readback_min_interval_us = OAMR_ZLAC_READBACK_PAUSE_US;
  cfg->readback_max_age_us = OAMR_ZLAC_READBACK_MAX_AGE_US;
  cfg->heartbeat_timeout_us = OAMR_ZLAC_HEARTBEAT_TIMEOUT_US;
  cfg->feedback_max_age_us = OAMR_ZLAC_FEEDBACK_MAX_AGE_US;
  cfg->max_feedback_rpm = OAMR_ZLAC_MAX_FEEDBACK_RPM;
  cfg->send = send;
  cfg->send_ctx = send_ctx;
  cfg->submission_us = submission_us;
  cfg->ordered_tx_ready = ordered_tx_ready;
  cfg->heartbeat_fallback = true; /* owner, 17 Dec: only after 1018h confirms the device, 1017h to RAM, the heartbeat within 3 periods */
  cfg->heartbeat_fallback_ms = OAMR_ZLAC_HEARTBEAT_PERIOD_MS;
  cfg->configure_drive = true;
  cfg->start_drive_nmt = true;
  cfg->extra_pins = extra;
  cfg->n_extra_pins = (uint8_t)(sizeof(extra) / sizeof(extra[0]));
}

bool board_drive_controlword_allowed(uint16_t controlword)
{
  return controlword == 0x0000u || controlword == 0x0002u || controlword == 0x0006u || controlword == 0x0007u || controlword == 0x000Fu || controlword == 0x0080u;
}

bool board_drive_controlword_frame(oamr_co_frame_t *frame, uint8_t node, uint16_t controlword)
{
  if (frame == NULL || !board_drive_controlword_allowed(controlword))
  {
    return false;
  }
  (void)memset(frame, 0, sizeof(*frame));
  frame->id = 0x600u + (uint32_t)node;
  frame->dlc = 8u;
  frame->data[0] = 0x2Bu; /* expedited download, two bytes */
  frame->data[1] = 0x40u; /* 6040h */
  frame->data[2] = 0x60u;
  frame->data[3] = 0x00u;
  frame->data[4] = (uint8_t)(controlword & 0xFFu);
  frame->data[5] = (uint8_t)(controlword >> 8);
  return true;
}

board_drive_frame_class_t board_drive_frame_class(const oamr_co_frame_t *frame, const oamr_zlac_pin_t *pins, uint8_t n_pins,
                                                  uint8_t node, bool targets_permitted)
{
  uint8_t i;
  uint16_t index;
  uint8_t sub;

  if (frame == NULL || frame->extended || frame->dlc > 8u)
  {
    return BOARD_DRIVE_FRAME_BLOCKED;
  }
  if (frame->id == 0x000u)
  {
    return (frame->dlc == 2u && frame->data[1] == node && (frame->data[0] == 0x01u || frame->data[0] == 0x80u))
               ? BOARD_DRIVE_FRAME_ALLOWED
               : BOARD_DRIVE_FRAME_BLOCKED;
  }
  if (frame->id == (0x300u + (uint32_t)node) && frame->dlc == 8u)
  {
    /* The velocity RPDO: 60FFh:01 and :02, two 32-bit targets. Zero is always allowed (that is what a disabled drive path sends). */
    uint8_t k;
    bool zero = true;

    for (k = 0u; k < 8u; ++k)
    {
      zero = zero && (frame->data[k] == 0u);
    }
    return (zero || targets_permitted) ? BOARD_DRIVE_FRAME_ALLOWED : BOARD_DRIVE_FRAME_BLOCKED;
  }
  if (frame->id != (0x600u + (uint32_t)node) || frame->dlc != 8u)
  {
    return BOARD_DRIVE_FRAME_BLOCKED;
  }
  index = (uint16_t)(frame->data[1] | (frame->data[2] << 8));
  sub = frame->data[3];
  if (frame->data[0] == 0x40u)
  {
    return BOARD_DRIVE_FRAME_ALLOWED; /* an upload request reads, whatever the object */
  }
  if ((frame->data[0] & 0xE3u) != 0x23u)
  {
    return BOARD_DRIVE_FRAME_BLOCKED; /* not an expedited download */
  }
  if (index == 0x2010u)
  {
    return BOARD_DRIVE_FRAME_BLOCKED_STORE_2010H;
  }
  if (index == 0x6040u)
  {
    return BOARD_DRIVE_FRAME_BLOCKED_CONTROLWORD;
  }
  for (i = 0u; i < n_pins; ++i)
  {
    if (pins[i].index == index && pins[i].subindex == sub && pins[i].write)
    {
      return BOARD_DRIVE_FRAME_ALLOWED;
    }
  }
  return BOARD_DRIVE_FRAME_BLOCKED;
}

board_drive_fault_t board_drive_classify_fault(const oamr_zlac_backend_t *b, bool configured_once, bool bus_off,
                                               uint32_t tx_blocked, uint16_t *first_index, uint8_t *first_sub,
                                               uint32_t *abort_code)
{
  const oamr_zlac_cfg_state_t *c = &b->cfgseq;

  *first_index = 0u;
  *first_sub = 0u;
  *abort_code = 0u;
  if (c->phase == OAMR_ZLAC_CFG_FAILED || c->phase == OAMR_ZLAC_CFG_START_TIMEOUT)
  {
    *first_index = c->fail_index;
    *first_sub = c->fail_subindex;
    *abort_code = c->fail_abort_code;
    switch (c->fail_reason)
    {
    case OAMR_ZLAC_CFG_FAIL_ABORT:
      return BOARD_DRIVE_FAULT_SDO_ABORT;
    case OAMR_ZLAC_CFG_FAIL_TIMEOUT:
      return BOARD_DRIVE_FAULT_SDO_TIMEOUT;
    case OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE:
    {
      /* An object without an owner value differs, or the drive stated another data size than the expected one (CiA 301 expedited upload:
       * the e, s and n bits of the command specifier): the size is checked on every read-back. */
      uint8_t i;
      for (i = 0u; i < b->n_pins; ++i)
      {
        if (b->pins[i].index == c->fail_index && b->pins[i].subindex == c->fail_subindex &&
            b->pin_reports[i].result == OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH)
        {
          return BOARD_DRIVE_FAULT_SIZE_MISMATCH;
        }
      }
      return BOARD_DRIVE_FAULT_READBACK_MISMATCH;
    }
    case OAMR_ZLAC_CFG_FAIL_VERIFY:
      return BOARD_DRIVE_FAULT_VERIFY;
    case OAMR_ZLAC_CFG_FAIL_START_CONFIRM:
    case OAMR_ZLAC_CFG_FAIL_PREOP_CONFIRM:
      return BOARD_DRIVE_FAULT_NMT_CONFIRM;
    case OAMR_ZLAC_CFG_FAIL_STEPS:
      return BOARD_DRIVE_FAULT_STEPS;
    case OAMR_ZLAC_CFG_FAIL_IDENTITY:
    {
      /* The identity read did not give the expected device: the abort code of that read, if the drive aborted it. */
      uint8_t i;
      for (i = 0u; i < b->n_pins; ++i)
      {
        if (b->pins[i].index == 0x1018u && b->pins[i].subindex == 1u)
        {
          *abort_code = b->pin_reports[i].abort_code;
        }
      }
      return BOARD_DRIVE_FAULT_IDENTITY;
    }
    case OAMR_ZLAC_CFG_FAIL_HB_FALLBACK:
      return BOARD_DRIVE_FAULT_HB_FALLBACK;
    case OAMR_ZLAC_CFG_FAIL_TX:
    default:
      return BOARD_DRIVE_FAULT_TX;
    }
  }
  if (c->phase == OAMR_ZLAC_CFG_HELD)
  {
    /* The backend saw the drive restart (its boot-up message) or the bus recover: it reads and reports, writes nothing and
     * starts nothing until a deliberate reconfigure. */
    return BOARD_DRIVE_FAULT_DRIVE_RESTARTED;
  }
  if (bus_off)
  {
    return BOARD_DRIVE_FAULT_BUS_OFF;
  }
  if (tx_blocked != 0u)
  {
    return BOARD_DRIVE_FAULT_BLOCKED_FRAME;
  }
  /* A drive that has not been heard yet is not "lost": the unanswered requests above name that case. */
  if (configured_once && b->hb.seen && b->hb_class == OAMR_CO_HB_LOST)
  {
    return BOARD_DRIVE_FAULT_HEARTBEAT_LOST;
  }
  /* After the configuration the read-back goes on: an object that now differs, or states another size, is a fault. */
  if (configured_once && b->readback == OAMR_DRIVE_READBACK_MISMATCH && b->first_bad < b->n_pins)
  {
    *first_index = b->pins[b->first_bad].index;
    *first_sub = b->pins[b->first_bad].subindex;
    return (b->pin_reports[b->first_bad].result == OAMR_ZLAC_PIN_RESULT_SIZE_MISMATCH) ? BOARD_DRIVE_FAULT_SIZE_MISMATCH
                                                                                       : BOARD_DRIVE_FAULT_READBACK_MISMATCH;
  }
  /* A full read-back cycle is complete and an object could not be read: aborted by the drive (the abort code is in the pin report) or not answered
   * after the request and its retries. This is named whatever the aggregate state of the read-back is (a mismatch elsewhere does not hide it). */
  if (b->sched.cycles > 0u)
  {
    uint8_t i;

    for (i = 0u; i < b->n_pins; ++i)
    {
      if (b->pin_reports[i].result == OAMR_ZLAC_PIN_RESULT_UNVERIFIED)
      {
        *first_index = b->pins[i].index;
        *first_sub = b->pins[i].subindex;
        *abort_code = b->pin_reports[i].abort_code;
        return (*abort_code != 0u) ? BOARD_DRIVE_FAULT_SDO_ABORT : BOARD_DRIVE_FAULT_SDO_TIMEOUT;
      }
    }
  }
  /* A full read-back cycle is complete and an object could not be read: aborted by the drive, or no answer. */
  if (b->readback == OAMR_DRIVE_READBACK_UNVERIFIED && b->first_bad < b->n_pins)
  {
    *first_index = b->pins[b->first_bad].index;
    *first_sub = b->pins[b->first_bad].subindex;
    *abort_code = b->pin_reports[b->first_bad].abort_code;
    return (*abort_code != 0u) ? BOARD_DRIVE_FAULT_SDO_ABORT : BOARD_DRIVE_FAULT_SDO_TIMEOUT;
  }
  return BOARD_DRIVE_FAULT_NONE;
}

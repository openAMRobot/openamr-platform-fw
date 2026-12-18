/* SPDX-License-Identifier: MIT */
/*
 * The board's configuration of the ZLAC backend (boards/stm32/OpenAMRobot/App/Src/board_drive_cfg.c) against a simulated
 * drive: the boot sequence with the board's own entry list reaches "configured" and writes only the RAM objects with an owner
 * value (2000h, 1017h, 2027h:03/:04, the PDO map), never 2010h (the store) and never the controlword 6040h; a wrong
 * read-only object, an abort, a drive that does not keep a write and a silent drive each leave the drive not configured with
 * the named fault. The frame guard that sits between the backend and CAN1 is tested alone and in the sequence (it must not
 * block anything the sequence needs).
 */
#include "test_harness.h"

#include "board_drive_cfg.h"
#include "oamr_drive_config.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_TRACE 4000u

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint8_t size;
  uint32_t value;
} od_entry_t;

static od_entry_t od[96];
static unsigned n_od;
static oamr_co_frame_t trace[MAX_TRACE];
static unsigned n_trace;
static oamr_co_frame_t answer;
static bool have_answer;
static uint8_t nmt_state;
static unsigned downloads_2010;
static unsigned downloads_6040;
static unsigned guard_blocked;
static bool drive_silent;
static bool configured_once_flag;
static uint16_t ignore_write_index;
static uint8_t ignore_write_sub;
static uint16_t abort_write_index;
static uint8_t abort_write_sub;
static uint16_t size_index;   /* the drive states another data size for this object in its upload response */
static uint8_t size_sub;
static uint8_t size_stated;
static uint16_t drop_index;   /* the drive acts on a request for this object and its reply is lost, drop_count times */
static uint8_t drop_sub;
static unsigned drop_count;
static bool drop_downloads; /* the lost replies are those of downloads (else of uploads) */

static od_entry_t *od_find(uint16_t index, uint8_t sub) {
  unsigned i;
  for (i = 0; i < n_od; ++i) {
    if (od[i].index == index && od[i].sub == sub) {
      return &od[i];
    }
  }
  return NULL;
}

static void od_set(uint16_t index, uint8_t sub, uint8_t size, uint32_t value) {
  od_entry_t *e = od_find(index, sub);
  if (e == NULL) {
    e = &od[n_od++];
    e->index = index;
    e->sub = sub;
  }
  e->size = size;
  e->value = value;
}

static void put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static oamr_zlac_backend_t zb;
static uint64_t now;
static uint64_t last_heartbeat_us;

/* The send path of the board: the guard, then the (simulated) CAN1 controller and drive. */
static bool model_send(void *ctx, const oamr_co_frame_t *f) {
  (void)ctx;
  if (board_drive_frame_class(f, zb.pins, zb.n_pins, NODE, false) != BOARD_DRIVE_FRAME_ALLOWED) {
    guard_blocked++;
    return false;
  }
  if (n_trace < MAX_TRACE) {
    trace[n_trace++] = *f;
  }
  if (f->id == 0x000u && f->dlc == 2u && f->data[1] == NODE) {
    nmt_state = (f->data[0] == 0x01u) ? 0x05u : 0x7Fu;
    return true;
  }
  if (f->id != 0x600u + NODE || drive_silent) {
    return true;
  }
  {
    uint16_t index = (uint16_t)(f->data[1] | (f->data[2] << 8));
    uint8_t sub = f->data[3];
    od_entry_t *e = od_find(index, sub);
    (void)memset(&answer, 0, sizeof(answer));
    answer.id = 0x580u + NODE;
    answer.dlc = 8u;
    have_answer = true;
    answer.data[1] = f->data[1];
    answer.data[2] = f->data[2];
    answer.data[3] = sub;
    if (e == NULL) {
      answer.data[0] = 0x80u;
      put32(&answer.data[4], 0x06020000u);
    } else if (f->data[0] == 0x40u) {
      uint8_t stated = (index == size_index && sub == size_sub && size_stated != 0u) ? size_stated : (uint8_t)e->size;
      answer.data[0] = (uint8_t)(0x43u | ((4u - stated) << 2));
      put32(&answer.data[4], stated >= 4u ? e->value : (e->value & ((1u << (8u * stated)) - 1u)));
    } else if ((f->data[0] & 0xE3u) == 0x23u) {
      uint8_t size = (uint8_t)(4u - ((f->data[0] >> 2) & 3u));
      if (index == 0x2010u) {
        downloads_2010++;
      }
      if (index == 0x6040u) {
        downloads_6040++;
      }
      if (index == abort_write_index && sub == abort_write_sub) {
        answer.data[0] = 0x80u;
        put32(&answer.data[4], 0x06010002u); /* attempt to write a read-only object */
      } else if (size != e->size) {
        answer.data[0] = 0x80u;
        put32(&answer.data[4], 0x06070010u);
      } else {
        if (!(index == ignore_write_index && sub == ignore_write_sub)) {
          e->value = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) |
                     ((uint32_t)f->data[7] << 24);
        }
        answer.data[0] = 0x60u;
      }
    }
    if (index == drop_index && sub == drop_sub && drop_count > 0u && have_answer && drop_downloads == ((f->data[0] & 0xE3u) == 0x23u)) {
      drop_count--;
      have_answer = false; /* the reply is lost on the bus */
    }
  }
  return true;
}

static uint64_t submission(void *ctx) {
  (void)ctx;
  return now;
}

static bool tx_ready(void *ctx) {
  (void)ctx;
  return true;
}

/* A drive as it comes from the factory except for the read-only objects, which hold the board's expected values: what the
 * board writes (comm loss, heartbeat, regen thresholds, the PDO map) starts at 0. */
static void od_drive(void) {
  uint8_t n = 0;
  uint8_t ne = 0;
  const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
  const oamr_zlac_pin_t *x = board_drive_extra_pins(&ne);
  uint8_t i;
  n_od = 0;
  for (i = 0; i < n; ++i) {
    if (t[i].kind == OAMR_ZLAC_PIN_COMPARE) {
      od_set(t[i].index, t[i].subindex, t[i].size, t[i].write ? 0u : t[i].expected);
    }
  }
  for (i = 0; i < ne; ++i) {
    od_set(x[i].index, x[i].subindex, x[i].size == 0u ? 2u : x[i].size, x[i].write ? 0u : x[i].expected);
  }
  od_set(0x2010u, 0u, 2u, 0u);
  od_set(0x6040u, 0u, 2u, 0u);
}

static void heartbeat(void) {
  oamr_co_frame_t hb;
  if (drive_silent) {
    return; /* a drive that is off sends nothing, not even a heartbeat */
  }
  (void)memset(&hb, 0, sizeof(hb));
  hb.id = 0x700u + NODE;
  hb.dlc = 1u;
  hb.data[0] = nmt_state;
  last_heartbeat_us = now;
  (void)oamr_zlac_backend_on_frame(&zb, &hb, now);
}

/* The drive answers one millisecond after the request (an answer inside the late guard of a retry would be taken for the answer of the lost request). */
static void run_ms(unsigned ms) {
  unsigned t;
  for (t = 0; t < ms; ++t) {
    now += 1000u;
    if (have_answer) {
      have_answer = false;
      (void)oamr_zlac_backend_on_frame(&zb, &answer, now);
    }
    if (!drive_silent && t % 100u == 0u) {
      heartbeat();
    }
    (void)oamr_zlac_backend_ops.poll(&zb, now);
  }
}

static void reset(void) {
  n_trace = 0;
  have_answer = false;
  nmt_state = 0x05u;
  downloads_2010 = 0;
  downloads_6040 = 0;
  guard_blocked = 0;
  configured_once_flag = false;
  drive_silent = false;
  ignore_write_index = 0;
  ignore_write_sub = 0;
  abort_write_index = 0;
  abort_write_sub = 0;
  size_index = 0;
  size_sub = 0;
  size_stated = 0;
  drop_index = 0;
  drop_sub = 0;
  drop_count = 0;
  drop_downloads = false;
  now = 1000u;
  od_drive();
}

static unsigned count_downloads_of(uint16_t index) {
  unsigned i;
  unsigned n = 0;
  for (i = 0; i < n_trace; ++i) {
    if (trace[i].id == 0x600u + NODE && (trace[i].data[0] & 0xE3u) == 0x23u &&
        (uint16_t)(trace[i].data[1] | (trace[i].data[2] << 8)) == index) {
      n++;
    }
  }
  return n;
}

static board_drive_fault_t fault_now(uint16_t *index, uint8_t *sub, uint32_t *abort_code) {
  if (zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL) {
    configured_once_flag = true;
  }
  return board_drive_classify_fault(&zb, configured_once_flag, false, 0u, index, sub, abort_code);
}

static void start(void) {
  oamr_zlac_config_t c;
  board_drive_cfg_fill(&c, model_send, NULL, submission, tx_ready);
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
  heartbeat();
}

static void run_until_done(unsigned max_ms) {
  unsigned t;
  for (t = 0; t < max_ms && zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL && zb.cfgseq.phase != OAMR_ZLAC_CFG_FAILED &&
              zb.cfgseq.phase != OAMR_ZLAC_CFG_START_TIMEOUT;
       t += 10u) {
    run_ms(10u);
  }
}

static void test_the_board_list_replaces_every_pending_entry(void) {
  oamr_zlac_config_t c;
  uint8_t n = 0;
  uint8_t i;
  unsigned pending = 0;

  (void)oamr_zlac_pinned_table(&n);
  reset();
  board_drive_cfg_fill(&c, model_send, NULL, submission, tx_ready);
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(zb.n_pins == (uint8_t)(n + 4u)); /* 2027h:03/:04 and 2030h:07/:08 are appended */
  for (i = 0; i < zb.n_pins; ++i) {
    if (zb.pins[i].kind == OAMR_ZLAC_PIN_PENDING) {
      pending++;
    }
  }
  CHECK(pending == 0u);
  CHECK(c.configure_drive && c.start_drive_nmt);
}

/* The contract of the core's poll that the board's glue must keep: the time handed to poll() is never earlier than a time that the board's own clock has
 * already returned to the backend (submission_us). The NMT start is stamped with the live clock when it is sent; a poll in the same pass with the time of
 * the start of the pass makes "now - submitted" wrap, and the wait for the confirmation of the start ends at once (START_TIMEOUT, fault 7). The drive
 * control of #95 polls the backend again from its tick, so the board hands it the clock as it is then (board_drive_poll, part B). */
static void test_a_poll_with_a_time_earlier_than_the_nmt_submission_ends_the_wait(void) {
  unsigned t;

  reset();
  start();
  for (t = 0; t < 20000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_START_SUBMITTED; ++t) {
    run_ms(1u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_SUBMITTED);
  (void)oamr_zlac_backend_ops.poll(&zb, now - 50u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_TIMEOUT);
  reset();
  start();
  for (t = 0; t < 20000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_START_SUBMITTED; ++t) {
    run_ms(1u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_SUBMITTED);
  (void)oamr_zlac_backend_ops.poll(&zb, now); /* the same instant again: not earlier */
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_SUBMITTED);
  run_until_done(2000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
}

static void test_the_boot_sequence_reaches_configured_and_never_enables(void) {
  uint16_t fi = 0;
  uint8_t fs = 0;
  uint32_t fa = 0;
  unsigned i;

  reset();
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MATCH);
  CHECK(fault_now(&fi, &fs, &fa) == BOARD_DRIVE_FAULT_NONE);
  CHECK(od_find(0x2000u, 0u)->value == OAMR_ZLAC_COMM_LOSS_MS);
  CHECK(od_find(0x1017u, 0u)->value == OAMR_ZLAC_HEARTBEAT_PERIOD_MS);
  CHECK(od_find(0x2027u, 3u)->value == OAMR_ZLAC_REGEN_3_DV && od_find(0x2027u, 4u)->value == OAMR_ZLAC_REGEN_4_DV);
  CHECK(count_downloads_of(0x2000u) == 1u && count_downloads_of(0x2027u) == 2u && count_downloads_of(0x1017u) == 1u);
  /* The objects that are only read back are never written. */
  CHECK(count_downloads_of(0x2030u) == 0u && count_downloads_of(0x2026u) == 0u && count_downloads_of(0x6041u) == 0u);
  /* Never the store, never a controlword, never a velocity target, never an RPDO. */
  CHECK(count_downloads_of(0x2010u) == 0u && downloads_2010 == 0u);
  CHECK(count_downloads_of(0x6040u) == 0u && downloads_6040 == 0u);
  CHECK(count_downloads_of(0x60FFu) == 0u);
  CHECK(guard_blocked == 0u); /* the guard blocks nothing that the sequence needs */
  CHECK(zb.cfgseq.nmt_start_sent == 1u);
  for (i = 0; i < n_trace; ++i) {
    CHECK(trace[i].id == 0x000u || trace[i].id == 0x600u + NODE); /* NMT and SDO only: no PDO, no SYNC */
  }
}

static void test_a_wrong_read_only_object_keeps_it_disabled(void) {
  uint16_t fi = 0;
  uint8_t fs = 0;
  uint32_t fa = 0;

  reset();
  od_find(0x2030u, 8u)->value = 5u;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE);
  CHECK(zb.cfgseq.fail_index == 0x2030u && zb.cfgseq.fail_subindex == 8u && zb.cfgseq.fail_read_value == 5u);
  CHECK(od_find(0x2030u, 8u)->value == 5u);
  CHECK(fault_now(&fi, &fs, &fa) == BOARD_DRIVE_FAULT_READBACK_MISMATCH && fi == 0x2030u && fs == 8u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_an_abort_keeps_it_disabled(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;
  unsigned i;

  reset();
  for (i = 0; i < n_od; ++i) { /* the drive has no 2026h:03: it aborts the read (object does not exist) */
    if (od[i].index == 0x2026u && od[i].sub == 3u) {
      od[i].index = 0x2FFFu;
    }
  }
  start();
  run_until_done(5000u);
  CHECK(zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_UNVERIFIED);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SDO_ABORT);
  CHECK(index == 0x2026u && sub == 3u && abort_code == 0x06020000u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_an_abort_of_a_write_is_named(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  reset();
  abort_write_index = 0x2000u; /* the drive refuses the write of the communication power-down time */
  abort_write_sub = 0u;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SDO_ABORT);
  CHECK(index == 0x2000u && sub == 0u && abort_code == 0x06010002u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_a_write_that_is_not_kept_keeps_it_disabled(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  reset();
  ignore_write_index = 0x2027u; /* the drive accepts the write and keeps the old value */
  ignore_write_sub = 3u;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_VERIFY);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_VERIFY && index == 0x2027u && sub == 3u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
}

static void test_a_silent_drive_is_not_configured(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  reset();
  drive_silent = true;
  start();
  run_until_done(30000u);
  CHECK(zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_UNVERIFIED);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SDO_TIMEOUT);
  CHECK(abort_code == 0u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u && count_downloads_of(0x2000u) == 0u);
}

static void test_a_lost_heartbeat_is_named_after_three_periods(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  reset();
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_NONE);
  drive_silent = true; /* the drive stops: heartbeats and answers */
  while (now - last_heartbeat_us < 299000u) {
    run_ms(1u);
  }
  CHECK(zb.hb_class != OAMR_CO_HB_LOST); /* 299 ms since the last heartbeat: not three periods yet */
  while (now - last_heartbeat_us < 301000u) {
    run_ms(1u);
  }
  CHECK(zb.hb_class == OAMR_CO_HB_LOST);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_HEARTBEAT_LOST);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_a_slow_heartbeat_before_the_configuration_is_not_a_lost_drive(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  reset();
  od_find(0x1017u, 0u)->value = 500u; /* the drive's power-up heartbeat period: longer than the 300 ms three-period timeout */
  nmt_state = 0x05u;
  start();
  run_ms(700u);
  /* The consumer says "lost" between two heartbeats of 500 ms, but the drive has not been configured yet: that is no fault. */
  CHECK(fault_now(&index, &sub, &abort_code) != BOARD_DRIVE_FAULT_HEARTBEAT_LOST);
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(od_find(0x1017u, 0u)->value == OAMR_ZLAC_HEARTBEAT_PERIOD_MS); /* the sequence wrote it */
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_NONE);
}

static void test_a_restart_of_the_drive_after_the_configuration_is_a_named_fault(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;
  oamr_co_frame_t bootup;
  unsigned writes_before;

  reset();
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  writes_before = count_downloads_of(0x2000u) + count_downloads_of(0x2027u);
  (void)memset(&bootup, 0, sizeof(bootup));
  bootup.id = 0x700u + NODE;
  bootup.dlc = 1u;
  bootup.data[0] = 0x00u; /* boot-up: the drive came up again with its power-up values */
  (void)oamr_zlac_backend_on_frame(&zb, &bootup, now);
  run_ms(500u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HELD);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_DRIVE_RESTARTED);
  /* Held: nothing is written again and the drive is not started again by itself. */
  CHECK(count_downloads_of(0x2000u) + count_downloads_of(0x2027u) == writes_before);
  CHECK(zb.cfgseq.nmt_start_sent == 1u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_a_wrong_data_size_is_a_named_fault_before_any_write(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;

  /* An object the board would write (2000h): the drive states 4 bytes instead of 2. */
  reset();
  size_index = 0x2000u;
  size_sub = 0u;
  size_stated = 4u;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SIZE_MISMATCH && index == 0x2000u && sub == 0u);
  CHECK(count_downloads_of(0x2000u) == 0u); /* a size that is not the object's is no reason to write it */
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
  /* A read-only object (the J3 object) with a size of 1 byte. */
  reset();
  size_index = 0x2030u;
  size_sub = 7u;
  size_stated = 1u;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SIZE_MISMATCH && index == 0x2030u && sub == 7u);
  CHECK(downloads_2010 == 0u && downloads_6040 == 0u);
}

static void test_a_size_that_changes_after_the_configuration_is_a_fault(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;
  unsigned t;

  reset();
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_NONE);
  size_index = 0x2026u;
  size_sub = 5u;
  size_stated = 4u;
  for (t = 0; t < 2000u && fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_NONE; t += 10u) {
    run_ms(10u);
  }
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SIZE_MISMATCH && index == 0x2026u && sub == 5u);
}

static void test_a_lost_reply_is_recovered_by_a_retry(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;
  unsigned t;
  bool fault_seen = false;

  /* A read: the reply of 2030h:07 is lost once. */
  reset();
  drop_index = 0x2030u;
  drop_sub = 7u;
  drop_count = 1u;
  start();
  for (t = 0; t < 20000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL; t += 10u) {
    run_ms(10u);
    if (fault_now(&index, &sub, &abort_code) != BOARD_DRIVE_FAULT_NONE) {
      fault_seen = true;
    }
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(!fault_seen);
  CHECK(drop_count == 0u);
  CHECK(oamr_co_upl_counters(&zb.sched, 0u) != NULL);
  /* A write: the reply of the write of 2000h is lost once; the write is repeated and read back. */
  reset();
  drop_index = 0x2000u;
  drop_sub = 0u;
  drop_count = 1u;
  drop_downloads = true;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(od_find(0x2000u, 0u)->value == OAMR_ZLAC_COMM_LOSS_MS);
  CHECK(count_downloads_of(0x2000u) == 2u); /* sent twice: the first reply was lost */
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_NONE);
}

static void test_three_lost_replies_are_a_fault(void) {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t abort_code = 0;
  unsigned t;
  bool timeout_seen = false;

  /* A read: three attempts (the request and two retries) all lost: the read-back names the timeout and the object; the next pass reads it again. */
  reset();
  drop_index = 0x2030u;
  drop_sub = 7u;
  drop_count = 3u;
  start();
  for (t = 0; t < 20000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL; t += 10u) {
    run_ms(10u);
    if (fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SDO_TIMEOUT && index == 0x2030u && sub == 7u) {
      timeout_seen = true;
    }
  }
  CHECK(timeout_seen);
  CHECK(drop_count == 0u);
  /* A write: three attempts lost: the configuration fails with the timeout of that object, and stays failed. */
  reset();
  drop_index = 0x2000u;
  drop_sub = 0u;
  drop_count = 3u;
  drop_downloads = true;
  start();
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_TIMEOUT);
  CHECK(fault_now(&index, &sub, &abort_code) == BOARD_DRIVE_FAULT_SDO_TIMEOUT && index == 0x2000u);
  CHECK(count_downloads_of(0x2000u) == 3u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u);
}

static oamr_co_frame_t sdo_down(uint16_t index, uint8_t sub, uint8_t cs) {
  oamr_co_frame_t f;
  (void)memset(&f, 0, sizeof(f));
  f.id = 0x600u + NODE;
  f.dlc = 8u;
  f.data[0] = cs;
  f.data[1] = (uint8_t)(index & 0xFFu);
  f.data[2] = (uint8_t)(index >> 8);
  f.data[3] = sub;
  return f;
}

static void test_the_frame_guard(void) {
  oamr_zlac_config_t c;
  oamr_co_frame_t f;

  reset();
  board_drive_cfg_fill(&c, model_send, NULL, submission, tx_ready);
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
#define CLS(fr) board_drive_frame_class(&(fr), zb.pins, zb.n_pins, NODE, false)
  /* reads */
  f = sdo_down(0x2010u, 0u, 0x40u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f = sdo_down(0x6041u, 0u, 0x40u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  /* writes: the store, the controlword, a target, a read-only board object, an unknown object */
  f = sdo_down(0x2010u, 0u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED_STORE_2010H);
  f = sdo_down(0x2010u, 1u, 0x23u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED_STORE_2010H);
  f = sdo_down(0x6040u, 0u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED_CONTROLWORD);
  f = sdo_down(0x60FFu, 1u, 0x23u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f = sdo_down(0x2030u, 7u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f = sdo_down(0x2026u, 5u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f = sdo_down(0x3000u, 0u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  /* writes the board makes */
  f = sdo_down(0x2000u, 0u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f = sdo_down(0x2027u, 3u, 0x2Bu);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f = sdo_down(0x1601u, 1u, 0x23u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  /* segmented or other client commands */
  f = sdo_down(0x2000u, 0u, 0x21u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f = sdo_down(0x2000u, 0u, 0x60u);
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  /* NMT: start and pre-operational of the drive node only */
  (void)memset(&f, 0, sizeof(f));
  f.dlc = 2u;
  f.data[0] = 0x01u;
  f.data[1] = NODE;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f.data[0] = 0x80u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f.data[0] = 0x02u; /* stop */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.data[0] = 0x81u; /* reset node */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.data[0] = 0x01u;
  f.data[1] = 0u; /* all nodes */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.data[1] = 2u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  /* anything else */
  (void)memset(&f, 0, sizeof(f));
  f.id = 0x080u; /* SYNC */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  /* The velocity RPDO (part B): zero targets always pass (a disabled drive path sends them), any other target only while the supervisor has granted motion. */
  f.id = 0x300u + NODE;
  f.dlc = 8u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_ALLOWED);
  f.data[3] = 1u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  CHECK(board_drive_frame_class(&f, zb.pins, zb.n_pins, NODE, true) == BOARD_DRIVE_FRAME_ALLOWED);
  f.data[7] = 0x80u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.data[3] = 0u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.data[7] = 0u;
  f.dlc = 4u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.dlc = 8u;
  f.id = 0x300u + NODE + 1u; /* another node's RPDO */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.id = 0x400u + NODE; /* RPDO2 */
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f = sdo_down(0x2000u, 0u, 0x2Bu);
  f.extended = true;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  f.extended = false;
  f.dlc = 4u;
  CHECK(CLS(f) == BOARD_DRIVE_FRAME_BLOCKED);
  CHECK(board_drive_frame_class(NULL, zb.pins, zb.n_pins, NODE, true) == BOARD_DRIVE_FRAME_BLOCKED);
#undef CLS
}

static void test_the_controlword_sender_sends_six_values_only(void) {
  oamr_co_frame_t f;
  uint16_t cw;
  uint16_t allowed = 0u;

  for (cw = 0u; cw < 0x1000u; ++cw) {
    if (board_drive_controlword_allowed(cw)) {
      allowed++;
      CHECK(cw == 0x0000u || cw == 0x0002u || cw == 0x0006u || cw == 0x0007u || cw == 0x000Fu || cw == 0x0080u);
    }
  }
  /* Owner, 18 Dec: the quick stop (controlled causes) and the fault reset (its own request) joined the four values of the enable and the disable. */
  CHECK(allowed == 6u);
  CHECK(board_drive_controlword_allowed(0x0080u)); /* fault reset */
  CHECK(board_drive_controlword_allowed(0x0002u)); /* quick stop */
  CHECK(!board_drive_controlword_allowed(0x0001u) && !board_drive_controlword_allowed(0x0003u) && !board_drive_controlword_allowed(0x000Eu));
  CHECK(!board_drive_controlword_allowed(0x0100u) && !board_drive_controlword_allowed(0x0081u) && !board_drive_controlword_allowed(0x008Fu));
  CHECK(!board_drive_controlword_allowed(0xFFFFu));
  CHECK(board_drive_controlword_frame(&f, NODE, 0x0080u) && f.data[4] == 0x80u && f.data[5] == 0x00u);
  CHECK(board_drive_controlword_frame(&f, NODE, 0x0002u) && f.data[4] == 0x02u);
  CHECK(!board_drive_controlword_frame(&f, NODE, 0x0001u));
  CHECK(!board_drive_controlword_frame(NULL, NODE, 0x0006u));
  CHECK(board_drive_controlword_frame(&f, NODE, 0x000Fu));
  CHECK(f.id == 0x600u + NODE && f.dlc == 8u && !f.extended);
  CHECK(f.data[0] == 0x2Bu && f.data[1] == 0x40u && f.data[2] == 0x60u && f.data[3] == 0x00u);
  CHECK(f.data[4] == 0x0Fu && f.data[5] == 0x00u && f.data[6] == 0u && f.data[7] == 0u);
  /* The guard of the backend path still refuses the same frame: only the supervisor's own sender sends it. */
  reset();
  {
    oamr_zlac_config_t c;
    board_drive_cfg_fill(&c, model_send, NULL, submission, tx_ready);
    CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  }
  CHECK(board_drive_frame_class(&f, zb.pins, zb.n_pins, NODE, true) == BOARD_DRIVE_FRAME_BLOCKED_CONTROLWORD);
}

static void test_the_parameters_are_the_named_ones(void) {
  uint8_t ne = 0;
  const oamr_zlac_pin_t *x = board_drive_extra_pins(&ne);
  uint8_t i;
  bool seen_2000 = false;

  CHECK(OAMR_ZLAC_COMM_LOSS_MS >= 200u && OAMR_ZLAC_COMM_LOSS_MS <= 300u);
  CHECK(OAMR_ZLAC_HEARTBEAT_TIMEOUT_US == 300000u);
  for (i = 0; i < ne; ++i) {
    if (x[i].index == 0x2000u) {
      seen_2000 = true;
      CHECK(x[i].expected == OAMR_ZLAC_COMM_LOSS_MS && x[i].write);
    }
    if (x[i].index == 0x2027u && x[i].subindex == 3u) {
      CHECK(x[i].expected == OAMR_ZLAC_REGEN_3_DV);
    }
    if (x[i].index == 0x2027u && x[i].subindex == 4u) {
      CHECK(x[i].expected == OAMR_ZLAC_REGEN_4_DV);
    }
    /* the objects that configure J3 and the emergency stop are never written by the board */
    if (x[i].index == 0x2030u || x[i].index == 0x2026u) {
      CHECK(!x[i].write);
    }
    CHECK(x[i].index != 0x2010u && x[i].index != 0x6040u);
  }
  CHECK(seen_2000);
}

int main(void) {
  RUN(test_the_board_list_replaces_every_pending_entry);
  RUN(test_the_boot_sequence_reaches_configured_and_never_enables);
  RUN(test_a_poll_with_a_time_earlier_than_the_nmt_submission_ends_the_wait);
  RUN(test_a_wrong_read_only_object_keeps_it_disabled);
  RUN(test_an_abort_keeps_it_disabled);
  RUN(test_an_abort_of_a_write_is_named);
  RUN(test_a_write_that_is_not_kept_keeps_it_disabled);
  RUN(test_a_silent_drive_is_not_configured);
  RUN(test_a_lost_heartbeat_is_named_after_three_periods);
  RUN(test_a_slow_heartbeat_before_the_configuration_is_not_a_lost_drive);
  RUN(test_a_restart_of_the_drive_after_the_configuration_is_a_named_fault);
  RUN(test_a_wrong_data_size_is_a_named_fault_before_any_write);
  RUN(test_a_size_that_changes_after_the_configuration_is_a_fault);
  RUN(test_a_lost_reply_is_recovered_by_a_retry);
  RUN(test_three_lost_replies_are_a_fault);
  RUN(test_the_frame_guard);
  RUN(test_the_controlword_sender_sends_six_values_only);
  RUN(test_the_parameters_are_the_named_ones);
  return TEST_END();
}

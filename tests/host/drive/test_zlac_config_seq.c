/* SPDX-License-Identifier: MIT */
/*
 * ZLAC backend configuration sequence (options configure_drive and
 * start_drive_nmt) against an in-test drive model that answers SDO uploads
 * and downloads from an object dictionary and follows NMT commands.
 *
 * Checked here:
 *   - a factory drive is written (only entries with an owner value), each
 *     write is followed by an upload of the same object, the whole table is
 *     read again, and only then is NMT start (000h 01 node) sent;
 *   - PDO mappings are written count 0, entries, count;
 *   - nothing is written and no NMT is sent with the options off;
 *   - open rulings keep the read-back PENDING: no NMT start;
 *   - a ruling option switched on is written and compared;
 *   - abort, timeout, verify mismatch and a mismatch without an owner value
 *     fail the sequence and send no NMT start;
 *   - a drive restart or bus-off recovery holds the sequence (no automatic
 *     re-write, no NMT start) until reconfigure();
 *   - the backend never sends a controlword, a 2010h store or any NMT
 *     command other than start and enter-pre-operational.
 */
#include "test_harness.h"

#include "oamr/zlac_backend.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_TRACE 8000u

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint8_t size;
  uint32_t value;
  bool read_only;
} od_entry_t;

static od_entry_t od[64];
static unsigned n_od;
static oamr_co_frame_t trace[MAX_TRACE];
static unsigned n_trace;
static oamr_co_frame_t answer;
static bool have_answer;
static bool silent;
static bool hold_preop;
static unsigned reject_start_attempts;
static bool wrong_verify_width;
static uint16_t abort_index; /* download to this index is aborted (0 = none) */
static uint16_t
    ignore_index; /* download to this index is acked, value dropped */
static uint8_t nmt_state;
static unsigned nmt_start_rx;
static unsigned nmt_preop_rx;
static unsigned downloads_rx;

static od_entry_t *od_find(uint16_t index, uint8_t sub) {
  unsigned i;
  for (i = 0; i < n_od; ++i) {
    if (od[i].index == index && od[i].sub == sub) {
      return &od[i];
    }
  }
  return NULL;
}

static void od_set(uint16_t index, uint8_t sub, uint8_t size, uint32_t value,
                   bool ro) {
  od_entry_t *e = od_find(index, sub);
  if (e == NULL) {
    e = &od[n_od++];
    e->index = index;
    e->sub = sub;
  }
  e->size = size;
  e->value = value;
  e->read_only = ro;
}

/* Factory drive: identity and mode right, PDO maps empty, timers 0,
 * ruling objects present at 0. */
static void od_factory(void) {
  uint8_t n = 0;
  const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
  uint8_t i;
  n_od = 0;
  for (i = 0; i < n; ++i) {
    if (t[i].kind != OAMR_ZLAC_PIN_COMPARE) {
      od_set(t[i].index, t[i].subindex, 2u, 0u, false);
    } else if (t[i].index == 0x1018u) {
      od_set(t[i].index, t[i].subindex, t[i].size, t[i].expected, true);
    } else if (t[i].index == 0x6060u || t[i].index == 0x1401u) {
      od_set(t[i].index, t[i].subindex, t[i].size, t[i].expected, false);
    } else {
      od_set(t[i].index, t[i].subindex, t[i].size, 0u, false);
    }
  }
}

static void put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static void sdo_abort(uint16_t index, uint8_t sub, uint32_t code) {
  answer.data[0] = 0x80u;
  answer.data[1] = (uint8_t)(index & 0xFFu);
  answer.data[2] = (uint8_t)(index >> 8);
  answer.data[3] = sub;
  put32(&answer.data[4], code);
}

static bool model_send(void *ctx, const oamr_co_frame_t *f) {
  (void)ctx;
  if (n_trace < MAX_TRACE) {
    trace[n_trace++] = *f;
  }
  if (f->id == 0x000u && f->dlc == 2u && f->data[1] == NODE) {
    if (f->data[0] == 0x01u) {
      if (reject_start_attempts > 0u) {
        reject_start_attempts--;
        return false;
      }
      nmt_start_rx++;
      if (!hold_preop) {
        nmt_state = 0x05u;
      }
    } else if (f->data[0] == 0x80u) {
      nmt_preop_rx++;
      nmt_state = 0x7Fu;
    }
    return true;
  }
  if (f->id != 0x600u + NODE || silent) {
    return true;
  }
  uint16_t index = (uint16_t)(f->data[1] | (f->data[2] << 8));
  uint8_t sub = f->data[3];
  od_entry_t *e = od_find(index, sub);
  (void)memset(&answer, 0, sizeof(answer));
  answer.id = 0x580u + NODE;
  answer.dlc = 8u;
  have_answer = true;
  if (e == NULL) {
    sdo_abort(index, sub, 0x06020000u);
    return true;
  }
  if (f->data[0] == 0x40u) {
    uint8_t n = (uint8_t)(4u - e->size);
    if (wrong_verify_width && downloads_rx > 0u && index == 0x1601u && sub == 0u) {
      n = 2u; /* the 8-bit count is returned as 16 bits */
      wrong_verify_width = false;
    }
    answer.data[0] = (uint8_t)(0x43u | (n << 2));
    answer.data[1] = f->data[1];
    answer.data[2] = f->data[2];
    answer.data[3] = sub;
    put32(&answer.data[4], e->value);
    return true;
  }
  if ((f->data[0] & 0xE3u) == 0x23u) {
    uint8_t size = (uint8_t)(4u - ((f->data[0] >> 2) & 3u));
    uint32_t v = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) |
                 ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24);
    downloads_rx++;
    if (index == abort_index) {
      sdo_abort(index, sub, 0x06090030u);
      return true;
    }
    if (e->read_only) {
      sdo_abort(index, sub, 0x06010002u);
      return true;
    }
    if (size != e->size) {
      sdo_abort(index, sub, 0x06070010u);
      return true;
    }
    if (index != ignore_index) {
      e->value = v;
    }
    answer.data[0] = 0x60u;
    answer.data[1] = f->data[1];
    answer.data[2] = f->data[2];
    answer.data[3] = sub;
    return true;
  }
  sdo_abort(index, sub, 0x05040001u);
  return true;
}

static oamr_zlac_backend_t zb;
static uint64_t now;

static oamr_zlac_config_t zcfg(void) {
  oamr_zlac_config_t c;
  (void)memset(&c, 0, sizeof(c));
  c.node_id = NODE;
  c.left_sign = 1;
  c.right_sign = -1;
  c.units.target_divisor = 1u;
  c.units.feedback_divisor = 10u;
  c.units.max_target_rpm = 1000.0f;
  c.sdo_timeout_us = 50000u;
  c.readback_max_age_us = 5000000u;
  c.heartbeat_timeout_us = 300000u;
  c.feedback_max_age_us = 60000u;
  c.max_feedback_rpm = 1100.0f;
  c.send = model_send;
  return c;
}

/* Rulings switched on with test values (not owner values). */
static oamr_zlac_rulings_t test_rulings(void) {
  oamr_zlac_rulings_t r;
  (void)memset(&r, 0, sizeof(r));
  r.comm_loss_ms.enabled = true;
  r.comm_loss_ms.size = 2u;
  r.comm_loss_ms.value = 250u;
  r.heartbeat_ms.enabled = true;
  r.heartbeat_ms.size = 2u;
  r.heartbeat_ms.value = 100u;
  r.x0_stop_reaction.enabled = true;
  r.x0_stop_reaction.size = 2u;
  r.x0_stop_reaction.value = 1u;
  r.x0_function.enabled = true;
  r.x0_function.size = 2u;
  r.x0_function.value = 9u;
  r.statusword_size = 2u;
  r.speed_resolution_subindex = 5u;
  r.speed_resolution_size = 2u;
  r.speed_resolution_value = 0u;
  return r;
}

static void reset(void) {
  n_trace = 0;
  have_answer = false;
  silent = false;
  hold_preop = false;
  reject_start_attempts = 0u;
  wrong_verify_width = false;
  abort_index = 0;
  ignore_index = 0;
  nmt_state = 0x7Fu;
  nmt_start_rx = nmt_preop_rx = downloads_rx = 0;
  now = 1000u;
  od_factory();
}

static void heartbeat(void) {
  oamr_co_frame_t hb;
  (void)memset(&hb, 0, sizeof(hb));
  hb.id = 0x700u + NODE;
  hb.dlc = 1u;
  hb.data[0] = nmt_state;
  (void)oamr_zlac_backend_on_frame(&zb, &hb, now);
}

static void run_ms(unsigned ms) {
  unsigned t;
  for (t = 0; t < ms; ++t) {
    now += 1000u;
    if (t % 100u == 0u) {
      heartbeat();
    }
    (void)oamr_zlac_backend_ops.poll(&zb, now);
    if (have_answer) {
      have_answer = false;
      (void)oamr_zlac_backend_on_frame(&zb, &answer, now);
    }
  }
}

static bool run_until_writing(unsigned max_ms) {
  unsigned t;
  for (t = 0; t < max_ms; ++t) {
    run_ms(1);
    if (zb.cfgseq.phase == OAMR_ZLAC_CFG_WRITING) {
      return true;
    }
  }
  return false;
}

static void start_backend(const oamr_zlac_config_t *c) {
  CHECK(oamr_zlac_backend_ops.init(&zb, c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
  heartbeat();
}

/* Forbidden on CAN1 for the backend whatever the options: controlword,
 * 2010h store, NMT other than start / enter-pre-operational, SYNC, RPDO0. */
static bool trace_clean(void) {
  unsigned i;
  for (i = 0; i < n_trace; ++i) {
    const oamr_co_frame_t *f = &trace[i];
    uint16_t index = (uint16_t)(f->data[1] | (f->data[2] << 8));
    if (f->id == 0x000u &&
        (f->dlc != 2u || (f->data[0] != 0x01u && f->data[0] != 0x80u))) {
      return false;
    }
    if (f->id == 0x080u || f->id == 0x200u + NODE) {
      return false;
    }
    if (f->id == 0x600u + NODE && f->data[0] != 0x40u &&
        (index == 0x6040u || index == 0x2010u || index == 0x60FFu)) {
      return false;
    }
  }
  return true;
}

static unsigned count_nmt(uint8_t cs) {
  unsigned i;
  unsigned n = 0;
  for (i = 0; i < n_trace; ++i) {
    if (trace[i].id == 0x000u && trace[i].data[0] == cs) {
      n++;
    }
  }
  return n;
}

static unsigned count_downloads(void) {
  unsigned i;
  unsigned n = 0;
  for (i = 0; i < n_trace; ++i) {
    if (trace[i].id == 0x600u + NODE && trace[i].data[0] != 0x40u) {
      n++;
    }
  }
  return n;
}

/* Every download is followed (next SDO request) by an upload of the same
 * object. */
static bool every_write_read_back(void) {
  unsigned i;
  unsigned j;
  for (i = 0; i < n_trace; ++i) {
    const oamr_co_frame_t *f = &trace[i];
    if (f->id != 0x600u + NODE || f->data[0] == 0x40u) {
      continue;
    }
    for (j = i + 1u; j < n_trace; ++j) {
      if (trace[j].id == 0x600u + NODE) {
        break;
      }
    }
    if (j >= n_trace || trace[j].data[0] != 0x40u ||
        memcmp(&trace[j].data[1], &f->data[1], 3) != 0) {
      return false;
    }
  }
  return true;
}

static unsigned index_of_download(uint16_t index, uint8_t sub, uint32_t value,
                                  unsigned from) {
  unsigned i;
  for (i = from; i < n_trace; ++i) {
    const oamr_co_frame_t *f = &trace[i];
    if (f->id == 0x600u + NODE && f->data[0] != 0x40u &&
        (uint16_t)(f->data[1] | (f->data[2] << 8)) == index &&
        f->data[3] == sub &&
        ((uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) |
         ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24)) ==
            value) {
      return i;
    }
  }
  return MAX_TRACE;
}

static void options_off_never_write_or_start(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(3000);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MISMATCH);
  CHECK(count_downloads() == 0u);
  CHECK(count_nmt(0x01u) == 0u && count_nmt(0x80u) == 0u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_READING);
  CHECK(trace_clean());
}

static void factory_drive_written_verified_then_started(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  nmt_state = 0x05u; /* drive reports operational: backend goes pre-op first */
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MATCH);
  CHECK(nmt_preop_rx == 1u);
  CHECK(nmt_start_rx == 1u);
  CHECK(count_nmt(0x01u) == 1u);
  CHECK(every_write_read_back());
  CHECK(trace_clean());
  CHECK(zb.cfgseq.failures == 0u);
  CHECK(zb.cfgseq.downloads_ok == zb.cfgseq.verify_ok);
  /* 1601h written count 0, entries, count 2 in this order. */
  unsigned a = index_of_download(0x1601u, 0u, 0u, 0u);
  unsigned b = index_of_download(0x1601u, 1u, 0x60FF0120u, a);
  unsigned d = index_of_download(0x1601u, 2u, 0x60FF0220u, b);
  unsigned e = index_of_download(0x1601u, 0u, 2u, d);
  CHECK(a < b && b < d && d < e && e < MAX_TRACE);
  /* Ruled values written and read. */
  CHECK(index_of_download(0x2000u, 0u, 250u, 0u) < MAX_TRACE);
  CHECK(index_of_download(0x1017u, 0u, 100u, 0u) < MAX_TRACE);
  /* Identity never written; 6060h and 1401h already right: not written. */
  CHECK(index_of_download(0x1018u, 1u, 0x100u, 0u) == MAX_TRACE);
  CHECK(index_of_download(0x6060u, 0u, 3u, 0u) == MAX_TRACE);
  /* NMT start only after the last write and a full read cycle. */
  unsigned last_dl = 0;
  unsigned i;
  unsigned start_at = MAX_TRACE;
  for (i = 0; i < n_trace; ++i) {
    if (trace[i].id == 0x600u + NODE && trace[i].data[0] != 0x40u) {
      last_dl = i;
    }
    if (trace[i].id == 0x000u && trace[i].data[0] == 0x01u) {
      start_at = i;
    }
  }
  unsigned uploads_between = 0;
  for (i = last_dl; i < start_at && i < n_trace; ++i) {
    if (trace[i].id == 0x600u + NODE && trace[i].data[0] == 0x40u) {
      uploads_between++;
    }
  }
  CHECK(start_at < MAX_TRACE && uploads_between >= zb.n_pins);
  /* Stays started: no second write round, no second start. */
  run_ms(2000);
  CHECK(count_nmt(0x01u) == 1u);
  CHECK(zb.cfgseq.write_rounds == 1u);
}

static void open_rulings_never_start(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true; /* rulings left open */
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_PENDING);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_READING);
  CHECK(count_nmt(0x01u) == 0u);
  CHECK(count_downloads() > 0u); /* owner-valued maps were written */
  CHECK(index_of_download(0x2000u, 0u, 250u, 0u) == MAX_TRACE);
  CHECK(every_write_read_back());
  CHECK(trace_clean());
}

static void write_abort_fails_no_start(void) {
  reset();
  abort_index = 0x1A01u;
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_ABORT);
  CHECK(zb.cfgseq.fail_index == 0x1A01u);
  CHECK(zb.cfgseq.fail_abort_code == 0x06090030u);
  CHECK(count_nmt(0x01u) == 0u);
  CHECK(zb.readback != OAMR_DRIVE_READBACK_MATCH);
  /* reconfigure retries once on request, and fails again the same way */
  CHECK(oamr_zlac_backend_reconfigure(&zb, now));
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED && count_nmt(0x01u) == 0u);
  CHECK(trace_clean());
}

static void verify_mismatch_fails(void) {
  reset();
  ignore_index = 0x1800u; /* acked but not stored: read-back differs */
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_VERIFY);
  CHECK(zb.cfgseq.fail_index == 0x1800u && zb.cfgseq.fail_subindex == 5u);
  CHECK(count_nmt(0x01u) == 0u);
}

static void preop_does_not_confirm_start(void) {
  reset();
  hold_preop = true;
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(5000);
  CHECK(nmt_start_rx > 0u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_TIMEOUT);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_START_CONFIRM);
  CHECK(count_nmt(0x01u) == 1u);
}

static void start_rejections_are_bounded(void) {
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  reset();
  reject_start_attempts = 10u;
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_TIMEOUT);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_TX);
  CHECK(count_nmt(0x01u) == 3u && nmt_start_rx == 0u);

  reset();
  reject_start_attempts = 2u;
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(count_nmt(0x01u) == 3u && nmt_start_rx == 1u);
}

static void late_and_duplicate_heartbeat(void) {
  reset();
  hold_preop = true;
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  for (unsigned i = 0u; i < 5000u && nmt_start_rx == 0u; ++i) {
    run_ms(1);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_SUBMITTED);
  const oamr_co_frame_t operational = {.id = 0x700u + NODE, .dlc = 1u,
                                      .data = {0x05u}};
  (void)oamr_zlac_backend_on_frame(&zb, &operational, now - 1u);
  (void)oamr_zlac_backend_ops.poll(&zb, ++now);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_START_SUBMITTED);
  now += 100000u;
  (void)oamr_zlac_backend_on_frame(&zb, &operational, now);
  (void)oamr_zlac_backend_on_frame(&zb, &operational, now);
  (void)oamr_zlac_backend_ops.poll(&zb, now);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL && nmt_start_rx == 1u);
}

static void bootup_discards_outstanding_commissioning(void) {
  const oamr_zlac_cfg_phase_t phases[] = {
    OAMR_ZLAC_CFG_READING, OAMR_ZLAC_CFG_WAIT_PREOP, OAMR_ZLAC_CFG_WRITING,
    OAMR_ZLAC_CFG_CONFIG_VERIFIED, OAMR_ZLAC_CFG_START_SUBMITTED,
    OAMR_ZLAC_CFG_OPERATIONAL
  };
  for (unsigned i = 0u; i < sizeof(phases) / sizeof(phases[0]); ++i) {
    reset();
    oamr_zlac_config_t c = zcfg();
    c.configure_drive = true;
    c.start_drive_nmt = true;
    c.rulings = test_rulings();
    start_backend(&c);
    for (unsigned t = 0u; t < 5000u && zb.cfgseq.phase != phases[i]; ++t) {
      run_ms(1);
    }
    CHECK(zb.cfgseq.phase == phases[i]);
    unsigned starts = nmt_start_rx;
    unsigned downloads = downloads_rx;
    nmt_state = 0u;
    now += 1000u;
    heartbeat();
    CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HELD);
    CHECK(zb.readback == OAMR_DRIVE_READBACK_RUNNING && !zb.sw_valid && !zb.hb.seen);
    /* A delayed capture from before the boot cannot refresh the session. */
    const oamr_co_frame_t old_hb = {.id = 0x700u + NODE, .dlc = 1u, .data = {0x05u}};
    (void)oamr_zlac_backend_on_frame(&zb, &old_hb, now - 1u);
    CHECK(!zb.hb.seen);
    nmt_state = 0x7Fu;
    run_ms(1000);
    CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HELD);
    CHECK(nmt_start_rx == starts && downloads_rx == downloads);
  }
}

static void matching_low_bytes_with_wrong_width_fail(void) {
  reset();
  wrong_verify_width = true;
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_index == 0x1601u && zb.cfgseq.fail_subindex == 0u);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_VERIFY);
}

static void old_ack_cannot_complete_current_download(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.rulings = test_rulings();
  start_backend(&c);
  CHECK(run_until_writing(2000));
  now += 1000u;
  (void)oamr_zlac_backend_ops.poll(&zb, now);
  CHECK(have_answer && answer.data[0] == 0x60u);
  (void)oamr_zlac_backend_on_frame(&zb, &answer, now - 1u);
  CHECK(zb.cfgseq.downloads_ok == 0u);
}

static void silent_drive_times_out(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.sdo_retries = 1u;
  c.sdo_late_guard_us = 10000u;
  c.rulings = test_rulings();
  start_backend(&c);
  CHECK(run_until_writing(2000)); /* first cycle reads the factory drive */
  silent = true;
  run_ms(2000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_TIMEOUT);
  CHECK(count_nmt(0x01u) == 0u);
}

static void mismatch_without_owner_value_fails(void) {
  reset();
  od_set(0x6060u, 0u, 1u, 1u,
         false); /* mode profile position: no owner write */
  od_set(0x1018u, 1u, 4u, 0x200u, true);
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(3000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE);
  CHECK(zb.cfgseq.fail_index == 0x1018u);
  CHECK(count_downloads() == 0u);
  CHECK(count_nmt(0x01u) == 0u);
}

static void restart_holds_until_reconfigure(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.rulings = test_rulings();
  start_backend(&c);
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL && nmt_start_rx == 1u);
  /* Drive power-cycles: volatile state lost, boot-up, pre-operational. */
  od_factory();
  nmt_state = 0x00u;
  heartbeat();
  nmt_state = 0x7Fu;
  unsigned dl_before = count_downloads();
  run_ms(4000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HELD);
  CHECK(count_downloads() == dl_before);
  CHECK(nmt_start_rx == 1u);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MISMATCH);
  /* Owner's recovery code asks again. */
  CHECK(oamr_zlac_backend_reconfigure(&zb, now));
  run_ms(5000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL && nmt_start_rx == 2u);
  /* Bus-off and recovery also hold. */
  oamr_zlac_backend_set_bus_off(&zb, true, now);
  CHECK(!oamr_zlac_backend_reconfigure(&zb, now));
  run_ms(100);
  oamr_zlac_backend_set_bus_off(&zb, false, now);
  run_ms(3000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HELD && nmt_start_rx == 2u);
  CHECK(trace_clean());
}

static void invalid_rulings_rejected(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.rulings.comm_loss_ms.enabled = true;
  c.rulings.comm_loss_ms.size = 3u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  c = zcfg();
  c.rulings.heartbeat_ms.enabled = true;
  c.rulings.heartbeat_ms.size = 1u;
  c.rulings.heartbeat_ms.value = 0x100u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  c = zcfg();
  c.rulings.statusword_size = 3u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  c = zcfg();
  c.rulings.speed_resolution_subindex = 7u;
  c.rulings.speed_resolution_size = 2u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  CHECK(strcmp(oamr_zlac_cfg_phase_name(OAMR_ZLAC_CFG_HELD), "HELD") == 0);
  CHECK(strcmp(oamr_zlac_pin_result_name(OAMR_ZLAC_PIN_RESULT_REPORTED),
               "REPORTED") == 0);
}

static void late_and_wrong_answers_counted(void) {
  reset();
  oamr_zlac_config_t c = zcfg();
  c.configure_drive = true;
  c.rulings = test_rulings();
  start_backend(&c);
  CHECK(run_until_writing(2000));
  have_answer = false; /* drop a stray read-cycle answer */
  oamr_co_frame_t f;
  (void)memset(&f, 0, sizeof(f));
  f.id = 0x580u + NODE;
  f.dlc = 8u;
  f.data[0] = 0x60u;
  f.data[1] = 0x34u;
  f.data[2] = 0x12u; /* wrong object */
  uint32_t before = zb.cfgseq.late_or_wrong;
  (void)oamr_zlac_backend_on_frame(&zb, &f, now);
  CHECK(zb.cfgseq.late_or_wrong == before + 1u);
  run_ms(4000);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_CONFIG_VERIFIED);
  CHECK(count_nmt(0x01u) == 0u); /* start_drive_nmt off */
}

int main(void) {
  RUN(options_off_never_write_or_start);
  RUN(factory_drive_written_verified_then_started);
  RUN(open_rulings_never_start);
  RUN(write_abort_fails_no_start);
  RUN(verify_mismatch_fails);
  RUN(preop_does_not_confirm_start);
  RUN(start_rejections_are_bounded);
  RUN(late_and_duplicate_heartbeat);
  RUN(bootup_discards_outstanding_commissioning);
  RUN(old_ack_cannot_complete_current_download);
  RUN(matching_low_bytes_with_wrong_width_fail);
  RUN(silent_drive_times_out);
  RUN(mismatch_without_owner_value_fails);
  RUN(restart_holds_until_reconfigure);
  RUN(invalid_rulings_rejected);
  RUN(late_and_wrong_answers_counted);
  return TEST_END();
}

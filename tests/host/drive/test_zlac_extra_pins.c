/* SPDX-License-Identifier: MIT */
/*
 * The optional board entries of the ZLAC backend (oamr_zlac_config_t.extra_pins): an entry with the index and sub-index
 * of a pinned entry replaces it, any other is appended; the sequence writes the entries with an owner value (volatile,
 * RAM of the drive: never a 2010h store), reads each back, and refuses (NOT_WRITABLE) a mismatch on an entry that has no
 * owner value. The pinned table and its tests are unchanged.
 */
#include "test_harness.h"

#include "oamr/zlac_backend.h"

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

static od_entry_t od[64];
static unsigned n_od;
static oamr_co_frame_t trace[MAX_TRACE];
static unsigned n_trace;
static oamr_co_frame_t answer;
static bool have_answer;
static uint8_t nmt_state;
static unsigned downloads_2010;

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

static bool model_send(void *ctx, const oamr_co_frame_t *f) {
  (void)ctx;
  if (n_trace < MAX_TRACE) {
    trace[n_trace++] = *f;
  }
  if (f->id == 0x000u && f->dlc == 2u && f->data[1] == NODE) {
    nmt_state = (f->data[0] == 0x01u) ? 0x05u : 0x7Fu;
    return true;
  }
  if (f->id != 0x600u + NODE) {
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
      answer.data[0] = (uint8_t)(0x43u | ((4u - e->size) << 2));
      put32(&answer.data[4], e->value);
    } else if ((f->data[0] & 0xE3u) == 0x23u) {
      uint8_t size = (uint8_t)(4u - ((f->data[0] >> 2) & 3u));
      if (index == 0x2010u) {
        downloads_2010++;
      }
      if (size != e->size) {
        answer.data[0] = 0x80u;
        put32(&answer.data[4], 0x06070010u);
      } else {
        e->value = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) |
                   ((uint32_t)f->data[7] << 24);
        answer.data[0] = 0x60u;
      }
    }
  }
  return true;
}

static oamr_zlac_backend_t zb;
static uint64_t now;

/* The pinned entries still PENDING in the table, ruled as read-only COMPARE entries, and the four board objects. */
static const oamr_zlac_pin_t extra[] = {
    {0x2000u, 0x00u, 2u, 0xFFFFu, 250u, OAMR_ZLAC_PIN_COMPARE, "comm_loss_ms", "test", true},
    {0x1017u, 0x00u, 2u, 0xFFFFu, 100u, OAMR_ZLAC_PIN_COMPARE, "heartbeat_ms", "test", true},
    {0x6041u, 0x00u, 2u, 0u, 0u, OAMR_ZLAC_PIN_COMPARE, "statusword_width", "test", false},
    {0x2026u, 0x05u, 2u, 0xFFFFu, 1u, OAMR_ZLAC_PIN_COMPARE, "speed_resolution_05", "test", false},
    {0x2026u, 0x06u, 0u, 0u, 0u, OAMR_ZLAC_PIN_REPORT, "speed_resolution_06", "test", false},
    {0x2026u, 0x03u, 2u, 0xFFFFu, 7u, OAMR_ZLAC_PIN_COMPARE, "x0_stop_reaction", "test", false},
    {0x2030u, 0x02u, 2u, 0xFFFFu, 8u, OAMR_ZLAC_PIN_COMPARE, "x0_function", "test", false},
    {0x2027u, 0x03u, 2u, 0xFFFFu, 286u, OAMR_ZLAC_PIN_COMPARE, "regen_3", "test", true},
    {0x2027u, 0x04u, 2u, 0xFFFFu, 282u, OAMR_ZLAC_PIN_COMPARE, "regen_4", "test", true},
    {0x2030u, 0x07u, 2u, 0xFFFFu, 5u, OAMR_ZLAC_PIN_COMPARE, "j3_7", "test", false},
    {0x2030u, 0x08u, 2u, 0xFFFFu, 6u, OAMR_ZLAC_PIN_COMPARE, "j3_8", "test", false},
};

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
  c.configure_drive = true;
  c.start_drive_nmt = true;
  c.extra_pins = extra;
  c.n_extra_pins = (uint8_t)(sizeof(extra) / sizeof(extra[0]));
  return c;
}

/* A drive that holds the commissioned values for every pinned entry, factory values (0) for what the board writes. */
static void od_drive(void) {
  uint8_t n = 0;
  const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
  uint8_t i;
  n_od = 0;
  for (i = 0; i < n; ++i) {
    if (t[i].kind == OAMR_ZLAC_PIN_COMPARE) {
      od_set(t[i].index, t[i].subindex, t[i].size, t[i].expected);
    }
  }
  /* The entries the table keeps PENDING and the board objects, with the values of the extra list; the writable ones start wrong. */
  for (i = 0; i < sizeof(extra) / sizeof(extra[0]); ++i) {
    od_set(extra[i].index, extra[i].subindex, extra[i].size == 0u ? 2u : extra[i].size, extra[i].write ? 0u : extra[i].expected);
  }
  od_set(0x2010u, 0u, 2u, 0u);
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

static void reset(void) {
  n_trace = 0;
  have_answer = false;
  nmt_state = 0x05u;
  downloads_2010 = 0;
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

static void test_extra_entries_replace_and_append(void) {
  oamr_zlac_config_t c = zcfg();
  uint8_t n = 0;
  uint8_t i;
  unsigned pending = 0;

  (void)oamr_zlac_pinned_table(&n);
  reset();
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  /* The seven PENDING entries of the table are replaced (none left pending), the two regen entries and the two J3 entries
   * are appended: 25 + 4. */
  CHECK(zb.n_pins == (uint8_t)(n + 4u));
  for (i = 0; i < zb.n_pins; ++i) {
    if (zb.pins[i].kind == OAMR_ZLAC_PIN_PENDING) {
      pending++;
    }
  }
  CHECK(pending == 0u);
  /* Without extras the backend is the one of #95: 25 entries, seven pending. */
  c.extra_pins = NULL;
  c.n_extra_pins = 0u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(zb.n_pins == n);
}

static void test_bad_extra_lists_are_refused(void) {
  oamr_zlac_config_t c = zcfg();
  oamr_zlac_pin_t many[OAMR_ZLAC_PINNED_MAX];
  oamr_zlac_pin_t bad;
  unsigned i;

  reset();
  c.extra_pins = NULL; /* a count without a list */
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  (void)memset(many, 0, sizeof(many));
  for (i = 0; i < OAMR_ZLAC_PINNED_MAX; ++i) {
    many[i] = extra[0];
    many[i].index = (uint16_t)(0x3000u + i); /* none replaces: 25 + 32 appended is too many */
  }
  c = zcfg();
  c.extra_pins = many;
  c.n_extra_pins = (uint8_t)OAMR_ZLAC_PINNED_MAX;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  bad = extra[0];
  bad.size = 3u; /* a compared entry of 3 bytes does not exist in CANopen expedited transfer */
  c = zcfg();
  c.extra_pins = &bad;
  c.n_extra_pins = 1u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
  bad = extra[0];
  bad.expected = 0x10000u; /* does not fit in 2 bytes */
  c.extra_pins = &bad;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_INVALID);
}

static oamr_status_t init_with(const oamr_zlac_pin_t *list, uint8_t n) {
  oamr_zlac_config_t c = zcfg();
  c.extra_pins = list;
  c.n_extra_pins = n;
  return oamr_zlac_backend_ops.init(&zb, &c, now);
}

/* PENDING and REPORT entries hold no value: they are read and reported, never compared or written. Anything that looks like
 * a value on them is refused, as is an entry that would weaken the pinned table or list an object twice. */
static void test_values_on_pending_and_report_entries_are_refused(void) {
  oamr_zlac_pin_t e;

  reset();
  e = extra[4]; /* a REPORT entry, size 0 */
  CHECK(init_with(&e, 1u) == OAMR_STATUS_OK);
  e.size = 4u; /* a valid size is accepted */
  CHECK(init_with(&e, 1u) == OAMR_STATUS_OK);
  e.size = 3u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e.size = 5u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e = extra[4];
  e.expected = 1u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e = extra[4];
  e.mask = 0xFFu;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e = extra[4];
  e.write = true; /* no owner value can exist for an entry that is not compared */
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);

  e = extra[3]; /* the same for a PENDING entry (a ruling still open), here appended on a new key */
  e.kind = OAMR_ZLAC_PIN_PENDING;
  e.write = false;
  e.index = 0x2F00u;
  e.expected = 0u;
  e.mask = 0u;
  e.size = 0u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_OK);
  e.expected = 7u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e.expected = 0u;
  e.size = 3u;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e.size = 0u;
  e.write = true;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
  e.write = false;
  e.kind = (oamr_zlac_pin_kind_t)99;
  CHECK(init_with(&e, 1u) == OAMR_STATUS_INVALID);
}

static void test_an_extra_entry_cannot_weaken_the_table_or_repeat(void) {
  oamr_zlac_pin_t list[2];

  reset();
  /* 6060h:00 is a COMPARE entry of the pinned table (profile velocity mode): an extra with its key, whatever its kind, is refused. */
  list[0] = extra[0];
  list[0].index = 0x6060u;
  list[0].subindex = 0x00u;
  list[0].size = 1u;
  list[0].expected = 3u;
  list[0].mask = 0xFFu;
  list[0].kind = OAMR_ZLAC_PIN_COMPARE;
  CHECK(init_with(list, 1u) == OAMR_STATUS_INVALID);
  list[0].kind = OAMR_ZLAC_PIN_REPORT;
  list[0].expected = 0u;
  list[0].mask = 0u;
  list[0].size = 0u;
  list[0].write = false;
  CHECK(init_with(list, 1u) == OAMR_STATUS_INVALID);
  list[0].kind = OAMR_ZLAC_PIN_PENDING;
  CHECK(init_with(list, 1u) == OAMR_STATUS_INVALID);
  /* The same object twice in the list (a ruling slot, then again) and an appended object twice. */
  list[0] = extra[0];
  list[1] = extra[0];
  CHECK(init_with(list, 2u) == OAMR_STATUS_INVALID);
  list[0] = extra[7];
  list[1] = extra[7];
  CHECK(init_with(list, 2u) == OAMR_STATUS_INVALID);
  list[1] = extra[8];
  CHECK(init_with(list, 2u) == OAMR_STATUS_OK);
}

static void test_board_objects_are_written_to_ram_and_read_back(void) {
  oamr_zlac_config_t c = zcfg();
  unsigned t;

  reset();
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
  heartbeat();
  for (t = 0; t < 20000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL; t += 10u) {
    run_ms(10u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MATCH);
  /* Each owner-valued board object was written once and reads back; the others were never written. */
  CHECK(od_find(0x2000u, 0u)->value == 250u && od_find(0x2027u, 3u)->value == 286u && od_find(0x2027u, 4u)->value == 282u);
  CHECK(count_downloads_of(0x2000u) == 1u && count_downloads_of(0x2027u) == 2u);
  CHECK(count_downloads_of(0x2030u) == 0u && count_downloads_of(0x2026u) == 0u);
  /* Never a store: no write to 2010h at any time. */
  CHECK(count_downloads_of(0x2010u) == 0u && downloads_2010 == 0u);
}

static void test_a_mismatch_on_a_read_only_board_entry_is_refused(void) {
  oamr_zlac_config_t c = zcfg();
  unsigned t;

  reset();
  od_find(0x2030u, 7u)->value = 99u; /* the J3 object differs from the expected value: there is no owner value to write */
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
  heartbeat();
  for (t = 0; t < 5000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_FAILED; t += 10u) {
    run_ms(10u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE);
  CHECK(zb.cfgseq.fail_index == 0x2030u && zb.cfgseq.fail_subindex == 7u && zb.cfgseq.fail_read_value == 99u);
  CHECK(od_find(0x2030u, 7u)->value == 99u); /* never overwritten */
  CHECK(zb.readback != OAMR_DRIVE_READBACK_MATCH);
}

int main(void) {
  RUN(test_extra_entries_replace_and_append);
  RUN(test_bad_extra_lists_are_refused);
  RUN(test_values_on_pending_and_report_entries_are_refused);
  RUN(test_an_extra_entry_cannot_weaken_the_table_or_repeat);
  RUN(test_board_objects_are_written_to_ram_and_read_back);
  RUN(test_a_mismatch_on_a_read_only_board_entry_is_refused);
  return TEST_END();
}

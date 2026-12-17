/* SPDX-License-Identifier: MIT */
/*
 * The optional pause between read-back requests (oamr_zlac_config_t.readback_min_interval_us): zero, the default, is the behaviour of #95
 * (the next request starts as soon as the last one ends); a value spaces the starts of two requests by at least that time, without delaying
 * the timeout and the retry of a request that is in flight, and without changing what the read-back reports.
 */
#include "test_harness.h"

#include "oamr/zlac_backend.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_REQ 4000u

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint8_t size;
  uint32_t value;
} od_entry_t;

static od_entry_t od[64];
static unsigned n_od;
static uint64_t req_us[MAX_REQ];
static unsigned n_req;
static oamr_co_frame_t answer;
static bool have_answer;
static bool silent;
static oamr_zlac_backend_t zb;
static uint64_t now;

static od_entry_t *od_find(uint16_t index, uint8_t sub) {
  unsigned i;
  for (i = 0; i < n_od; ++i) {
    if (od[i].index == index && od[i].sub == sub) {
      return &od[i];
    }
  }
  return NULL;
}

static void put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static bool model_send(void *ctx, const oamr_co_frame_t *f) {
  od_entry_t *e;
  (void)ctx;
  if (f->id != 0x600u + NODE || f->data[0] != 0x40u) {
    return true;
  }
  if (n_req < MAX_REQ) {
    req_us[n_req++] = now;
  }
  if (silent) {
    return true;
  }
  e = od_find((uint16_t)(f->data[1] | (f->data[2] << 8)), f->data[3]);
  (void)memset(&answer, 0, sizeof(answer));
  answer.id = 0x580u + NODE;
  answer.dlc = 8u;
  have_answer = true;
  answer.data[1] = f->data[1];
  answer.data[2] = f->data[2];
  answer.data[3] = f->data[3];
  if (e == NULL) {
    answer.data[0] = 0x80u;
    put32(&answer.data[4], 0x06020000u);
  } else {
    answer.data[0] = (uint8_t)(0x43u | ((4u - e->size) << 2));
    put32(&answer.data[4], e->value);
  }
  return true;
}

static void od_drive(void) {
  uint8_t n = 0;
  const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
  uint8_t i;
  n_od = 0;
  for (i = 0; i < n; ++i) {
    od[n_od].index = t[i].index;
    od[n_od].sub = t[i].subindex;
    od[n_od].size = t[i].size == 0u ? 2u : t[i].size;
    od[n_od].value = t[i].kind == OAMR_ZLAC_PIN_COMPARE ? t[i].expected : 0u;
    n_od++;
  }
}

static oamr_zlac_config_t zcfg(uint64_t gap_us) {
  oamr_zlac_config_t c;
  (void)memset(&c, 0, sizeof(c));
  c.node_id = NODE;
  c.left_sign = 1;
  c.right_sign = -1;
  c.units.target_divisor = 1u;
  c.units.feedback_divisor = 10u;
  c.units.max_target_rpm = 1000.0f;
  c.sdo_timeout_us = 50000u;
  c.sdo_retries = 2u;
  c.sdo_late_guard_us = 10000u;
  c.readback_max_age_us = 5000000u;
  c.heartbeat_timeout_us = 300000u;
  c.feedback_max_age_us = 60000u;
  c.max_feedback_rpm = 1100.0f;
  c.send = model_send;
  c.readback_min_interval_us = gap_us;
  return c;
}

static void run_ms(unsigned ms) {
  unsigned t;
  for (t = 0; t < ms; ++t) {
    now += 1000u;
    (void)oamr_zlac_backend_ops.poll(&zb, now);
    if (have_answer) {
      have_answer = false;
      (void)oamr_zlac_backend_on_frame(&zb, &answer, now);
    }
  }
}

static void start(uint64_t gap_us) {
  oamr_zlac_config_t c = zcfg(gap_us);
  n_req = 0;
  have_answer = false;
  silent = false;
  now = 1000u;
  od_drive();
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
}

static void test_default_zero_is_the_behaviour_of_the_core(void) {
  oamr_zlac_config_t c = zcfg(0u);
  CHECK(c.readback_min_interval_us == 0u);
  start(0u);
  run_ms(1000u);
  /* One request per millisecond: the drive answers within the tick and the next request starts at the next one. */
  CHECK(n_req >= 900u);
  CHECK(zb.sched.cycles >= 20u);
}

static void test_a_pause_spaces_the_requests(void) {
  unsigned i;
  uint64_t min_gap = UINT64_MAX;
  start(10000u);
  run_ms(1000u);
  CHECK(n_req >= 95u && n_req <= 101u);
  CHECK(req_us[0] == 1000u + 1000u); /* the first request is not delayed (first poll after configure) */
  for (i = 1; i < n_req; ++i) {
    uint64_t gap = req_us[i] - req_us[i - 1u];
    if (gap < min_gap) {
      min_gap = gap;
    }
  }
  CHECK(min_gap >= 10000u);
  /* 28 objects, one pass takes about 280 ms: a read-back cycle completes and reports. */
  CHECK(zb.sched.cycles >= 3u);
  CHECK(zb.readback != OAMR_DRIVE_READBACK_UNVERIFIED);
}

static void test_a_pause_does_not_delay_a_timeout_or_a_retry(void) {
  unsigned i;
  start(10000u);
  silent = true;
  run_ms(400u);
  /* The first request (not answered) is retried after the timeout, not after the pause: 50 ms apart, three attempts, then the next entry. */
  CHECK(n_req >= 6u);
  CHECK(req_us[1] - req_us[0] == 50000u);
  CHECK(req_us[2] - req_us[1] == 50000u);
  for (i = 3; i < n_req; ++i) {
    CHECK(req_us[i] - req_us[i - 1u] >= 10000u);
  }
  CHECK(zb.readback != OAMR_DRIVE_READBACK_MATCH);
}

static void test_the_pause_does_not_change_what_the_read_back_reports(void) {
  oamr_drive_readback_state_t fast;
  oamr_drive_readback_state_t paced;
  start(0u);
  run_ms(600u);
  fast = zb.readback;
  start(10000u);
  run_ms(600u);
  paced = zb.readback;
  CHECK(fast == paced);
  CHECK(zb.pin_reports[0].result == OAMR_ZLAC_PIN_RESULT_MATCH);
}

int main(void) {
  RUN(test_default_zero_is_the_behaviour_of_the_core);
  RUN(test_a_pause_spaces_the_requests);
  RUN(test_a_pause_does_not_delay_a_timeout_or_a_retry);
  RUN(test_the_pause_does_not_change_what_the_read_back_reports);
  return TEST_END();
}

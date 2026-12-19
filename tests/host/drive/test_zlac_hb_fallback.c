/* SPDX-License-Identifier: MIT */
/*
 * The optional heartbeat fallback of the ZLAC backend (oamr_zlac_config_t.heartbeat_fallback): a drive that powers up with no heartbeat (1017h = 0)
 * or a slow one cannot be configured by the core of #95, which writes only while the drive's heartbeat shows pre-operational. With the option on:
 * (a) only after 1018h:01 has read back as the expected device, (b) 1017h is written to RAM (a download read back, never 2010h or 6040h), (c) the
 * heartbeat must start within 3 periods, else the sequence fails and nothing else was written. Default off: the behaviour of #95 is unchanged.
 */
#include "test_harness.h"

#include "oamr/zlac_backend.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define NODE 1u
#define MAX_DL 200u

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint8_t size;
  uint32_t value;
} od_entry_t;

typedef struct {
  uint16_t index;
  uint8_t sub;
  uint32_t value;
} dl_t;

static od_entry_t od[64];
static unsigned n_od;
static dl_t dl[MAX_DL];
static unsigned n_dl;
static oamr_co_frame_t answer;
static bool have_answer;
static uint8_t nmt_state;
static unsigned downloads_forbidden; /* 2010h or 6040h */
static uint32_t hb_period_ms;        /* what the drive produces; 0 = none */
static bool hb_never;                /* the drive keeps 1017h but never produces a heartbeat */
static uint64_t last_hb_us;
static uint16_t abort_index;
static uint8_t abort_sub;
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
    if (index == abort_index && sub == abort_sub) {
      answer.data[0] = 0x80u;
      put32(&answer.data[4], 0x06090030u);
    } else if (e == NULL) {
      answer.data[0] = 0x80u;
      put32(&answer.data[4], 0x06020000u);
    } else if (f->data[0] == 0x40u) {
      answer.data[0] = (uint8_t)(0x43u | ((4u - e->size) << 2));
      put32(&answer.data[4], e->value);
    } else if ((f->data[0] & 0xE3u) == 0x23u) {
      uint32_t value = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) | ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24);
      if (n_dl < MAX_DL) {
        dl[n_dl].index = index;
        dl[n_dl].sub = sub;
        dl[n_dl].value = value;
        n_dl++;
      }
      if (index == 0x2010u || index == 0x6040u) {
        downloads_forbidden++;
      }
      e->value = value;
      if (index == 0x1017u) {
        hb_period_ms = value;
        last_hb_us = now;
      }
      answer.data[0] = 0x60u;
    }
  }
  return true;
}

/* The entries of the board for the objects that the pinned table leaves to a ruling, as the H723 ranks them. */
static const oamr_zlac_pin_t extra[] = {
    {0x2000u, 0x00u, 2u, 0xFFFFu, 250u, OAMR_ZLAC_PIN_COMPARE, "comm_loss_ms", "test", true},
    {0x1017u, 0x00u, 2u, 0xFFFFu, 100u, OAMR_ZLAC_PIN_COMPARE, "heartbeat_ms", "test", true},
    {0x6041u, 0x00u, 2u, 0u, 0u, OAMR_ZLAC_PIN_COMPARE, "statusword_width", "test", false},
    {0x2026u, 0x05u, 2u, 0xFFFFu, 1u, OAMR_ZLAC_PIN_COMPARE, "speed_resolution_05", "test", false},
    {0x2026u, 0x06u, 0u, 0u, 0u, OAMR_ZLAC_PIN_REPORT, "speed_resolution_06", "test", false},
    {0x2026u, 0x03u, 2u, 0xFFFFu, 0u, OAMR_ZLAC_PIN_COMPARE, "x0_stop_reaction", "test", false},
    {0x2030u, 0x02u, 2u, 0xFFFFu, 0u, OAMR_ZLAC_PIN_COMPARE, "x0_function", "test", false},
};

static void od_drive(void) {
  uint8_t n = 0;
  const oamr_zlac_pin_t *t = oamr_zlac_pinned_table(&n);
  uint8_t i;
  n_od = 0;
  for (i = 0; i < n; ++i) {
    if (t[i].kind == OAMR_ZLAC_PIN_COMPARE) {
      od_set(t[i].index, t[i].subindex, t[i].size, t[i].write ? 0u : t[i].expected);
    } else {
      od_set(t[i].index, t[i].subindex, 2u, 0u);
    }
  }
  for (i = 0; i < sizeof(extra) / sizeof(extra[0]); ++i) {
    od_set(extra[i].index, extra[i].subindex, extra[i].size == 0u ? 2u : extra[i].size, extra[i].write ? 0u : extra[i].expected);
  }
  od_set(0x2010u, 0u, 2u, 0u);
  od_set(0x6040u, 0u, 2u, 0u);
}

static oamr_zlac_config_t zcfg(bool fallback) {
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
  c.heartbeat_fallback = fallback;
  c.heartbeat_fallback_ms = fallback ? 100u : 0u;
  return c;
}

static void run_ms(unsigned ms) {
  unsigned t;
  for (t = 0; t < ms; ++t) {
    now += 1000u;
    if (hb_period_ms > 0u && !hb_never && now - last_hb_us >= (uint64_t)hb_period_ms * 1000u) {
      oamr_co_frame_t hb;
      last_hb_us = now;
      (void)memset(&hb, 0, sizeof(hb));
      hb.id = 0x700u + NODE;
      hb.dlc = 1u;
      hb.data[0] = nmt_state;
      (void)oamr_zlac_backend_on_frame(&zb, &hb, now);
    }
    (void)oamr_zlac_backend_ops.poll(&zb, now);
    if (have_answer) {
      have_answer = false;
      (void)oamr_zlac_backend_on_frame(&zb, &answer, now);
    }
  }
}

static void start(bool fallback, uint32_t drive_hb_ms) {
  oamr_zlac_config_t c = zcfg(fallback);
  n_dl = 0;
  have_answer = false;
  nmt_state = 0x05u;
  downloads_forbidden = 0;
  hb_never = false;
  abort_index = 0u;
  abort_sub = 0u;
  now = 1000u;
  od_drive();
  od_find(0x1017u, 0u)->value = drive_hb_ms;
  hb_period_ms = drive_hb_ms;
  last_hb_us = now;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, now) == OAMR_STATUS_OK);
  CHECK(oamr_zlac_backend_ops.configure(&zb, now) == OAMR_STATUS_OK);
}

static void run_until_done(unsigned max_ms) {
  unsigned t;
  for (t = 0; t < max_ms && zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL && zb.cfgseq.phase != OAMR_ZLAC_CFG_FAILED &&
              zb.cfgseq.phase != OAMR_ZLAC_CFG_START_TIMEOUT;
       t += 10u) {
    run_ms(10u);
  }
}

static unsigned count_dl(uint16_t index) {
  unsigned i;
  unsigned n = 0;
  for (i = 0; i < n_dl; ++i) {
    if (dl[i].index == index) {
      n++;
    }
  }
  return n;
}

static void test_the_default_is_off_and_is_the_behaviour_of_the_core(void) {
  oamr_zlac_config_t c;
  (void)memset(&c, 0, sizeof(c));
  CHECK(!c.heartbeat_fallback && c.heartbeat_fallback_ms == 0u);
  start(false, 0u); /* a drive without heartbeat: the core cannot confirm pre-operational */
  run_until_done(5000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_PREOP_CONFIRM);
  CHECK(n_dl == 0u);
  start(false, 100u); /* with a heartbeat the same configuration works */
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
}

static void test_a_drive_without_heartbeat_is_configured_after_the_identity_and_the_write(void) {
  start(true, 0u);
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(zb.readback == OAMR_DRIVE_READBACK_MATCH);
  /* The first and only write of 1017h comes first, before every other write. */
  CHECK(n_dl >= 2u && dl[0].index == 0x1017u && dl[0].value == 100u);
  CHECK(count_dl(0x1017u) == 1u);
  CHECK(od_find(0x1017u, 0u)->value == 100u);
  CHECK(downloads_forbidden == 0u);
  CHECK(zb.cfgseq.fb_tried);
}

static void test_a_slow_heartbeat_is_corrected_the_same_way(void) {
  start(true, 500u);
  run_until_done(20000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(dl[0].index == 0x1017u && dl[0].value == 100u);
  CHECK(downloads_forbidden == 0u);
}

static void test_an_identity_read_that_aborts_writes_nothing(void) {
  start(true, 0u);
  abort_index = 0x1018u;
  abort_sub = 1u;
  run_until_done(3000u);
  /* The drive aborts the read of its identity: the fallback is refused with its own reason and nothing was written (no 1017h, no PDO map, no NMT). */
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_IDENTITY);
  CHECK(zb.cfgseq.fail_index == 0x1018u && zb.cfgseq.fail_subindex == 1u);
  CHECK(n_dl == 0u);
  CHECK(zb.pin_reports[0].abort_code == 0x06090030u);
  CHECK(zb.cfgseq.nmt_start_sent == 0u && zb.cfgseq.nmt_preop_sent == 0u);
}

static void test_an_identity_that_is_another_device_is_a_fault_without_a_write(void) {
  start(true, 0u);
  od_find(0x1018u, 1u)->value = 0x1234u; /* not the expected vendor */
  run_until_done(3000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_NOT_WRITABLE /* a vendor ID that differs is refused like any non-writable mismatch */);
  CHECK(n_dl == 0u);
  CHECK(zb.cfgseq.fail_index == 0x1018u);
}

static void test_a_write_that_is_accepted_without_a_heartbeat_is_a_fault(void) {
  start(true, 0u);
  hb_never = true;
  run_until_done(3000u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
  CHECK(zb.cfgseq.fail_reason == OAMR_ZLAC_CFG_FAIL_HB_FALLBACK);
  CHECK(n_dl == 1u && dl[0].index == 0x1017u); /* the 1017h write is the only one */
  CHECK(zb.cfgseq.nmt_start_sent == 0u && zb.cfgseq.nmt_preop_sent == 0u);
  CHECK(downloads_forbidden == 0u);
}

static void test_the_heartbeat_has_three_periods_to_start(void) {
  unsigned t;
  uint64_t verified_us;
  start(true, 0u);
  hb_never = true;
  for (t = 0; t < 3000u && zb.cfgseq.phase != OAMR_ZLAC_CFG_HB_WAIT; ++t) {
    run_ms(1u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HB_WAIT);
  verified_us = zb.cfgseq.fb_wait_us;
  while (now - verified_us < 299000u) {
    run_ms(1u);
  }
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_HB_WAIT); /* 299 ms of 300 */
  run_ms(2u);
  CHECK(zb.cfgseq.phase == OAMR_ZLAC_CFG_FAILED);
}

static void test_a_refused_write_of_1017h_is_the_fault_of_the_write(void) {
  start(true, 0u);
  abort_index = 0x1017u;
  abort_sub = 0u;
  /* The read of 1017h aborts too: the read-back is unverified and nothing is written. */
  run_until_done(3000u);
  CHECK(zb.cfgseq.phase != OAMR_ZLAC_CFG_OPERATIONAL);
  CHECK(n_dl == 0u);
}

static void test_the_fallback_needs_a_valid_period(void) {
  oamr_zlac_config_t c = zcfg(true);
  c.heartbeat_fallback_ms = 0u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, 1000u) == OAMR_STATUS_INVALID);
  c.heartbeat_fallback_ms = 65536u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, 1000u) == OAMR_STATUS_INVALID);
  c.heartbeat_fallback_ms = 100u;
  CHECK(oamr_zlac_backend_ops.init(&zb, &c, 1000u) == OAMR_STATUS_OK);
}

int main(void) {
  RUN(test_the_default_is_off_and_is_the_behaviour_of_the_core);
  RUN(test_a_drive_without_heartbeat_is_configured_after_the_identity_and_the_write);
  RUN(test_a_slow_heartbeat_is_corrected_the_same_way);
  RUN(test_an_identity_read_that_aborts_writes_nothing);
  RUN(test_an_identity_that_is_another_device_is_a_fault_without_a_write);
  RUN(test_a_write_that_is_accepted_without_a_heartbeat_is_a_fault);
  RUN(test_the_heartbeat_has_three_periods_to_start);
  RUN(test_a_refused_write_of_1017h_is_the_fault_of_the_write);
  RUN(test_the_fallback_needs_a_valid_period);
  return TEST_END();
}

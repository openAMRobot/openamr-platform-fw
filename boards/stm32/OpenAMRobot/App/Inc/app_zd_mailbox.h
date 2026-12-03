/* SPDX-License-Identifier: MIT */
/*
 * Option B observation mailbox: a fixed RAM block that a debugger, a test
 * harness or Renode reads (and, in the counter-fake build, writes). It holds
 * the no-output adapter log and the counters the bring-up guide asks for.
 *
 * Counter fake (OAMR_ZD_FAKE_COUNTERS, Debug/Renode only, never the lab
 * image): Renode 1.16.1 has no STM32H723 TIM23 and its STM32_Timer has no
 * encoder mode, so the encoder counters are read from fake_raw[] here,
 * written by the Renode script. Documented host fake for an unsupported
 * peripheral; the real path (app_zd_read_counter) is used otherwise.
 */
#ifndef APP_ZD_MAILBOX_H
#define APP_ZD_MAILBOX_H

#include <stdint.h>

#define APP_ZD_MAILBOX_MAGIC 0x5A44424DU /* "ZDBM" */
#define APP_ZD_MAILBOX_LOG 16U

typedef struct
{
  uint32_t at_ms;
  uint8_t event;
  uint8_t wheel;
  uint8_t dir;
  uint8_t pad;
  uint32_t compare;
} app_zd_mailbox_entry_t;

typedef struct
{
  uint32_t magic;
  uint32_t version;       /* 1 */
  uint32_t ticks;         /* 50 Hz control ticks */
  uint32_t tick_overruns;
  uint32_t max_tick_us;
  uint32_t inhibit;       /* oamr_drive_status_t.inhibit */
  uint32_t state;         /* oamr_drive_status_t.state */
  uint32_t outputs_enabled;
  uint32_t real_output;   /* 0: no-output adapter */
  uint32_t encoders_ready;
  uint32_t fake_counters; /* 1 in the counter-fake build */
  uint32_t pwm_period;
  int32_t position[2];
  int32_t measured_mrpm[2]; /* milli-rpm */
  int32_t target_mrpm[2];
  uint32_t log_total;
  uint32_t log_by_event[8];
  uint32_t host_ups;
  uint32_t host_downs;
  uint32_t cmd_accepted;
  uint32_t cmd_rejected;
  uint32_t cmd_stale;
  uint32_t counter_read_failures;
  uint32_t jumps[2];
  uint32_t command_timeout_us;
  volatile uint32_t fake_raw[2]; /* written by Renode in the counter-fake build */
  app_zd_mailbox_entry_t log[APP_ZD_MAILBOX_LOG]; /* newest at [log_total % N - 1] */
} app_zd_mailbox_t;

extern volatile app_zd_mailbox_t app_zd_mailbox;

#endif /* APP_ZD_MAILBOX_H */

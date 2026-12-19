/* SPDX-License-Identifier: MIT */
/*
 * The host interface observer: counters are edges stamped with the LOCAL clock; a stale counter at start is no event; the windows are the
 * owner's (/cmd_vel 200 ms, host heartbeat 500 ms); a clock that goes back is "not fresh".
 */
#include "test_harness.h"

#include "oamr/host_if.h"

#include <stddef.h>
#include <string.h>

#define MS 1000u

static const oamr_host_observer_config_t cfg = {200u * MS, 500u * MS};

static void test_the_counters_at_start_are_not_events(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap = {1.0f, 2.0f, 77u, 88u, 99u, 55u};
  oamr_host_events_t ev;

  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  oamr_host_observer_update(&o, &snap, 1000u, &ev);
  CHECK(!ev.new_command && !ev.new_heartbeat && !ev.enable_edge && !ev.fault_reset_edge);
  CHECK(!oamr_host_heartbeat_alive(&o, 1000u));
  CHECK(!oamr_host_command_fresh(&o, 0u, 1000u));
}

static void test_a_new_counter_is_stamped_with_the_local_time(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;

  (void)memset(&snap, 0, sizeof(snap));
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  snap.linear_mps = 0.25f;
  snap.angular_rps = -0.5f;
  snap.cmd_seq = 1u;
  oamr_host_observer_update(&o, &snap, 5000u, &ev);
  CHECK(ev.new_command && ev.linear_mps == 0.25f && ev.angular_rps == -0.5f && ev.command_us == 5000u);
  CHECK(!ev.new_heartbeat && !ev.enable_edge);
  /* The same counter again: no event, the stamp stays. */
  oamr_host_observer_update(&o, &snap, 9000u, &ev);
  CHECK(!ev.new_command);
  CHECK(o.cmd_stamp_us == 5000u);
  CHECK(o.commands_seen == 1u);
}

static void test_the_command_is_fresh_for_200_ms_and_the_heartbeat_alive_for_500_ms(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;

  (void)memset(&snap, 0, sizeof(snap));
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  snap.cmd_seq = 1u;
  snap.host_hb_seq = 1u;
  oamr_host_observer_update(&o, &snap, 10000u, &ev);
  CHECK(oamr_host_command_fresh(&o, 10000u, 10000u + 200u * MS));
  CHECK(!oamr_host_command_fresh(&o, 10000u, 10000u + 200u * MS + 1u));
  CHECK(oamr_host_heartbeat_alive(&o, 10000u + 500u * MS));
  CHECK(!oamr_host_heartbeat_alive(&o, 10000u + 500u * MS + 1u));
  /* A clock that went back, and no command at all, are never fresh. */
  CHECK(!oamr_host_command_fresh(&o, 10000u, 9000u));
  CHECK(!oamr_host_heartbeat_alive(&o, 9000u));
  CHECK(!oamr_host_command_fresh(&o, 0u, 10000u));
}

static void test_the_enable_request_is_an_edge_and_a_held_counter_is_nothing(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;
  unsigned i;
  unsigned edges = 0u;

  (void)memset(&snap, 0, sizeof(snap));
  snap.enable_seq = 5u; /* non-zero in RAM at start: not a request */
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  for (i = 0; i < 100u; ++i) {
    oamr_host_observer_update(&o, &snap, 1000u + i, &ev);
    edges += ev.enable_edge ? 1u : 0u;
  }
  CHECK(edges == 0u);
  snap.enable_seq = 6u;
  oamr_host_observer_update(&o, &snap, 2000u, &ev);
  CHECK(ev.enable_edge);
  oamr_host_observer_update(&o, &snap, 2001u, &ev);
  CHECK(!ev.enable_edge); /* consumed: one change is one request */
  snap.enable_seq = 0u;   /* wrap or a reset of the adapter: still a change */
  oamr_host_observer_update(&o, &snap, 2002u, &ev);
  CHECK(ev.enable_edge);
  CHECK(o.enable_requests_seen == 2u);
}

static void test_the_layout_is_fixed_and_the_fault_reset_is_an_edge_at_the_end(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;
  unsigned i;
  unsigned edges = 0u;

  /* The offsets of the first five words are what step 2.4 shipped (the Renode tests and the micro-ROS adapter write by offset); the new word is appended. */
  CHECK(offsetof(oamr_host_if_t, linear_mps) == 0u && offsetof(oamr_host_if_t, angular_rps) == 4u);
  CHECK(offsetof(oamr_host_if_t, cmd_seq) == 8u && offsetof(oamr_host_if_t, host_hb_seq) == 12u);
  CHECK(offsetof(oamr_host_if_t, enable_seq) == 16u && offsetof(oamr_host_if_t, fault_reset_seq) == 20u);
  CHECK(sizeof(oamr_host_if_t) == 24u);
  (void)memset(&snap, 0, sizeof(snap));
  snap.fault_reset_seq = 9u; /* non-zero in RAM at start: not a request */
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  for (i = 0; i < 100u; ++i) {
    oamr_host_observer_update(&o, &snap, 1000u + i, &ev);
    edges += ev.fault_reset_edge ? 1u : 0u;
  }
  CHECK(edges == 0u && o.fault_reset_requests_seen == 0u); /* a held counter is nothing */
  snap.fault_reset_seq = 10u;
  oamr_host_observer_update(&o, &snap, 2000u, &ev);
  CHECK(ev.fault_reset_edge && !ev.enable_edge); /* its own edge: an enable request is not a fault reset and the other way round */
  oamr_host_observer_update(&o, &snap, 2001u, &ev);
  CHECK(!ev.fault_reset_edge); /* consumed */
  snap.enable_seq = 1u;
  oamr_host_observer_update(&o, &snap, 2002u, &ev);
  CHECK(ev.enable_edge && !ev.fault_reset_edge);
  CHECK(o.fault_reset_requests_seen == 1u && o.enable_requests_seen == 1u);
}

static void test_a_clock_discontinuity_forgets_the_receipt_times(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;

  (void)memset(&snap, 0, sizeof(snap));
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  snap.host_hb_seq = 1u;
  snap.cmd_seq = 1u;
  oamr_host_observer_update(&o, &snap, 5000u, &ev);
  CHECK(oamr_host_heartbeat_alive(&o, 5100u) && oamr_host_command_fresh(&o, ev.command_us, 5100u));
  oamr_host_observer_forget_times(&o);
  CHECK(!oamr_host_heartbeat_alive(&o, 5100u) && !oamr_host_command_fresh(&o, 0u, 5100u)); /* nothing is alive or fresh until it arrives again */
  snap.host_hb_seq = 2u;
  oamr_host_observer_update(&o, &snap, 9000u, &ev);
  CHECK(oamr_host_heartbeat_alive(&o, 9100u));
  oamr_host_observer_forget_times(NULL);
}

static void test_bad_arguments_are_refused(void) {
  oamr_host_observer_t o;
  oamr_host_if_t snap;
  oamr_host_events_t ev;
  oamr_host_observer_config_t bad = {0u, 500u * MS};

  (void)memset(&snap, 0, sizeof(snap));
  CHECK(!oamr_host_observer_init(NULL, &cfg, &snap));
  CHECK(!oamr_host_observer_init(&o, NULL, &snap));
  CHECK(!oamr_host_observer_init(&o, &cfg, NULL));
  CHECK(!oamr_host_observer_init(&o, &bad, &snap));
  CHECK(oamr_host_observer_init(&o, &cfg, &snap));
  snap.cmd_seq = 1u;
  oamr_host_observer_update(&o, &snap, 0u, &ev); /* a stamp of 0 means "none": never given */
  CHECK(!ev.new_command);
}

int main(void) {
  RUN(test_the_counters_at_start_are_not_events);
  RUN(test_a_new_counter_is_stamped_with_the_local_time);
  RUN(test_the_command_is_fresh_for_200_ms_and_the_heartbeat_alive_for_500_ms);
  RUN(test_the_enable_request_is_an_edge_and_a_held_counter_is_nothing);
  RUN(test_the_layout_is_fixed_and_the_fault_reset_is_an_edge_at_the_end);
  RUN(test_a_clock_discontinuity_forgets_the_receipt_times);
  RUN(test_bad_arguments_are_refused);
  return TEST_END();
}

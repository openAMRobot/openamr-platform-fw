/* SPDX-License-Identifier: MIT */
#ifndef BOARD_BMS_H
#define BOARD_BMS_H

#include "oamr/battery_fw6.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The Daly BMS on FDCAN2 and FW-6, step 2.3. Once per main-loop pass (board_bms_poll): the receive queue of FDCAN2 is decoded
 * (firmware/bms_daly), the query 0x0400FF80 goes out every poll period when the bus is healthy and the transmit side idle, the BMS
 * freshness and the A input are given to the FW-6 rule (firmware/battery_monitor/battery_fw6), and the result is kept for the drive path.
 *
 * What the drive path takes from here (nothing else is needed, and nothing here touches the drive):
 *   board_bms_fw6_state()        the FW-6 result: fault bits, the voltage source and value, and the motion inhibit request
 *   board_bms_motion_inhibit()   the request alone; true until the battery state is known, whenever a fault bit is set, and if the
 *                                module did not start. A consumer blocks motion while it is true and never enables on it.
 * What the motion supervisor does with it is the owner's decision (docs/hardware/stm32h723/daly-bms-can.md, "FW-6"): proposed there as
 * an input of the supervisor with its own stop cause, a controlled stop, and a refusal of an enable request while it is true.
 *
 * board_bms_record is the readable record (symbol; a debugger, the Renode tests): the settings in use, the counters, the decoded
 * values and the FW-6 result. Every field is 32 bit, in the order of BOARD_BMS_RECORD_FIELDS; the Renode tests take the offsets from the
 * firmware's own header through tools/renode/gen_board_vars.py (board.json), not from a copy.
 */
#define BOARD_BMS_RECORD_MAGIC UINT32_C(0x424D5331) /* "BMS1" */
#define BOARD_BMS_RECORD_VERSION UINT32_C(1)

#define BOARD_BMS_RECORD_FIELDS(X) \
  X(magic) X(version) X(size_bytes) \
  /* the settings in use */ \
  X(board_number) X(poll_period_ms) X(stale_periods) X(require_life) X(pack_max_dv) X(current_abs_max_da) \
  X(fw6_low_battery_mv) X(fw6_hysteresis_mv) X(fw6_disagree_mv) X(fw6_disagree_hysteresis_mv) \
  /* progress: init_fault 0 none, 1 decoder or poll init, 2 FW-6 init, 3 FDCAN2 start */ \
  X(init_fault) X(polls) X(queries_sent) X(queries_skipped) X(query_failed) X(epoch_resets) \
  X(rx_accepted) X(rx_not_bms) X(rx_other_board) X(rx_unknown_id) X(rx_known_not_decoded) X(rx_malformed_length) \
  X(rx_malformed_range) X(rx_error_flagged) X(rx_time_regressed) X(life_repeats) \
  /* the BMS: oamr_bms_health_t, and the decoded values (the current as a two's complement 32-bit number) */ \
  X(health) X(total0_valid) X(pack_dv) X(current_da) X(soc_dpct) X(life) \
  X(total0_rx_us_lo) X(total0_rx_us_hi) X(progress_us_lo) X(progress_us_hi) X(now_us_lo) X(now_us_hi) \
  X(cell_stats_valid) X(cell_max_mv) X(cell_min_mv) X(cell_diff_mv) X(cell_max_no) X(cell_min_no) \
  X(temp_stats_valid) X(temp_max_c) X(temp_min_c) X(temp_diff_c) X(temp_max_no) X(temp_min_no) \
  X(mos_valid) X(mos_charge) X(mos_discharge) X(mos_precharge) X(mos_heater) X(mos_fan) \
  X(status1_valid) X(bat_state) X(charger) X(load) X(do_state) X(di_state) \
  X(status2_valid) X(cell_count) X(ntc_count) X(remaining_mah) X(cycles) \
  X(faults_hw_valid) X(faults_hw_0_3) X(faults_hw_4_7) \
  X(fault_pages_seen) X(fault_page1_0_3) X(fault_page1_4_6) X(fault_page2_0_3) X(fault_page2_4_6) \
  X(id00) X(id01) X(id02) X(id03) X(id04) X(id05) X(id06) X(id07) X(id08) X(id09) X(id0a) X(id0b) X(id0c) X(id0d) X(id0e) \
  /* FW-6: oamr_fw6_source_t, the inputs it was given, the counters */ \
  X(fw6_faults) X(fw6_source) X(fw6_voltage_mv) X(fw6_inhibit) X(bms_valid) X(bms_mv) X(a_valid) X(a_mv) \
  X(fw6_low_events) X(fw6_stale_events) X(fw6_disagree_events) X(fw6_no_voltage_events) X(fw6_source_changes) X(fw6_difference_mv)

typedef struct {
#define BOARD_BMS_X_FIELD(name) uint32_t name;
  BOARD_BMS_RECORD_FIELDS(BOARD_BMS_X_FIELD)
#undef BOARD_BMS_X_FIELD
} board_bms_record_t;

extern board_bms_record_t board_bms_record;

/* After the clock and FDCAN2 init: starts FDCAN2 and the decoder, FW-6 and the poll. */
void board_bms_init(void);

/* Once per main-loop pass with the loop's time, after the A reading of the pass. */
void board_bms_poll(uint64_t now_us);

const oamr_fw6_state_t *board_bms_fw6_state(void);
bool board_bms_motion_inhibit(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BMS_H */

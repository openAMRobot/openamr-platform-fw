/* SPDX-License-Identifier: MIT */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include "oamr/debounce.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The discrete inputs, in the order of OAMR_BOARD_INPUT_TABLE: the two E-stop
 * buttons and RESET (dry contacts to ground with pull-ups, wired straight to the GPIO) and
 * the IMU INT1 line. The first three are debounced from the main loop; EXTI
 * only counts edges.
 */
typedef enum {
  BOARD_INPUT_STOP_CH1 = 0,
  BOARD_INPUT_STOP_CH2 = 1,
  BOARD_INPUT_RESET = 2,
  BOARD_INPUT_IMU_INT1 = 3,
  BOARD_INPUT_COUNT = 4
} board_input_id_t;

/* Sets up the debouncers (stable times from oamr_board_config.h). */
void board_io_init(void);

/* Forget the debounced states (after a clock discontinuity). */
void board_io_reset(void);

/*
 * Reads the three debounced inputs once and feeds their debouncers with the
 * boot-relative time. Returns false if any debouncer rejected the sample (a
 * clock that went backwards); an input that is still UNKNOWN is not an error.
 */
bool board_io_poll(uint64_t now_us);

/*
 * Debounced meaning with the configured contact sense applied. Until an input
 * has been stable once, or while its sense is not set, an E-stop reads as
 * pressed and RESET as not pressed (the safe side of each).
 */
bool board_io_estop_pressed(board_input_id_t stop);
bool board_io_reset_pressed(void);
oamr_debounce_state_t board_io_level_state(board_input_id_t input);

/* Raw level of the IMU INT1 pin (true = high), and EXTI edges counted per input. */
bool board_io_imu_int1_level(void);
uint32_t board_io_edge_count(board_input_id_t input);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_IO_H */

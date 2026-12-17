/* SPDX-License-Identifier: MIT */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include "board_y32.h"
#include "oamr/debounce.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The discrete inputs, in the order of OAMR_BOARD_INPUT_TABLE: the IMU INT1 line and the PNOZ s3 Y32 input (PC8).
 * Architecture E (7.17-K) removed the E-stop and RESET contact inputs. EXTI only counts edges of both; the Y32
 * level is read and debounced from the main loop with the portable debouncer (firmware/safety_io, debounce.h),
 * which starts "unknown".
 */
typedef enum {
  BOARD_INPUT_IMU_INT1 = 0,
  BOARD_INPUT_Y32 = 1,
  BOARD_INPUT_COUNT = 2
} board_input_id_t;

/* Sets up the Y32 debouncer (stable time OAMR_Y32_STABLE_US from oamr_board_config.h). */
void board_io_init(void);

/* Forget the debounced state (after a clock discontinuity). */
void board_io_reset(void);

/*
 * Reads the Y32 pin once and feeds its debouncer with the boot-relative time. Returns false if the debouncer
 * rejected the sample (a clock that went backwards); an input that is still UNKNOWN is not an error.
 */
bool board_io_poll(uint64_t now_us);

/*
 * Debounced level of the PC8 pin (electrical: HIGH or LOW), UNKNOWN until the level has been stable once and after a
 * sampling gap or a clock discontinuity. With the optocoupler, LOW is "safety contacts closed". What the state means for
 * motion is step 2.2 (open or unknown is a stop); nothing here acts on it.
 */
oamr_debounce_state_t board_io_y32_state(void);

/* The same, as contacts: unknown, open or closed (OAMR_Y32_CONTACTS_CLOSED_LEVEL applied). */
board_y32_contacts_t board_io_y32_contacts(void);

/* Raw level of the IMU INT1 pin (true = high), and EXTI edges counted per input. */
bool board_io_imu_int1_level(void);
uint32_t board_io_edge_count(board_input_id_t input);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_IO_H */

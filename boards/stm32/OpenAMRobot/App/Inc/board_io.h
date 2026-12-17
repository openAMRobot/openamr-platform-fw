/* SPDX-License-Identifier: MIT */
#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * The discrete inputs, in the order of OAMR_BOARD_INPUT_TABLE. Architecture E (7.17-K) removed the E-stop and
 * RESET contact inputs, so the only one is the IMU INT1 line; EXTI only counts its edges. A debounced input
 * (the PNOZ s3 Y32 diagnostic input, once its pin is approved) is added here with the portable debouncer
 * (firmware/safety_io, debounce.h), which starts "unknown".
 */
typedef enum {
  BOARD_INPUT_IMU_INT1 = 0,
  BOARD_INPUT_COUNT = 1
} board_input_id_t;

/* Raw level of the IMU INT1 pin (true = high), and EXTI edges counted per input. */
bool board_io_imu_int1_level(void);
uint32_t board_io_edge_count(board_input_id_t input);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_IO_H */

/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_SAFE_LEVEL_H
#define TEENSY_ZD_SAFE_LEVEL_H
/*
 * Safe (inactive) level of each of the six motor outputs (fix3.2 item 2).
 * One compile-time value per pin, applied from this one table by:
 *   - the earliest boot hook (startup_middle_hook, before the USB delay),
 *   - teensy_zd_board_safe_start() and every neutral path (PIT cutoff, the
 *     latched PIT re-applying neutral every 1 ms, disable, refused writes,
 *     zero duty), and
 *   - the T1 fault kill: the naked handler walks rows built from this table.
 *
 *   LOW    GPIO output driving LOW
 *   HIGH   GPIO output driving HIGH
 *   HIGHZ  GPIO input, no pull-up, no pull-down, no keeper (released)
 *
 * Direction outputs, default: DIRECT wiring to the ZBLD.C20 FWD (DI1) and
 * REV (DI2) inputs, Teensy GND tied to drive COM. Each DI is pulled to +5 V
 * by 10 kOhm inside the drive; DI to COM = RUN; FWD and REV together are
 * forbidden (manual V1.02, section 4.1.2). So:
 *   off = HIGHZ: GPIO input, pull and keeper off; the drive's 10 kOhm sets
 *         the level;
 *   run = LOW, open drain: pad ODE set while still an input, latch LOW,
 *         then GDIR output. The pin is never driven HIGH and never
 *         push-pull.
 * Reset is not this state: the NXP reset value of these pads is mux 0x5
 * (GPIO), GDIR input, pad 0x10B0 (keeper enabled); the early hook
 * (startup_middle_hook) clears the keeper. Firmware cannot guarantee the DI
 * level in ROM boot, the bootloader or a brown-out, and with the Teensy
 * unpowered a live drive can back-feed it through the pad clamps and pull
 * both DIs LOW (= RUN on both). Mitigation: power order (Teensy on first,
 * drives last; drives off first) and the independent DC cut-off of each
 * drive. Teensy 4.0 pads are not 5 V tolerant: with the logic powered and
 * the pin off, about 0.15 mA flows per pin from the drive's 10 kOhm into the
 * pad clamp diode (accepted for the bench).
 *
 * An active-high interface between the Teensy and the drive (LOW at its
 * input = terminal released, the fix3.1 L298-style levels) can still be
 * built with -D OAMR_SAFE_<output>=OAMR_SAFE_LOW -D OAMR_ZD_DIR_ACTIVE_LEVEL=1;
 * never with direct wiring, where LOW = RUN. The build warns for it.
 *
 * PWM (pins 1 and 5, not wired in Stage 1): the duty path is not inverted
 * (analogWrite duty = high time). A PWM safe level other than LOW is only
 * meaningful for an interface that treats a steady HIGH or open input as
 * zero speed.
 */
#include <stdbool.h>
#include <stdint.h>

#define OAMR_SAFE_LOW 0
#define OAMR_SAFE_HIGH 1
#define OAMR_SAFE_HIGHZ 2

#ifndef OAMR_SAFE_LEFT_PWM
#define OAMR_SAFE_LEFT_PWM OAMR_SAFE_LOW
#endif
#ifndef OAMR_SAFE_LEFT_FWD
#define OAMR_SAFE_LEFT_FWD OAMR_SAFE_HIGHZ
#endif
#ifndef OAMR_SAFE_LEFT_REV
#define OAMR_SAFE_LEFT_REV OAMR_SAFE_HIGHZ
#endif
#ifndef OAMR_SAFE_RIGHT_PWM
#define OAMR_SAFE_RIGHT_PWM OAMR_SAFE_LOW
#endif
#ifndef OAMR_SAFE_RIGHT_FWD
#define OAMR_SAFE_RIGHT_FWD OAMR_SAFE_HIGHZ
#endif
#ifndef OAMR_SAFE_RIGHT_REV
#define OAMR_SAFE_RIGHT_REV OAMR_SAFE_HIGHZ
#endif
/* Level a direction output is driven to when that direction runs: 0 LOW
 * (open drain), 1 HIGH (push-pull, active-high interface only). Must differ
 * from a direction output's driven safe level. */
#ifndef OAMR_ZD_DIR_ACTIVE_LEVEL
#define OAMR_ZD_DIR_ACTIVE_LEVEL 0
#endif

#define OAMR_SAFE_VALID(l) ((l) == OAMR_SAFE_LOW || (l) == OAMR_SAFE_HIGH || (l) == OAMR_SAFE_HIGHZ)
#if !OAMR_SAFE_VALID(OAMR_SAFE_LEFT_PWM) || !OAMR_SAFE_VALID(OAMR_SAFE_LEFT_FWD) || \
    !OAMR_SAFE_VALID(OAMR_SAFE_LEFT_REV) || !OAMR_SAFE_VALID(OAMR_SAFE_RIGHT_PWM) || \
    !OAMR_SAFE_VALID(OAMR_SAFE_RIGHT_FWD) || !OAMR_SAFE_VALID(OAMR_SAFE_RIGHT_REV)
#error "OAMR_SAFE_* must be OAMR_SAFE_LOW, OAMR_SAFE_HIGH or OAMR_SAFE_HIGHZ"
#endif
#if OAMR_ZD_DIR_ACTIVE_LEVEL != 0 && OAMR_ZD_DIR_ACTIVE_LEVEL != 1
#error "OAMR_ZD_DIR_ACTIVE_LEVEL must be 0 (LOW) or 1 (HIGH)"
#endif
/* A driven safe level equal to the run level would make "safe" = "run". */
#define OAMR_SAFE_IS_RUN(l) ((l) != OAMR_SAFE_HIGHZ && (l) == OAMR_ZD_DIR_ACTIVE_LEVEL)
#if OAMR_SAFE_IS_RUN(OAMR_SAFE_LEFT_FWD) || OAMR_SAFE_IS_RUN(OAMR_SAFE_LEFT_REV) || \
    OAMR_SAFE_IS_RUN(OAMR_SAFE_RIGHT_FWD) || OAMR_SAFE_IS_RUN(OAMR_SAFE_RIGHT_REV)
#error "a direction output's safe level equals OAMR_ZD_DIR_ACTIVE_LEVEL (safe would be run)"
#endif
/* A released (HIGH-Z) direction output is an open-drain line: it runs LOW. */
#if OAMR_ZD_DIR_ACTIVE_LEVEL != 0 &&                                                 \
    (OAMR_SAFE_LEFT_FWD == OAMR_SAFE_HIGHZ || OAMR_SAFE_LEFT_REV == OAMR_SAFE_HIGHZ ||   \
     OAMR_SAFE_RIGHT_FWD == OAMR_SAFE_HIGHZ || OAMR_SAFE_RIGHT_REV == OAMR_SAFE_HIGHZ)
#error "a HIGH-Z direction output runs LOW (open drain): OAMR_ZD_DIR_ACTIVE_LEVEL must be 0"
#endif

/* Order shared by the boot hook, the neutral paths and the fault kill rows:
 * FWD/REV left, FWD/REV right, then PWM left, right. */
#define OAMR_MOTOR_OUTPUTS 6u
typedef struct {
    uint8_t pin;
    uint8_t level; /* OAMR_SAFE_* */
} oamr_safe_out_t;
#define OAMR_SAFE_OUTPUTS_INIT                                                        \
    {                                                                                 \
        {MOTOR1_IN_A, OAMR_SAFE_LEFT_FWD}, {MOTOR1_IN_B, OAMR_SAFE_LEFT_REV},         \
        {MOTOR2_IN_A, OAMR_SAFE_RIGHT_FWD}, {MOTOR2_IN_B, OAMR_SAFE_RIGHT_REV},       \
        {MOTOR1_PWM, OAMR_SAFE_LEFT_PWM}, {MOTOR2_PWM, OAMR_SAFE_RIGHT_PWM},          \
    }

/* One row of the T1 kill table, walked by the naked oamr_fault_entry. Word
 * offsets are part of its assembly (CI checks them):
 *   0 latch register (GPIO DR_SET for HIGH, DR_CLEAR otherwise), 4 bit
 *   8 GDIR register, 12 GDIR bits to set (bit for LOW/HIGH, 0 for HIGHZ)
 *   16 pad control register, 20 pad value (DSE 7, no pull, no keeper)
 *   24 mux register (written ALT5 | SION = GPIO), 28 configured level
 * The handler writes, per row: [8] &= ~bit (released first, so a HIGH-Z
 * row never drives its new latch); [0] = bit; [8] |= [12]; and after all
 * rows: [16] = [20]; [24] = 0x15. */
typedef struct {
    uint32_t latch_reg;
    uint32_t bit;
    uint32_t gdir_reg;
    uint32_t gdir_out;
    uint32_t pad_reg;
    uint32_t pad_val;
    uint32_t mux_reg;
    uint32_t level;
} oamr_kill_row_t;
#define OAMR_KILL_ROW_BYTES 32u
#define OAMR_KILL_MUX_GPIO 0x15u
#define OAMR_KILL_PAD_RELEASED 0x38u /* IOMUXC_PAD_DSE(7): no PKE, as pinMode(INPUT/OUTPUT) */
#define OAMR_PAD_OPEN_DRAIN 0x838u   /* IOMUXC_PAD_DSE(7) | IOMUXC_PAD_ODE: no PKE */

#ifdef __cplusplus
extern "C" {
#endif

static inline void oamr_kill_row_make(oamr_kill_row_t *r, uint32_t level, uint32_t set_reg,
                                      uint32_t clear_reg, uint32_t bit, uint32_t gdir_reg,
                                      uint32_t pad_reg, uint32_t mux_reg)
{
    r->latch_reg = level == OAMR_SAFE_HIGH ? set_reg : clear_reg;
    r->bit = bit;
    r->gdir_reg = gdir_reg;
    r->gdir_out = level == OAMR_SAFE_HIGHZ ? 0u : bit;
    r->pad_reg = pad_reg;
    r->pad_val = OAMR_KILL_PAD_RELEASED;
    r->mux_reg = mux_reg;
    r->level = level;
}

/* The row carries exactly the configured level for that pin. */
static inline bool oamr_kill_row_matches(const oamr_kill_row_t *r, uint32_t level,
                                         uint32_t set_reg, uint32_t clear_reg, uint32_t bit,
                                         uint32_t gdir_reg, uint32_t pad_reg, uint32_t mux_reg)
{
    oamr_kill_row_t want;
    oamr_kill_row_make(&want, level, set_reg, clear_reg, bit, gdir_reg, pad_reg, mux_reg);
    return r->latch_reg == want.latch_reg && r->bit == want.bit && r->bit != 0u &&
           r->gdir_reg == want.gdir_reg && r->gdir_out == want.gdir_out &&
           r->pad_reg == want.pad_reg && r->pad_val == want.pad_val &&
           r->mux_reg == want.mux_reg && r->level == want.level;
}

#ifdef __cplusplus
}
#endif

#endif

// SPDX-License-Identifier: MIT
// Real Teensy 4.0 outputs with a hardware-timer cutoff. The ISR never calls
// the portable controller: it owns only its volatile latch, clock and neutral GPIO.
#include "teensy_zd_board.h"
#ifndef OAMR_TEENSY_HOST_TEST
/* Each chain entry reaches memory before its vector slot does. */
#define OAMR_FAULT_BARRIER() asm volatile("dsb" ::: "memory")
#endif
#include "teensy_zd_fault.h"
#include "teensy_zd_safe_level.h"

#include <Arduino.h>
#include <IntervalTimer.h>
#include <stddef.h>
#include <string.h>

/* Teensy newlib sys/types.h defines the BSD alias quad -> quad_t. */
#ifdef quad
#undef quad
#endif

#define ENCODER_USE_INTERRUPTS
#define ENCODER_OPTIMIZE_INTERRUPTS
#include "encoder.h"
#include "lino_base_config.h"

#if !defined(USE_GENERIC_2_IN_MOTOR_DRIVER)
#error "The portable Teensy ZBLD adapter requires the deployed two-direction motor interface"
#endif

typedef struct {
    uint8_t pwm;
    uint8_t fwd;
    uint8_t rev;
} teensy_motor_pin_t;

static const teensy_motor_pin_t motor_pins[OAMR_ZD_WHEELS] = {
    {MOTOR1_PWM, MOTOR1_IN_A, MOTOR1_IN_B},
    {MOTOR2_PWM, MOTOR2_IN_A, MOTOR2_IN_B},
};

/* fix3.2 item 2: the one per-pin safe-level table (teensy_zd_safe_level.h).
 * The boot hook, every neutral path and the fault kill rows read it through
 * safe_outputs(); CI reads it from the ELF and checks that the boot hook and
 * the kill-row builder both load it. */
#if !defined(OAMR_TEENSY_HOST_TEST) &&                                                   \
    (OAMR_SAFE_LEFT_FWD != OAMR_SAFE_HIGHZ || OAMR_SAFE_LEFT_REV != OAMR_SAFE_HIGHZ ||   \
     OAMR_SAFE_RIGHT_FWD != OAMR_SAFE_HIGHZ || OAMR_SAFE_RIGHT_REV != OAMR_SAFE_HIGHZ)
#warning "DIR LEVEL: a FWD/REV output is driven when off (interface build). With direct ZBLD.C20 wiring (DI to COM = RUN, manual V1.02 4.1.2) FWD/REV must be OAMR_SAFE_HIGHZ off and LOW (open drain) run, the default of teensy_zd_safe_level.h"
#endif
extern "C" {
extern const oamr_safe_out_t oamr_motor_safe_outputs[OAMR_MOTOR_OUTPUTS];
__attribute__((used)) const oamr_safe_out_t oamr_motor_safe_outputs[OAMR_MOTOR_OUTPUTS] =
    OAMR_SAFE_OUTPUTS_INIT;
}
/* Table index of each wheel's PWM, FWD and REV output. */
static const uint8_t wheel_outputs[OAMR_ZD_WHEELS][3] = {{4u, 0u, 1u}, {5u, 2u, 3u}};
static_assert(MOTOR1_IN_A != MOTOR1_IN_B && MOTOR2_IN_A != MOTOR2_IN_B, "distinct direction pins");

/* Opaque to the optimiser, so every user really loads the linked table. */
static const oamr_safe_out_t *safe_outputs(void)
{
    const oamr_safe_out_t *t = oamr_motor_safe_outputs;
    asm volatile("" : "+r"(t));
    return t;
}

/* Puts one pin at an OAMR_SAFE_* level, or (mode OUTPUT_OPENDRAIN) runs it
 * LOW. The output latch is written through DR_SET/DR_CLEAR before the pin
 * becomes an output, so no other level is driven on the way; digitalWrite()
 * is not used because on an input it switches a pull resistor on. HIGHZ =
 * pinMode(INPUT): GPIO input, pad DSE 7 without pull or keeper. pinMode also
 * takes a PWM pad from FlexPWM. */
static void pin_set(uint8_t pin, uint8_t level, int mode)
{
#ifdef OAMR_TEENSY_HOST_TEST
    if (level != OAMR_SAFE_HIGHZ) digitalWrite(pin, level == OAMR_SAFE_HIGH ? HIGH : LOW);
#else
    if (level == OAMR_SAFE_HIGH) *portSetRegister(pin) = digitalPinToBitMask(pin);
    else *portClearRegister(pin) = digitalPinToBitMask(pin);
#endif
    pinMode(pin, mode);
}

static void pin_to_level(uint8_t pin, uint8_t level)
{
    pin_set(pin, level, level == OAMR_SAFE_HIGHZ ? INPUT : OUTPUT);
}

/* Run LOW = open drain (pad DSE 7 | ODE, no pull or keeper; latch LOW):
 * the pin sinks the drive's input to COM and can never source HIGH. */
static void pin_run(uint8_t pin)
{
    if (OAMR_ZD_DIR_ACTIVE_LEVEL) pin_set(pin, OAMR_SAFE_HIGH, OUTPUT);
    else pin_set(pin, OAMR_SAFE_LOW, OUTPUT_OPENDRAIN);
}

/* Direction each wheel is running in since its last neutral (fix3.3). */
static volatile uint8_t wheel_running[OAMR_ZD_WHEELS];

static void wheel_to_safe(uint8_t wheel)
{
    const oamr_safe_out_t *t = safe_outputs();
    uint8_t i;
    for (i = 0u; i < 3u; ++i) {
        const oamr_safe_out_t *o = &t[wheel_outputs[wheel][i]];
        pin_to_level(o->pin, o->level);
    }
    wheel_running[wheel] = (uint8_t)OAMR_ZD_DIR_NONE;
}

/* PJRC applies the deployed mounting inversion once. */
static Encoder encoders[OAMR_ZD_WHEELS] = {
    Encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV),
    Encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV),
};

teensy_zd_board_t teensy_zd;
static IntervalTimer safety_timer;
static const uint32_t LOOP_CUTOFF_US = OAMR_ZD_LAB_CONTROL_PERIOD_US + 1000u;

enum {
    CUTOFF_COMMAND = 1u << 0,
    CUTOFF_HOST = 1u << 1,
    CUTOFF_LOOP = 1u << 2,
    CUTOFF_LINK = 1u << 3,
    CUTOFF_SETUP = 1u << 4,
    CUTOFF_TRACE = 1u << 5,
    CUTOFF_GAP = 1u << 6,   /* a PIT expiry was not serviced (coalesced callbacks) */
    CUTOFF_CLOCK = 1u << 7, /* the free-running safety counter did not advance */
    CUTOFF_FOREGROUND = 1u << 8, /* sketch loop (ROS, commands) silent >= 100 ms */
    CUTOFF_STALL = 1u << 9, /* fix3.4: a motion request without encoder progress */
};
/* fix3.4 item 2: after any latch, /debug/enable true is accepted only after a
 * /debug/enable false (which itself latches, so it comes after every earlier
 * trip) at least this long ago; each false allows one attempt. A Bool carries
 * no stamp: the delay is what tells a deliberate re-enable from a true queued
 * before the trip, and by then every command sent before the trip is stale
 * too (CMD-VEL-TIMEOUT, 200 ms). */
static const uint64_t ENABLE_ACK_MIN_US = 200000u;
/* fix3.2 item 1: the control tick does not wait for the foreground, so a
 * stalled sketch loop (USB, XRCE, Wire) would otherwise keep the last command
 * until the command watchdog. The 1 ms safety PIT compares every callback with
 * the last loop pass and latches at >= 100 ms: the hold ends at the first
 * serviced callback at or after the deadline, before a late pass can refresh
 * the stamp. Armed from the first deliberate enable (setup() and the agent
 * search never pass the loop and never drive). */
static const uint32_t FOREGROUND_DEADLINE_US = 100000u;
/* fix3.3 item 1: the PIT alone sees a completed stall only if one of its
 * callbacks falls inside the expired interval (1 ms phase, service latency).
 * So every writer of the stamp, and every loop-context entry point, first
 * checks the old stamp in the same IRQ-masked section: a completed gap of
 * >= 100000 us latches whoever observes it first. */
static bool foreground_expired(uint32_t now32)
{
    return teensy_zd.safety_fg_armed != 0u &&
           (uint32_t)(now32 - teensy_zd.safety_fg_us) >= FOREGROUND_DEADLINE_US;
}

/* Safety time comes from GPT1, free-running at 24 MHz from the crystal
 * (independent of CPU clock, PIT and systick; 32-bit wrap every ~179 s).
 * Elapsed time is the wrap-safe difference of two reads; the PIT callback only
 * decides when to look. One missed PIT expiry latches CUTOFF_GAP. */
static const uint32_t HW_TICKS_PER_US = 24u;
static const uint32_t SAFETY_PERIOD_US = 1000u;
static const uint32_t SERVICE_GAP_US = 2u * SAFETY_PERIOD_US;
#ifdef OAMR_TEENSY_HOST_TEST
static bool hw_counter_start(void) { return true; }
static uint32_t hw_counter_read(void) { return test_hw_count; }
#else
static uint32_t hw_counter_read(void) { return GPT1_CNT; }

static bool hw_counter_start(void)
{
    uint32_t cyc0, cyc1, cnt0, cnt1, want;
    CCM_CCGR1 |= CCM_CCGR1_GPT1_BUS(CCM_CCGR_ON) | CCM_CCGR1_GPT1_SERIAL(CCM_CCGR_ON);
    GPT1_CR = 0u;
    GPT1_PR = 0u; /* PRESCALER24M = 0, PRESCALER = 0: 24 MHz */
    GPT1_IR = 0u;
    GPT1_SR = 0x3Fu;
    GPT1_CR = GPT_CR_EN_24M;
    GPT1_CR = GPT_CR_EN_24M | GPT_CR_CLKSRC(5) | GPT_CR_FRR | GPT_CR_ENMOD;
    GPT1_CR |= GPT_CR_EN;
    /* Refuse a counter that is not at 24 MHz against the CPU cycle counter. */
    cyc0 = ARM_DWT_CYCCNT;
    cnt0 = GPT1_CNT;
    while ((uint32_t)(ARM_DWT_CYCCNT - cyc0) < F_CPU_ACTUAL / 5000u) {}
    cnt1 = GPT1_CNT;
    cyc1 = ARM_DWT_CYCCNT;
    want = (uint32_t)((uint64_t)(uint32_t)(cyc1 - cyc0) * 24000000u / F_CPU_ACTUAL);
    return (uint32_t)(cnt1 - cnt0) >= want - want / 10u &&
           (uint32_t)(cnt1 - cnt0) <= want + want / 10u;
}
#endif

extern "C" bool teensy_output_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir,
                                    uint32_t compare, uint32_t period, uint64_t now_us);
extern "C" bool teensy_output_disable(void *ctx, uint64_t now_us);

/* ---- Control tick interrupt (T3) ----
 * teensy_zd_board_tick() runs in IRQ_SOFTWARE (no other user in this image;
 * CI checks), pended by the 1 ms safety PIT every 20 ms of GPT time. Priority
 * order, highest first: safety PIT 64 < USB/GPIO 128 < control 160 <
 * foreground. Every board entry point the sketch calls holds CtlLock, which
 * masks only the control IRQ in the NVIC (nest-safe; noInterrupts() is not),
 * so the portable controller state has exactly one owner at a time. The
 * safety PIT can still preempt anything. */
static const uint32_t CONTROL_PERIOD_US = OAMR_ZD_LAB_CONTROL_PERIOD_US;
static const uint8_t SAFETY_PRIORITY = 64u;
static const uint8_t CONTROL_PRIORITY = 160u;
#ifdef OAMR_TEENSY_HOST_TEST
static void ctl_irq_pend(void) { ++test_ctl_pends; }
static void ctl_irq_mask(void) { test_ctl_masked = true; }
static void ctl_irq_unmask(void) { test_ctl_masked = false; }
static void ctl_irq_start(void) { test_ctl_priority = CONTROL_PRIORITY; }
#else
static void ctl_isr(void) { teensy_zd_board_tick(); }
static void ctl_irq_pend(void) { NVIC_SET_PENDING(IRQ_SOFTWARE); }
static void ctl_irq_mask(void)
{
    NVIC_DISABLE_IRQ(IRQ_SOFTWARE);
    asm volatile("dsb\nisb" ::: "memory");
}
static void ctl_irq_unmask(void) { NVIC_ENABLE_IRQ(IRQ_SOFTWARE); }
static void ctl_irq_start(void)
{
    attachInterruptVector(IRQ_SOFTWARE, ctl_isr);
    NVIC_SET_PRIORITY(IRQ_SOFTWARE, CONTROL_PRIORITY);
    NVIC_ENABLE_IRQ(IRQ_SOFTWARE);
}
#endif
static uint64_t board_now_us(void);
static uint32_t ctl_lock_depth;
class CtlLock {
public:
    CtlLock() { if (ctl_lock_depth++ == 0u) ctl_irq_mask(); }
    ~CtlLock() { if (--ctl_lock_depth == 0u && teensy_zd.ctl_running != 0u) ctl_irq_unmask(); }
    CtlLock(const CtlLock &) = delete;
    CtlLock &operator=(const CtlLock &) = delete;
};
uint32_t teensy_zd_ctl_lock_depth(void) { return ctl_lock_depth; }

void teensy_zd_timing(teensy_zd_timing_t *timing)
{
    CtlLock lock;
    if (timing == NULL) return;
    noInterrupts();
    timing->ctl_max_gap_us = teensy_zd.ctl_max_gap_us;
    timing->safety_max_gap_us = teensy_zd.safety_max_gap_us;
    timing->fg_max_gap_us = teensy_zd.fg_max_gap_us;
    timing->ctl_ticks = teensy_zd.ctl_ticks;
    interrupts();
}

static uint64_t board_now_locked(void);
static void foreground_check_locked(uint64_t now);

void teensy_zd_foreground_alive(void)
{
    uint32_t now;
    noInterrupts();
    now = (uint32_t)board_now_locked();
    foreground_check_locked(now); /* the old stamp, before it is replaced */
    if (teensy_zd.fg_seen != 0u) {
        const uint32_t gap = now - teensy_zd.fg_alive_us;
        if (gap > teensy_zd.fg_max_gap_us) teensy_zd.fg_max_gap_us = gap;
    }
    teensy_zd.fg_alive_us = now;
    teensy_zd.fg_seen = 1u;
    teensy_zd.safety_fg_us = now; /* one aligned 32-bit store: read by the PIT */
    interrupts();
}

static void ctl_start(uint64_t now_us)
{
    noInterrupts();
    teensy_zd.ctl_req_us = now_us;
    teensy_zd.ctl_running = 1u;
    interrupts();
    ctl_irq_start();
}

static bool safety_latched(void)
{
#ifdef OAMR_TEENSY_SETUP_TRACE
    /* Diagnostic trace images (A/B) never actuate: every output path sees a
     * permanent latch, whatever the enable topic or command traffic does. */
    return true;
#else
    return teensy_zd.safety_isr_latched != 0u || teensy_zd.safety_main_latched != 0u;
#endif
}

/* Neutral = all three outputs of the wheel at their configured safe level,
 * the PWM pad detached from FlexPWM (fix3.2 item 2). analogWrite() re-muxes
 * the pad, with its new duty, only for a nonzero compare. */
static void motor_write_raw(uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare)
{
    const teensy_motor_pin_t *p = &motor_pins[wheel];
    /* fix3.3: the same running direction again only updates the duty: no
     * neutral notch and no GPIO/FlexPWM remux on every control tick. A
     * reversal, zero duty or any neutral path goes through the safe level. */
    if (compare != 0u && dir != OAMR_ZD_DIR_NONE && wheel_running[wheel] == (uint8_t)dir &&
        !safety_latched()) {
        analogWrite(p->pwm, (int)compare);
        return;
    }
    /* Break before make: PWM, FWD and REV are at their safe level (FWD/REV
     * released) before the one direction pin is run, so FWD and REV are
     * never both run on one drive. */
    wheel_to_safe(wheel);
    if (compare != 0u) {
        if (dir == OAMR_ZD_DIR_FWD) pin_run(p->fwd);
        else if (dir == OAMR_ZD_DIR_REV) pin_run(p->rev);
        /* A real ISR may preempt the direction write. Recheck before PWM so
         * an interrupted caller cannot restore power after neutral_raw(). */
        if (safety_latched()) {
            wheel_to_safe(wheel);
            return;
        }
        analogWrite(p->pwm, (int)compare);
        if (dir == OAMR_ZD_DIR_FWD || dir == OAMR_ZD_DIR_REV) wheel_running[wheel] = (uint8_t)dir;
    }
}

static void neutral_raw(void)
{
    motor_write_raw(0u, OAMR_ZD_DIR_NONE, 0u);
    motor_write_raw(1u, OAMR_ZD_DIR_NONE, 0u);
}

/* Caller masks IRQs. Latches exactly as the PIT does; main reconciles. */
static void foreground_check_locked(uint64_t now)
{
    if (!foreground_expired((uint32_t)now)) return;
    if (teensy_zd.safety_isr_latched != 0u) {
        teensy_zd.safety_seen_mask |= CUTOFF_FOREGROUND;
        return;
    }
    neutral_raw();
    teensy_zd.safety_cutoff_mask |= CUTOFF_FOREGROUND;
    ++teensy_zd.safety_cutoffs;
    ++teensy_zd.safety_events;
    teensy_zd.safety_isr_latched = 1u;
}

static void safety_cutoff_isr(void)
{
    uint64_t now;
    uint64_t command;
    uint64_t host;
    uint64_t tick;
    uint32_t mask = 0u;

    uint32_t count;
    uint32_t raw;
    uint64_t ticks;
    uint64_t elapsed;

    if (teensy_zd.safety_running == 0u) return;
    /* Real elapsed time since the last callback, not one period per call: a
     * masked interval spanning several PIT periods delivers one callback. */
    count = hw_counter_read();
    raw = count - teensy_zd.safety_hw_last;
    ticks = (uint64_t)raw + teensy_zd.safety_hw_rem;
    elapsed = ticks / HW_TICKS_PER_US;
    teensy_zd.safety_hw_rem = (uint32_t)(ticks % HW_TICKS_PER_US);
    teensy_zd.safety_hw_last = count;
    now = teensy_zd.safety_now_us + elapsed;
    teensy_zd.safety_now_us = now;
    if (elapsed > teensy_zd.safety_max_gap_us) teensy_zd.safety_max_gap_us = (uint32_t)elapsed;
    if (raw == 0u) mask |= CUTOFF_CLOCK;
    if (elapsed >= SERVICE_GAP_US) mask |= CUTOFF_GAP;
    /* Pace the control tick (T3): it runs in its own lower-priority IRQ, so
     * no foreground I/O (USB, XRCE, Wire) can delay it. */
    if (teensy_zd.ctl_running != 0u && now - teensy_zd.ctl_req_us >= CONTROL_PERIOD_US) {
        teensy_zd.ctl_req_us += CONTROL_PERIOD_US;
        if (now - teensy_zd.ctl_req_us >= CONTROL_PERIOD_US) teensy_zd.ctl_req_us = now;
        ctl_irq_pend();
    }
    command = teensy_zd.safety_cmd_us;
    host = teensy_zd.safety_host_us;
    tick = teensy_zd.safety_tick_us;
    if (now < tick || now - tick >= LOOP_CUTOFF_US) mask |= CUTOFF_LOOP;
    if (command != 0u && (now < command ||
                          now - command >= OAMR_ZD_LAB_COMMAND_TIMEOUT_US)) {
        mask |= CUTOFF_COMMAND;
    }
    if (now < host || now - host > 2000000u) mask |= CUTOFF_HOST;
    /* Also while latched, so [40] records a stall after another cause (fix3.3). */
    if (foreground_expired((uint32_t)now)) mask |= CUTOFF_FOREGROUND;
    if (teensy_zd.safety_isr_latched != 0u) {
        neutral_raw(); /* remain neutral until deliberate main-loop enable */
        /* Still evaluated while latched (T6): a rearm in progress compares
         * this generation, and the causes stay visible for diagnostics. */
        if (mask != 0u) {
            teensy_zd.safety_seen_mask |= mask;
            ++teensy_zd.safety_events;
        }
        return;
    }
    if (mask == 0u) return;

    /* Do not modify app/backend/session objects in interrupt context. Main
     * reconciles this dedicated latch before any command/activity/link path. */
    neutral_raw();
    teensy_zd.safety_cutoff_mask |= mask;
    ++teensy_zd.safety_cutoffs;
    ++teensy_zd.safety_events;
    teensy_zd.safety_isr_latched = 1u;
}

/* The ISR's clock plus the counter time since its last callback, so main
 * and the ISR stamp on the same free-running counter. Caller masks IRQs
 * (noInterrupts()/interrupts() do not nest on target). */
static uint64_t board_now_locked(void)
{
    return teensy_zd.safety_now_us +
           ((uint64_t)(uint32_t)(hw_counter_read() - teensy_zd.safety_hw_last) +
            teensy_zd.safety_hw_rem) / HW_TICKS_PER_US;
}

static uint64_t board_now_us(void)
{
    uint64_t now;
    noInterrupts();
    now = board_now_locked();
    interrupts();
    return now;
}

/* Rearm commit check under the caller's IRQ mask (T6): real elapsed time
 * against the new baseline, and an ISR that is overdue counts as a gap even
 * though it has not run yet. */
static bool rearm_baseline_holds(void)
{
    const uint64_t now = board_now_locked();
    const uint32_t since_isr_us =
        (uint32_t)(((uint64_t)(uint32_t)(hw_counter_read() - teensy_zd.safety_hw_last) +
                    teensy_zd.safety_hw_rem) / HW_TICKS_PER_US);
    const uint64_t tick = teensy_zd.safety_tick_us;
    const uint64_t host = teensy_zd.safety_host_us;
    return teensy_zd.safety_running != 0u && now >= tick && now - tick < LOOP_CUTOFF_US &&
           now >= host && now - host <= 2000000u && since_isr_us < SERVICE_GAP_US &&
           (uint32_t)((uint32_t)now - teensy_zd.safety_fg_us) < FOREGROUND_DEADLINE_US;
}

static void safety_reconcile(uint64_t now_us)
{
    bool latched;
    noInterrupts();
    foreground_check_locked(board_now_locked());
    if (teensy_zd.safety_isr_latched != 0u) teensy_zd.safety_main_latched = 1u;
    latched = safety_latched();
    interrupts();
    if (latched) {
        /* A cutoff is a session disconnect, not an invented encoder fault.
         * The next deliberate enable must seed fresh encoder observations. */
        oamr_zd_output_provider_disable(&teensy_zd.provider, now_us);
        teensy_zd.app.host_loss_latched = true;
    }
}

static void safety_disable(uint64_t now_us, uint32_t cause)
{
    noInterrupts();
    if (teensy_zd.safety_isr_latched == 0u) ++teensy_zd.safety_cutoffs;
    teensy_zd.safety_isr_latched = 1u;
    teensy_zd.safety_main_latched = 1u;
    teensy_zd.safety_cutoff_mask |= cause;
    neutral_raw();
    interrupts();
    oamr_zd_output_provider_disable(&teensy_zd.provider, now_us);
    teensy_zd.app.host_loss_latched = true;
}

/* fix3.4 item 1: a stall trip of the portable supervisor (both outputs already
 * neutral in the backend) latches the board as well, cause bit 9. */
static void stall_check(uint64_t now_us)
{
    const uint32_t stalls = teensy_zd.app.backend.st.stalls;
    if (stalls == teensy_zd.stall_seen) return;
    teensy_zd.stall_seen = stalls;
    safety_disable(now_us, CUTOFF_STALL);
}

static bool safety_timer_start(void)
{
    if (!hw_counter_start()) return false;
    noInterrupts();
    teensy_zd.safety_hw_last = hw_counter_read();
    teensy_zd.safety_hw_rem = 0u;
    interrupts();
    safety_timer.priority(SAFETY_PRIORITY);
    return safety_timer.begin(safety_cutoff_isr, SAFETY_PERIOD_US);
}

static oamr_zd_output_ops_t output_ops(void)
{
    oamr_zd_output_ops_t ops;
    (void)memset(&ops, 0, sizeof(ops));
    ops.apply = teensy_output_apply;
    ops.disable_all = teensy_output_disable;
    return ops;
}

extern "C" bool teensy_output_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir,
                                    uint32_t compare, uint32_t period, uint64_t now_us)
{
    bool accepted;
    (void)ctx;
    (void)now_us;
    if (wheel >= OAMR_ZD_WHEELS || period != (1u << PWM_BITS) || compare > period ||
        (dir != OAMR_ZD_DIR_NONE && dir != OAMR_ZD_DIR_FWD && dir != OAMR_ZD_DIR_REV) ||
        (dir == OAMR_ZD_DIR_NONE && compare != 0u)) {
        return false;
    }
    noInterrupts();
    accepted = !safety_latched();
    if (accepted) {
        motor_write_raw(wheel, dir, compare == period ? period - 1u : compare);
    } else {
        motor_write_raw(wheel, OAMR_ZD_DIR_NONE, 0u);
    }
    interrupts();
    /* GPIO write confirmation only; not external conditioning or motion. A
     * neutral request is what a latched adapter writes, so it is confirmed:
     * passive sampling while latched must not mark the output uncertain. */
    return accepted || dir == OAMR_ZD_DIR_NONE;
}

extern "C" bool teensy_output_disable(void *ctx, uint64_t now_us)
{
    (void)ctx;
    (void)now_us;
    noInterrupts();
    neutral_raw();
    interrupts();
    return true;
}

extern "C" bool teensy_counter_read(void *ctx, uint8_t wheel, uint32_t *raw)
{
    (void)ctx;
    if (wheel >= OAMR_ZD_WHEELS || raw == NULL) return false;
    *raw = (uint32_t)encoders[wheel].read();
    return true;
}

/* Pin-change interrupts per encoder channel (item 2). Each A/B pin gets a
 * small ISR that counts the edge and then runs the PJRC decoder exactly as
 * its own per-pin ISR would (Encoder::interruptArgs is indexed by pin on
 * Teensy 4). The counts are before quadrature decoding: one channel toggling
 * alone (other channel dead) shows edges on that channel and a decoded count
 * that only rocks between two values. */
static const uint8_t enc_pins[OAMR_ZD_WHEELS][2] = {
    {MOTOR1_ENCODER_A, MOTOR1_ENCODER_B},
    {MOTOR2_ENCODER_A, MOTOR2_ENCODER_B},
};
oamr_i2c_stats_t teensy_zd_i2c;
#ifndef OAMR_TEENSY_HOST_TEST
static volatile uint32_t enc_edges[OAMR_ZD_WHEELS][2];
static inline void enc_edge(uint8_t w, uint8_t ch, uint8_t pin)
{
    Encoder_internal_state_t *st = Encoder::interruptArgs[pin];
    enc_edges[w][ch] = enc_edges[w][ch] + 1u; /* GPIO ISR is the only writer */
    if (st != NULL) Encoder::update(st);
}
static void enc_isr_la(void) { enc_edge(0u, 0u, MOTOR1_ENCODER_A); }
static void enc_isr_lb(void) { enc_edge(0u, 1u, MOTOR1_ENCODER_B); }
static void enc_isr_ra(void) { enc_edge(1u, 0u, MOTOR2_ENCODER_A); }
static void enc_isr_rb(void) { enc_edge(1u, 1u, MOTOR2_ENCODER_B); }
static void encoder_edges_attach(void)
{
    /* Replaces only the PJRC per-pin ISR of these four pins; the decoder
     * state, pull-ups and pin modes set by the Encoder constructors stay. */
    attachInterrupt(MOTOR1_ENCODER_A, enc_isr_la, CHANGE);
    attachInterrupt(MOTOR1_ENCODER_B, enc_isr_lb, CHANGE);
    attachInterrupt(MOTOR2_ENCODER_A, enc_isr_ra, CHANGE);
    attachInterrupt(MOTOR2_ENCODER_B, enc_isr_rb, CHANGE);
}
static uint32_t enc_edge_count(uint8_t w, uint8_t ch) { return enc_edges[w][ch]; }
static uint8_t enc_level(uint8_t pin) { return digitalRead(pin) ? 1u : 0u; }

/* -Wl,--wrap=_ZN6I2Cdev9readBytesEhhhPhtPv (build.sh): the MPU9250 driver's
 * reads come here first (T7). */
extern "C" int8_t __real__ZN6I2Cdev9readBytesEhhhPhtPv(uint8_t dev, uint8_t reg, uint8_t len,
                                                       uint8_t *data, uint16_t timeout,
                                                       void *wire);
extern "C" int8_t __wrap__ZN6I2Cdev9readBytesEhhhPhtPv(uint8_t dev, uint8_t reg, uint8_t len,
                                                       uint8_t *data, uint16_t timeout,
                                                       void *wire)
{
    return oamr_i2c_note(&teensy_zd_i2c,
                         __real__ZN6I2Cdev9readBytesEhhhPhtPv(dev, reg, len, data, timeout, wire),
                         len);
}
#else
static void encoder_edges_attach(void) {}
static uint32_t enc_edge_count(uint8_t w, uint8_t ch) { return test_encoder_edges[w][ch]; }
static uint8_t enc_level(uint8_t pin) { return digitalRead(pin) ? 1u : 0u; }
#endif

void teensy_zd_encoder_diag(teensy_zd_encoder_diag_t *d)
{
    uint8_t w;
    CtlLock lock;
    if (d == NULL) return;
    (void)memset(d, 0, sizeof(*d));
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        const oamr_zd_quad_t *q = &teensy_zd.app.backend.quad[w];
        d->raw[w] = (int32_t)encoders[w].read();
        d->position[w] = teensy_zd.app.backend.st.position[w];
        d->edges[w][0] = enc_edge_count(w, 0u);
        d->edges[w][1] = enc_edge_count(w, 1u);
        d->level[w][0] = enc_level(enc_pins[w][0]);
        d->level[w][1] = enc_level(enc_pins[w][1]);
        d->samples[w] = q->samples;
        d->jumps[w] = q->jumps;
        d->suspect[w] = teensy_zd.app.backend.st.suspect[w];
        d->valid[w] = teensy_zd.app.backend.st.valid[w];
        d->max_edges_per_tick[w] = teensy_zd.enc_edge_max_tick[w];
        d->edge_bursts[w] = teensy_zd.enc_edge_bursts[w];
    }
}

/* Once per control tick: edges since the previous tick, per wheel. */
/* Once per control tick: serviced A+B edges since the previous tick, as a
 * rate over the measured tick interval (gap_us; 0 on the first tick). */
static void encoder_edge_rate(uint64_t gap_us)
{
    uint8_t w;
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
        const uint32_t total = enc_edge_count(w, 0u) + enc_edge_count(w, 1u);
        const uint32_t n = total - teensy_zd.enc_edge_last[w];
        teensy_zd.enc_edge_last[w] = total;
        if (n > teensy_zd.enc_edge_max_tick[w]) teensy_zd.enc_edge_max_tick[w] = n;
        if (gap_us != 0u &&
            (uint64_t)n * 1000000u > (uint64_t)OAMR_TEENSY_EDGE_BURST_PER_S * gap_us) {
            ++teensy_zd.enc_edge_bursts[w];
        }
    }
}

static void teensy_config(oamr_zd_backend_config_t *backend, oamr_drive_control_config_t *drive)
{
    (void)drive;
    backend->quad[0].counter_bits = 32u;
    backend->quad[1].counter_bits = 32u;
    backend->quad[0].invert = false;
    backend->quad[1].invert = false;
}

/* Fault-context motor kill (T1). The Teensy 1.60 core fills every slot of
 * _VectorsRam (the RAM table SCB_VTOR uses) with unused_interrupt_vector,
 * which masks interrupts and waits ~8 s for USB before reset; the 1 ms safety
 * PIT cannot run meanwhile. tempmon_init() then attaches Panic_Temp_isr to
 * the enabled thermal panic IRQ 64 (vector 80, priority 0), which only
 * tail-calls the same handler. fault_kill_install() puts oamr_fault_entry in
 * front of every such slot (teensy_zd_fault.h): HardFault, MemManage,
 * BusFault, UsageFault, NMI, the thermal panic and every IRQ that has no
 * handler. A handler attached later (PIT, GPIO, USB, Wire) replaces the
 * wrapper only for its own, legitimate slot. oamr_fault_entry kills the six
 * motor pins, then tail-jumps to the saved original for that exception number
 * with SP and LR (EXC_RETURN) unchanged, so CrashReport still records the
 * original IPSR and stacked frame.
 *
 * The kill runs inline in the naked entry, before anything else: no call, no
 * stack, no heap, Arduino, interrupt or FlexPWM register (CI disassembles it
 * and fails on any sp/push/branch-with-link). It uses only r0-r3 and r12,
 * which the hardware already stacked, and walks oamr_fault_kill_table, built
 * at install by oamr_fault_rows_build() from the same per-pin safe-level
 * table as the boot hook (FWD/REV 20/21/6/8 first, then PWM 1/5; row layout
 * in teensy_zd_safe_level.h). For each pin it writes DR_SET or DR_CLEAR = bit
 * (output latch at the configured level) and GDIR = (GDIR & ~bit) | out
 * (output for LOW/HIGH, input for HIGH-Z); then for each pad SW_PAD_CTL =
 * DSE 7 without pull/keeper and SW_MUX_CTL_PAD = ALT5|SION (pad owned by
 * GPIO). The direction pins already are GPIO, so the first loop sets them;
 * the PWM pads are detached from FlexPWM whatever its counter does. GPIO and
 * IOMUXC are always clocked; the stores are to device memory and are
 * followed by a DSB. The ZBLD inputs have no brake line in this
 * configuration (USE_SHORT_BRAKE off): the safe state is coast. */
#define OAMR_FAULT_VECTORS 176u /* NVIC_NUM_INTERRUPTS + 16 on the IMXRT1062 */

extern "C" {
oamr_vector_t oamr_fault_chain[OAMR_FAULT_VECTORS];
oamr_kill_row_t oamr_fault_kill_table[OAMR_MOTOR_OUTPUTS];
void oamr_fault_entry(void);
bool oamr_fault_rows_build(void);
}
static_assert(sizeof(oamr_kill_row_t) == OAMR_KILL_ROW_BYTES, "kill row layout");
static_assert(offsetof(oamr_kill_row_t, latch_reg) == 0u && offsetof(oamr_kill_row_t, bit) == 4u &&
              offsetof(oamr_kill_row_t, gdir_reg) == 8u && offsetof(oamr_kill_row_t, gdir_out) == 12u &&
              offsetof(oamr_kill_row_t, pad_reg) == 16u && offsetof(oamr_kill_row_t, pad_val) == 20u &&
              offsetof(oamr_kill_row_t, mux_reg) == 24u, "row offsets used by oamr_fault_entry");
static_assert(OAMR_MOTOR_OUTPUTS == 6u && OAMR_KILL_MUX_GPIO == 0x15u, "oamr_fault_entry immediates");

#ifdef OAMR_TEENSY_HOST_TEST
#define OAMR_REG_SET(pin) test_pin_reg((pin), 1u)
#define OAMR_REG_CLEAR(pin) test_pin_reg((pin), 2u)
#define OAMR_REG_GDIR(pin) test_pin_reg((pin), 3u)
#define OAMR_REG_PAD(pin) test_pin_reg((pin), 4u)
#define OAMR_REG_MUX(pin) test_pin_reg((pin), 5u)
#define OAMR_PIN_BIT(pin) test_pin_bit(pin)
#else
static_assert(IOMUXC_PAD_DSE(7) == OAMR_KILL_PAD_RELEASED && (OAMR_KILL_PAD_RELEASED & IOMUXC_PAD_PKE) == 0u,
              "kill pad value = pinMode(INPUT/OUTPUT) pad: no pull, no keeper");
#define OAMR_REG_SET(pin) ((uint32_t)portSetRegister(pin))
#define OAMR_REG_CLEAR(pin) ((uint32_t)portClearRegister(pin))
#define OAMR_REG_GDIR(pin) ((uint32_t)portModeRegister(pin))
#define OAMR_REG_PAD(pin) ((uint32_t)portControlRegister(pin))
#define OAMR_REG_MUX(pin) ((uint32_t)portConfigRegister(pin))
#define OAMR_PIN_BIT(pin) ((uint32_t)digitalPinToBitMask(pin))
#endif

/* Rows from the safe-level table, then read back against it: [25] and enable
 * require both the vectors and the rows. */
__attribute__((noinline, used)) bool oamr_fault_rows_build(void)
{
    const oamr_safe_out_t *t = safe_outputs();
    bool ok = true;
    unsigned i;
    for (i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t pin = t[i].pin;
        oamr_kill_row_make(&oamr_fault_kill_table[i], t[i].level, OAMR_REG_SET(pin),
                           OAMR_REG_CLEAR(pin), OAMR_PIN_BIT(pin), OAMR_REG_GDIR(pin),
                           OAMR_REG_PAD(pin), OAMR_REG_MUX(pin));
    }
#ifndef OAMR_TEENSY_HOST_TEST
    asm volatile("dsb" ::: "memory");
#endif
    for (i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t pin = t[i].pin;
        ok = ok && OAMR_SAFE_VALID(t[i].level) &&
             oamr_kill_row_matches(&oamr_fault_kill_table[i], t[i].level, OAMR_REG_SET(pin),
                                   OAMR_REG_CLEAR(pin), OAMR_PIN_BIT(pin), OAMR_REG_GDIR(pin),
                                   OAMR_REG_PAD(pin), OAMR_REG_MUX(pin));
    }
    return ok;
}

#ifndef OAMR_TEENSY_HOST_TEST
extern "C" {
void Panic_Temp_isr(void);   /* tempmon.c */
void unused_interrupt_vector(void); /* startup.c */
typedef struct {
    volatile oamr_vector_t *table;
    uint32_t count;
    oamr_vector_t crash;
    oamr_vector_t panic;
    oamr_vector_t entry;
    oamr_vector_t *chain;
} oamr_fault_spec_t;
/* What the installer wraps, as linked addresses: CI reads this from the ELF
 * and compares it with the symbol table (thermal panic and table size). */
extern const oamr_fault_spec_t oamr_fault_manifest;
__attribute__((used)) const oamr_fault_spec_t oamr_fault_manifest = {
    _VectorsRam, NVIC_NUM_INTERRUPTS + 16u, unused_interrupt_vector, Panic_Temp_isr,
    oamr_fault_entry, oamr_fault_chain,
};
}
static_assert(NVIC_NUM_INTERRUPTS + 16u == OAMR_FAULT_VECTORS, "chain covers every vector");
static_assert(IRQ_TEMPERATURE_PANIC + 16u == OAMR_FAULT_THERMAL_VECTOR, "thermal panic vector");

__attribute__((naked, used)) void oamr_fault_entry(void)
{
    asm volatile(
        "movw r0, #:lower16:oamr_fault_kill_table\n"
        "movt r0, #:upper16:oamr_fault_kill_table\n"
        "movs r1, #6\n"
        "1:\n"
        "ldr r2, [r0, #0]\n"
        "ldr r3, [r0, #4]\n"
        "str r3, [r2]\n"           /* DR_SET or DR_CLEAR = bit: configured level */
        "ldr r2, [r0, #8]\n"
        "ldr r12, [r2]\n"
        "bic r12, r12, r3\n"
        "ldr r3, [r0, #12]\n"
        "orr r12, r12, r3\n"
        "str r12, [r2]\n"          /* GDIR = (GDIR & ~bit) | out (0 for HIGH-Z) */
        "adds r0, r0, #32\n"
        "subs r1, r1, #1\n"
        "bne 1b\n"
        "subs r0, r0, #192\n"
        "movs r1, #6\n"
        "movs r3, #0x15\n"
        "2:\n"
        "ldr r2, [r0, #16]\n"
        "ldr r12, [r0, #20]\n"
        "str r12, [r2]\n"          /* SW_PAD_CTL = DSE 7, no pull, no keeper */
        "ldr r2, [r0, #24]\n"
        "str r3, [r2]\n"           /* SW_MUX_CTL_PAD = ALT5 | SION */
        "adds r0, r0, #32\n"
        "subs r1, r1, #1\n"
        "bne 2b\n"
        "dsb\n"
        "mrs r0, ipsr\n"
        "ubfx r0, r0, #0, #9\n"    /* exception number, 9 bits */
        "cmp r0, #176\n"           /* OAMR_FAULT_VECTORS; never larger on this core */
        "it hs\n"
        "movhs r0, #3\n"
        "movw r1, #:lower16:oamr_fault_chain\n"
        "movt r1, #:upper16:oamr_fault_chain\n"
        "ldr r0, [r1, r0, lsl #2]\n"
        "bx r0\n");
}

static bool fault_kill_install(void)
{
    const oamr_fault_spec_t *m = &oamr_fault_manifest;
    /* Opaque to the optimiser: the install really reads the linked manifest
     * (so it is not folded away and CI checks what the code uses). */
    asm volatile("" : "+r"(m));
    const bool rows_ok = oamr_fault_rows_build();
    bool safe;
    /* Interrupts are masked so no attach can interleave with the scan. */
    noInterrupts();
    (void)oamr_fault_wrap_vectors(m->table, m->count, m->crash, m->panic, m->entry, m->chain);
    asm volatile("dsb\nisb" ::: "memory");
    safe = oamr_fault_vectors_safe(m->table, m->count, m->crash, m->panic, m->entry, m->chain);
    interrupts();
    return safe && rows_ok;
}
#else
void oamr_fault_entry(void) {}
static bool fault_kill_install(void)
{
    const bool rows_ok = oamr_fault_rows_build();
    (void)oamr_fault_wrap_vectors(test_vectors, OAMR_TEST_VECTORS, test_crash_handler,
                                  test_panic_isr, oamr_fault_entry, oamr_fault_chain);
    return oamr_fault_vectors_safe(test_vectors, OAMR_TEST_VECTORS, test_crash_handler,
                                   test_panic_isr, oamr_fault_entry, oamr_fault_chain) &&
           rows_ok;
}
#endif

#if defined(OAMR_TEENSY_FAULT_TEST) && !defined(OAMR_TEENSY_HOST_TEST)
/* Minimum pattern that still proves the pin kill (fix3.1). One output only:
 *  'T': left PWM (pin 1) at 10 % duty, all direction pins at their safe level, then the
 *       thermal panic IRQ 64 -> proves the PWM pad is taken from FlexPWM.
 *  'H': left REV (pin 21) at the run level, PWM safe, then a HardFault (udf
 *       under PRIMASK) -> proves a direction GPIO is returned to its safe level.
 * The other four rows of the kill table run the same loop with the linked
 * addresses CI decodes. LED pin 13 goes HIGH immediately before the fault as
 * an independent timing marker (the kill does not touch it; it stays HIGH
 * through the crash wait). Refused unless every fatal vector carries the
 * kill. Interrupts are masked for the 20 ms dwell so the latched PIT cannot
 * neutralise the pin first. */
bool teensy_zd_fault_test(char kind)
{
    if (teensy_zd.fault_vectors_ok == 0u || (kind != 'T' && kind != 'H')) return false;
    noInterrupts();
    neutral_raw();
    if (kind == 'T') {
        analogWrite(motor_pins[0].pwm, (1 << PWM_BITS) / 10);
    } else {
        pin_run(motor_pins[0].rev);
    }
    delayMicroseconds(20000u);
    digitalWrite(LED_BUILTIN, HIGH); /* marker */
    if (kind == 'H') {
        asm volatile("udf #0" ::: "memory"); /* UsageFault, escalated to HardFault */
    } else {
        NVIC_ENABLE_IRQ(IRQ_TEMPERATURE_PANIC);
        NVIC_SET_PENDING(IRQ_TEMPERATURE_PANIC);
        interrupts(); /* priority 0: taken here */
    }
    for (;;) {}
    return false;
}
#endif

/* Earliest software neutral (item 7, fix3.2 item 2): from
 * startup_middle_hook, before the core's ~300 ms USB start-up delay and
 * before any C++ constructor, each of the six motor pins goes to its
 * configured safe level (latch first, then direction; no pull). PWM pads are
 * not yet muxed to FlexPWM at this point. From reset until here (ROM boot,
 * clock and memory set-up) the pads are inputs with the reset keeper: only
 * the external interface defines that interval. */
__attribute__((noinline)) void teensy_zd_board_early_neutral(void)
{
    const oamr_safe_out_t *t = safe_outputs();
    unsigned i;
    for (i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) pin_to_level(t[i].pin, t[i].level);
}

#ifndef OAMR_TEENSY_HOST_TEST
extern "C" void startup_middle_hook(void)
{
    teensy_zd_board_early_neutral();
}
#endif

void teensy_zd_board_safe_start(void)
{
    uint8_t w;
    analogWriteResolution(PWM_BITS);
    neutral_raw();
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) analogWriteFrequency(motor_pins[w].pwm, PWM_FREQUENCY);
    neutral_raw();
    teensy_zd.fault_vectors_ok = fault_kill_install() ? 1u : 0u;
}

/* ---- I2C bus recovery (fix3.3 item 2) ----
 * PJRC's TwoWire::force_clock() (Wire 1.60; wait_idle() calls it when the
 * bus stays busy > 16 ms) did unmasked whole-port GDIR read/modify/writes for
 * SDA 18 / SCL 19. GDIR6 also holds motor pins 20, 21 and 1: a PIT cutoff
 * between its read and its write was undone by the stale write. build.sh
 * patches force_clock() to call oamr_wire_force_clock(), which writes only the
 * SDA/SCL mux, DR_SET/DR_CLEAR and their own GDIR bit, the GDIR write with
 * interrupts masked, so no motor bit written by an interrupt can be lost.
 * CI checks the patched, linked code (tools/ci/check_teensy_wire_recovery.py).
 * The recovery sequence below is closely adapted from PJRC's force_clock()
 * (Wire 1.60, Copyright (c) 2014-2017 Paul Stoffregen, MIT-style terms with
 * the PJRC funding notice): see THIRD_PARTY_NOTICES.md. */
static bool is_motor_pin(uint8_t pin)
{
    const oamr_safe_out_t *t = safe_outputs();
    unsigned i;
    for (i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        if (t[i].pin == pin) return true;
    }
    return false;
}
#ifdef OAMR_TEENSY_HOST_TEST
static void wire_mux(uint8_t pin, uint32_t mux) { test_wire_reg(pin, 5u, mux); }
static void wire_latch(uint8_t pin, bool high) { test_wire_reg(pin, high ? 1u : 2u, test_pin_bit(pin)); }
static bool wire_level(uint8_t pin) { return test_wire_input(pin) != 0; }
void oamr_wire_gdir_output(uint8_t pin)
{
    noInterrupts();
    test_wire_reg(pin, 3u, test_pin_bit(pin));
    interrupts();
}
#else
static void wire_mux(uint8_t pin, uint32_t mux) { *portConfigRegister(pin) = mux; }
static void wire_latch(uint8_t pin, bool high)
{
    if (high) *portSetRegister(pin) = digitalPinToBitMask(pin);
    else *portClearRegister(pin) = digitalPinToBitMask(pin);
}
static bool wire_level(uint8_t pin) { return (*portInputRegister(pin) & digitalPinToBitMask(pin)) != 0u; }
/* The recovery's only GDIR writer; PRIMASK is saved and restored, so it nests. */
__attribute__((noinline, used)) void oamr_wire_gdir_output(uint8_t pin)
{
    volatile uint32_t *const gdir = portModeRegister(pin);
    const uint32_t bit = digitalPinToBitMask(pin);
    uint32_t primask;
    asm volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask)::"memory");
    *gdir = *gdir | bit;
    asm volatile("msr primask, %0" ::"r"(primask) : "memory");
}
#endif

void teensy_zd_wire_restarted(void)
{
    CtlLock lock;
    uint8_t w;
    noInterrupts();
    if (safety_latched() || !teensy_zd.app.backend.out.enabled) {
        neutral_raw();
    } else {
        /* fix3.4: enabled, a wheel the board last left neutral is put back at
         * its safe level; a wheel being driven is not touched. */
        for (w = 0u; w < OAMR_ZD_WHEELS; ++w) {
            if (wheel_running[w] == (uint8_t)OAMR_ZD_DIR_NONE) wheel_to_safe(w);
        }
    }
    interrupts();
}

__attribute__((noinline, used)) bool oamr_wire_force_clock(uint8_t sda_pin, uint8_t scl_pin,
                                                           uint32_t sda_mux, uint32_t scl_mux)
{
    bool ok = false;
    unsigned i;
    if (sda_pin == scl_pin || is_motor_pin(sda_pin) || is_motor_pin(scl_pin)) return false;
    /* Same sequence as PJRC: both pads to GPIO, released high, then up to
     * nine SCL pulses until a slave lets SDA go, then back to LPI2C. */
    wire_mux(sda_pin, OAMR_KILL_MUX_GPIO);
    wire_latch(sda_pin, true);
    oamr_wire_gdir_output(sda_pin);
    wire_mux(scl_pin, OAMR_KILL_MUX_GPIO);
    wire_latch(scl_pin, true);
    oamr_wire_gdir_output(scl_pin);
    delayMicroseconds(10);
    for (i = 0u; i < 9u; ++i) {
        if (wire_level(sda_pin) && wire_level(scl_pin)) {
            ok = true;
            break;
        }
        wire_latch(scl_pin, false);
        delayMicroseconds(5);
        wire_latch(scl_pin, true);
        delayMicroseconds(5);
    }
    wire_mux(sda_pin, sda_mux);
    wire_mux(scl_pin, scl_mux);
    teensy_zd_wire_restarted();
    return ok;
}

void teensy_zd_board_setup(void)
{
    oamr_zd_output_ops_t ops;
    oamr_status_t status;
    uint64_t now_us;

    (void)memset(&teensy_zd, 0, sizeof(teensy_zd));
    teensy_zd_board_safe_start();
    encoder_edges_attach();
    now_us = (uint64_t)micros() + 1u;
    teensy_zd.safety_now_us = now_us;
    teensy_zd.safety_host_us = now_us;
    teensy_zd.safety_tick_us = now_us;
#ifdef OAMR_TEENSY_LATE_PIT
    /* DEBUG ONLY, never for motion (bench test 17 Dec): the safety timer is not
     * started here; teensy_zd_board_start_safety() starts it at the end of setup().
     * Until then both latches are set, so outputs stay neutral and no output path
     * can accept a write; teensy_zd_set_enabled(true) refuses while the timer is off. */
    teensy_zd.safety_isr_latched = 1u;
    teensy_zd.safety_main_latched = 1u;
#else
    if (!safety_timer_start()) {
        teensy_zd.safety_cutoff_mask = CUTOFF_SETUP;
        teensy_zd.safety_cutoffs = 1u;
        teensy_zd.safety_isr_latched = 1u;
        teensy_zd.safety_main_latched = 1u;
        oamr_zd_output_provider_init(&teensy_zd.provider, &teensy_zd.app, &teensy_zd.hooks);
        teensy_zd.boot_disabled = 1u;
        return; /* no real-output app without the independent cutoff */
    }
    teensy_zd.safety_running = 1u;
#endif
#ifdef OAMR_TEENSY_SETUP_TRACE
    teensy_zd.safety_isr_latched = 1u; /* the PIT reapplies neutral every 1 ms */
    teensy_zd.safety_main_latched = 1u;
    teensy_zd.safety_cutoff_mask |= CUTOFF_TRACE;
#endif
    ops = output_ops();
    oamr_zd_output_provider_init(&teensy_zd.provider, &teensy_zd.app, &teensy_zd.hooks);
    status = oamr_zd_app_init_config(&teensy_zd.app, teensy_counter_read, NULL, &ops,
                                     (1u << PWM_BITS), &teensy_zd.hooks, now_us, teensy_config);
    oamr_zd_app_set_encoder_source(&teensy_zd.app, OAMR_ZD_ENC_SOURCE_REAL, true);
    teensy_zd.boot_disabled = 1u;
    if (status != OAMR_STATUS_OK || teensy_zd.fault_vectors_ok == 0u) {
        safety_disable(now_us, CUTOFF_SETUP);
    }
#ifndef OAMR_TEENSY_LATE_PIT
    ctl_start(board_now_us()); /* only now: the app is initialised */
#endif
}

#ifdef OAMR_TEENSY_LATE_PIT
void teensy_zd_board_start_safety(void)
{
    uint64_t now_us = (uint64_t)micros() + 1u;
    neutral_raw();
    noInterrupts();
    teensy_zd.safety_now_us = now_us;
    teensy_zd.safety_host_us = now_us;
    teensy_zd.safety_tick_us = now_us;
    interrupts();
    if (!safety_timer_start()) {
        safety_disable(now_us, CUTOFF_SETUP);
        return; /* safety_running stays 0: enabling is refused */
    }
    teensy_zd.safety_running = 1u;
    ctl_start(board_now_us());
}
#endif

void teensy_zd_board_tick(void)
{
    uint64_t now_us = board_now_us();
    if (teensy_zd.ctl_last_us != 0u && now_us >= teensy_zd.ctl_last_us) {
        const uint64_t gap = now_us - teensy_zd.ctl_last_us;
        if (gap > teensy_zd.ctl_max_gap_us) teensy_zd.ctl_max_gap_us = (uint32_t)gap;
        encoder_edge_rate(gap);
    } else {
        encoder_edge_rate(0u);
    }
    teensy_zd.ctl_last_us = now_us;
    ++teensy_zd.ctl_ticks;
    safety_reconcile(now_us);
    if (safety_latched()) {
        /* Passive sampling only: encoders and odometry stay observable during
         * a cutoff (hand-turn check). Outputs are disabled, the command is
         * cleared and the session is disarmed by the reconcile above; the
         * adapter accepts nothing but neutral while latched. The loop stamp
         * and the provider session are not advanced. */
        (void)oamr_zd_app_tick(&teensy_zd.app, now_us);
        stall_check(now_us);
        safety_reconcile(board_now_us());
        return;
    }
    noInterrupts();
    teensy_zd.safety_tick_us = now_us;
    interrupts();
    (void)oamr_zd_app_tick(&teensy_zd.app, now_us);
    stall_check(now_us);
    oamr_zd_output_provider_tick(&teensy_zd.provider, now_us);
    /* If a long portable operation crossed a deadline, do not leave its
     * software state armed merely because the ISR already neutralised GPIO. */
    safety_reconcile(board_now_us());
}

bool teensy_zd_cmd_vel(const double twist[6])
{
    uint64_t now_us;
    oamr_zd_cmd_result_t result;
    CtlLock lock;
    if (twist == NULL) return false;
    now_us = board_now_us();
    safety_reconcile(now_us);
    if (safety_latched()) return false;
    result = oamr_zd_app_cmd_vel(&teensy_zd.app, twist[0], twist[1], twist[2], twist[3],
                                 twist[4], twist[5], now_us);
    if (result == OAMR_ZD_CMD_ACCEPTED) {
        noInterrupts();
        if (!safety_latched()) teensy_zd.safety_cmd_us = now_us;
        interrupts();
        return true;
    }
    return false;
}

void teensy_zd_tune(const double twist[6])
{
    CtlLock lock;
    if (twist != NULL) {
        (void)oamr_zd_app_tune(&teensy_zd.app, twist[0], twist[1], twist[2], twist[3],
                               twist[4], twist[5]);
    }
}

void teensy_zd_enc_cal(const float *data, uint32_t count)
{
    CtlLock lock;
    (void)oamr_zd_app_enc_cal(&teensy_zd.app, data, count);
}

/* Cause that refuses an enable regardless of the latch, 0 if none. */
static uint32_t enable_blocked(void)
{
#ifdef OAMR_TEENSY_LATE_PIT
    if (teensy_zd.safety_running == 0u) return CUTOFF_SETUP;
#endif
    if (teensy_zd.fault_vectors_ok == 0u) return CUTOFF_SETUP; /* fault kill not on every vector (T1) */
    if (!teensy_zd.app.initialised || !teensy_zd.app.host_up) return CUTOFF_LINK;
    return 0u;
}

void teensy_zd_set_enabled(bool enable)
{
    CtlLock lock;
    uint64_t now_us = board_now_us();
    uint32_t before;
    uint32_t blocked;
    bool ok;
    bool stalled;
    bool latched;
    bool acked;
    /* An enable request that ends an unobserved stall is refused: the stall
     * latches first, and only a later deliberate enable starts a baseline. */
    noInterrupts();
    stalled = teensy_zd.safety_isr_latched == 0u && foreground_expired((uint32_t)board_now_locked());
    foreground_check_locked(board_now_locked());
    interrupts();
    if (!enable) {
        safety_disable(now_us, CUTOFF_LINK);
        /* fix3.4 item 2: acknowledges every latch up to and including this one. */
        teensy_zd.enable_ack_us = now_us;
        teensy_zd.enable_ack_valid = 1u;
        return;
    }
#ifdef OAMR_TEENSY_SETUP_TRACE
    safety_disable(now_us, CUTOFF_TRACE); /* diagnostic image: never enable */
    return;
#endif
    if (stalled) {
        safety_disable(now_us, CUTOFF_FOREGROUND);
        return;
    }
    safety_reconcile(now_us);
    /* fix3.5 item 2: eligibility, the acknowledgement and the new baseline
     * under one mask, so a cutoff cannot land between check and baseline. */
    noInterrupts();
    latched = safety_latched();
    /* fix3.4 item 2: a repeated true while armed is ignored; it neither
     * restarts the timing baseline nor rearms. */
    if (!latched && teensy_zd.safety_fg_armed != 0u) {
        interrupts();
        ++teensy_zd.enable_duplicates;
        return;
    }
    /* From a latched state only after an acknowledgement (ENABLE_ACK_MIN_US).
     * Each acknowledgement allows one attempt. Boot, never latched, is clean. */
    acked = teensy_zd.enable_ack_valid != 0u && now_us >= teensy_zd.enable_ack_us &&
            now_us - teensy_zd.enable_ack_us >= ENABLE_ACK_MIN_US;
    teensy_zd.enable_ack_valid = 0u;
    if (teensy_zd.safety_cutoffs != 0u && !acked) {
        interrupts();
        ++teensy_zd.enable_refused;
        return;
    }
    blocked = enable_blocked();
    if (blocked != 0u) {
        interrupts();
        safety_disable(now_us, blocked);
        return;
    }
    /* Only this deliberate action establishes a new timing baseline. Command
     * traffic, host activity and link-up never clear either cutoff latch. */
    teensy_zd.safety_cmd_us = 0u;
    teensy_zd.safety_host_us = now_us;
    teensy_zd.safety_tick_us = now_us;
    teensy_zd.safety_fg_us = (uint32_t)now_us; /* this call is the sketch loop */
    before = teensy_zd.safety_events;
    interrupts();
    ok = oamr_zd_output_provider_request_enable(&teensy_zd.provider, now_us);
#ifdef OAMR_TEENSY_HOST_TEST
    /* Test-only event delivery (clock/ISR); production makes every decision. */
    if (teensy_zd.safety_rearm_hook != NULL) {
        teensy_zd.safety_rearm_hook(teensy_zd.safety_rearm_hook_ctx);
    }
#endif
    noInterrupts();
    if (ok && before == teensy_zd.safety_events && rearm_baseline_holds() &&
        teensy_zd.app.initialised && teensy_zd.app.host_up) {
        teensy_zd.safety_fg_armed = 1u;
        teensy_zd.safety_isr_latched = 0u;
        teensy_zd.safety_main_latched = 0u;
        interrupts();
    } else {
        interrupts();
        safety_disable(now_us, CUTOFF_LINK);
    }
}

void teensy_zd_host_link(bool up)
{
    CtlLock lock;
    uint64_t now_us = board_now_us();
    safety_reconcile(now_us);
    if (!up) {
        safety_disable(now_us, CUTOFF_LINK);
        teensy_zd.enable_ack_valid = 0u; /* fix3.5 item 3: not carried into the next session */
        return;
    }
    oamr_zd_output_provider_host_link(&teensy_zd.provider, true, now_us);
    noInterrupts();
    if (!safety_latched() && !teensy_zd.app.host_loss_latched) {
        teensy_zd.safety_host_us = now_us;
    }
    interrupts();
}

void teensy_zd_host_activity(void)
{
    CtlLock lock;
    uint64_t now_us = board_now_us();
    safety_reconcile(now_us);
    if (safety_latched()) return;
    oamr_zd_app_host_activity(&teensy_zd.app, now_us);
    noInterrupts();
    if (!safety_latched() && !teensy_zd.app.host_loss_latched) {
        teensy_zd.safety_host_us = now_us;
    }
    interrupts();
}

bool teensy_zd_outputs_enabled(void)
{
    CtlLock lock;
    bool enabled;
    noInterrupts();
    enabled = teensy_zd.app.backend.out.enabled && !safety_latched();
    interrupts();
    return enabled;
}

uint32_t teensy_zd_inhibit(void)
{
    CtlLock lock;
    return oamr_drive_control_status(&teensy_zd.app.ctl)->inhibit;
}

void teensy_zd_debug(oamr_zd_debug_t *debug)
{
    uint8_t w;
    CtlLock lock;
    oamr_zd_app_debug(&teensy_zd.app, debug);
    if (debug == NULL) return;
    /* /debug/left|right z = the PJRC reader count, exactly as the fallback
     * image (f7e52cbc) publishes it. The portable accumulator, which seeds,
     * rejects > 512-count steps and feeds odometry, is /debug/encoders [1]/[9]. */
    for (w = 0u; w < OAMR_ZD_WHEELS; ++w) debug->wheel[w].counts = (int32_t)encoders[w].read();
}

void teensy_zd_odom(oamr_zd_odom_t *odom)
{
    CtlLock lock;
    oamr_zd_app_odom(&teensy_zd.app, odom);
}

bool teensy_zd_odom_take(oamr_zd_odom_t *odom, uint64_t *age_us)
{
    uint64_t now_us;
    bool fresh;
    CtlLock lock;
    if (odom == NULL || age_us == NULL) return false;
    now_us = board_now_us();
    oamr_zd_app_odom(&teensy_zd.app, odom);
    fresh = odom->valid && odom->stamp_us != 0u && odom->stamp_us != teensy_zd.odom_taken_us &&
            now_us >= odom->stamp_us &&
            now_us - odom->stamp_us <= 2u * OAMR_ZD_LAB_CONTROL_PERIOD_US;
    *age_us = 0u;
    if (!fresh) {
        odom->valid = false;
        odom->linear_mps = 0.0f;
        odom->angular_rps = 0.0f;
        return false;
    }
    teensy_zd.odom_taken_us = odom->stamp_us;
    *age_us = now_us - odom->stamp_us;
    return true;
}

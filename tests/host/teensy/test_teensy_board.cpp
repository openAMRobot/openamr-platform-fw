/* Actual Teensy adapter with host Arduino/PIT/encoder doubles. */
#include <cstdio>
#include <cstring>
#include <cstdint>
#include <cmath>
#include "Arduino.h"
#include "IntervalTimer.h"
#include "teensy_zd_board.h"
#include "teensy_zd_command.h"
#include "encoder.h"
#include "lino_base_config.h"
#include "teensy_zd_safe_level.h"
#include "test_harness.h"
uint32_t test_micros;
int test_interrupt_depth;
uint32_t test_hw_count;
void (*test_unmask_hook)(void);
int32_t test_encoder_values[2];
uint32_t test_encoder_edges[2][2];
int test_pin_levels[64];
test_timer_callback_t test_timer_callback;
bool test_timer_available;
unsigned test_timer_starts;
unsigned IntervalTimer::test_timer_period_us;
unsigned char IntervalTimer::test_timer_priority;
unsigned test_ctl_pends;
bool test_ctl_masked;
unsigned char test_ctl_priority;
static int pin_mode[32];
static bool pwm_muxed[32]; /* pad owned by FlexPWM (analogWrite) until the next pinMode */
static bool pulled[32];    /* digitalWrite on an input pin: the core enables a pull */
static bool record_mask;
static bool masked_at_write;
static int pwm[32], gpio[32];
static bool inject_on_forward;
static unsigned gpio_injections;
static unsigned rearm_injections;
extern "C" bool teensy_output_apply(void *ctx, uint8_t wheel, oamr_zd_dir_t dir,
                                    uint32_t compare, uint32_t period, uint64_t now_us);
void analogWriteResolution(uint32_t) {}
void analogWriteFrequency(uint8_t, uint32_t) {}
uint32_t test_pin_reg(uint8_t pin, uint32_t kind) { return (kind << 8) | pin; }
static const oamr_safe_out_t safe_cfg[OAMR_MOTOR_OUTPUTS] = OAMR_SAFE_OUTPUTS_INIT;
static bool is_dir_pin(uint8_t pin)
{
    return pin == MOTOR1_IN_A || pin == MOTOR1_IN_B || pin == MOTOR2_IN_A || pin == MOTOR2_IN_B;
}
/* A direction input is on when the pin pulls it to COM (LOW, direct ZBLD
 * wiring), or drives it HIGH in an active-high interface build. */
static bool dir_pin_on(uint8_t p)
{
    if (OAMR_ZD_DIR_ACTIVE_LEVEL) return pin_mode[p] == OUTPUT && gpio[p] == HIGH;
    return (pin_mode[p] == OUTPUT || pin_mode[p] == OUTPUT_OPENDRAIN) && gpio[p] == LOW;
}
/* ...and the adapter runs it that way: open drain LOW, or push-pull HIGH. */
static bool dir_pin_runs(uint8_t p)
{
    return dir_pin_on(p) && pin_mode[p] == (OAMR_ZD_DIR_ACTIVE_LEVEL ? OUTPUT : OUTPUT_OPENDRAIN);
}
/* Direction pin watch, after every pinMode/digitalWrite double: FWD and REV
 * of one drive on together, or a HIGH-Z (direct-wired) direction pin made a
 * push-pull output (it could then drive HIGH). Never reset; both must stay 0
 * over the whole suite. The on/off transitions are logged in order. */
static unsigned dir_overlaps, dir_push_pull;
static bool dir_was_on[32];
struct dir_edge_t {
    uint8_t pin;
    bool on;
};
static dir_edge_t dir_log[1024];
static unsigned dir_edges;
static void watch_dir_pins(void)
{
    static const uint8_t pairs[2][2] = {{MOTOR1_IN_A, MOTOR1_IN_B}, {MOTOR2_IN_A, MOTOR2_IN_B}};
    for (unsigned w = 0u; w < 2u; ++w) {
        if (dir_pin_on(pairs[w][0]) && dir_pin_on(pairs[w][1])) ++dir_overlaps;
    }
    for (unsigned i = 0u; i < 4u; ++i) {
        const uint8_t p = safe_cfg[i].pin;
        if (safe_cfg[i].level == OAMR_SAFE_HIGHZ && pin_mode[p] == OUTPUT) ++dir_push_pull;
        if (dir_pin_on(p) != dir_was_on[p]) {
            dir_was_on[p] = !dir_was_on[p];
            if (dir_edges < 1024u) dir_log[dir_edges++] = {p, dir_was_on[p]};
        }
    }
}
/* fix3.3 item 2: Arduino-level writes to any of the six motor outputs. */
static unsigned motor_pin_ops, motor_gpio_ops; /* all writes / pinMode and digitalWrite only */
static void note_motor_pin(uint8_t pin, bool gpio_op = true)
{
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        if (safe_cfg[i].pin == pin) {
            ++motor_pin_ops;
            if (gpio_op) ++motor_gpio_ops;
        }
    }
}
/* I2C bus recovery doubles: SDA 18 is held low by a slave until it has
 * seen sda_low_pulses SCL pulses; SCL 19 is released. */
struct wire_op_t {
    uint8_t pin;
    uint32_t kind, value;
    bool masked;
};
static wire_op_t wire_log[256];
static unsigned wire_ops, scl_pulses, sda_low_pulses;
void test_wire_reg(uint8_t pin, uint32_t kind, uint32_t value)
{
    if (wire_ops < 256u) wire_log[wire_ops++] = {pin, kind, value, test_interrupt_depth > 0};
    if (kind == 2u && pin == 19u) ++scl_pulses;
}
int test_wire_input(uint8_t pin) { return pin == 18u ? (scl_pulses >= sda_low_pulses ? 1 : 0) : 1; }
static void wire_reset(unsigned sda_low)
{
    wire_ops = 0u; scl_pulses = 0u; sda_low_pulses = sda_low;
}
void analogWrite(uint8_t pin, int value)
{
    note_motor_pin(pin, false);
    pwm[pin] = value;
    pwm_muxed[pin] = true;
    /* PIT time advances only in advance(), never as a side effect of GPIO. */
}
void digitalWrite(uint8_t pin, int value)
{
    note_motor_pin(pin);
    gpio[pin] = value;
    if (pin < 32u && pin_mode[pin] == INPUT) pulled[pin] = true;
    if (record_mask && test_ctl_masked) masked_at_write = true;
    if (is_dir_pin(pin)) watch_dir_pins();
    if (value == OAMR_ZD_DIR_ACTIVE_LEVEL && is_dir_pin(pin) && inject_on_forward) {
        /* Model preemption at the run-level write: loop deadline expires here,
         * while command and host sessions remain otherwise valid. */
        teensy_zd.safety_tick_us = teensy_zd.safety_now_us - 21000u;
        ++gpio_injections;
        test_timer_callback();
    }
}
void pinMode(uint8_t pin, int mode)
{
    note_motor_pin(pin);
    if (record_mask && test_ctl_masked) masked_at_write = true;
    /* The pad leaves FlexPWM: no duty reaches the pin any more. */
    if (pin < 32u) { pin_mode[pin] = mode; pwm_muxed[pin] = false; pulled[pin] = false; pwm[pin] = 0; }
    if (is_dir_pin(pin)) watch_dir_pins();
}
/* fix3.2 item 2: the configured safe level, as the pin double sees it. */
static bool pin_at_safe_level(uint8_t pin, uint8_t level)
{
    if (pwm_muxed[pin]) return false;
    if (level == OAMR_SAFE_HIGHZ) return pin_mode[pin] == INPUT && !pulled[pin];
    return pin_mode[pin] == OUTPUT && gpio[pin] == (level == OAMR_SAFE_HIGH ? HIGH : LOW);
}
static bool outputs_at_safe_level(void)
{
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        if (!pin_at_safe_level(safe_cfg[i].pin, safe_cfg[i].level)) return false;
    }
    return true;
}
static void scramble_outputs(void)
{
    for (int i = 0; i < 32; ++i) {
        pwm[i] = 512; gpio[i] = OAMR_ZD_DIR_ACTIVE_LEVEL; pin_mode[i] = -1; pwm_muxed[i] = true;
        pulled[i] = true;
    }
}
static uint32_t pit_phase_us; /* fix3.3: time since the last serviced PIT callback */
/* fix3.4: wheel plant. A wheel turns robot-forward at 1.4 counts/s per unit
 * of PWM compare (81.5 counts/s = 0.05 m/s at the 58.6 feedforward duty)
 * while its PWM pad carries a duty and one direction pin is at the run level;
 * the right motor is mounted mirrored. Frozen: the count does not move
 * (unplugged or jammed). A test model, not a ZBLD model. */
static bool plant_frozen[2];
static uint32_t plant_last_us;
static double plant_frac[2];
static int wheel_drive(unsigned w)
{
    const uint8_t pwm_pin = w ? MOTOR2_PWM : MOTOR1_PWM;
    const uint8_t fwd = w ? MOTOR2_IN_A : MOTOR1_IN_A, rev = w ? MOTOR2_IN_B : MOTOR1_IN_B;
    int s;
    if (!pwm_muxed[pwm_pin] || pwm[pwm_pin] == 0) return 0;
    s = dir_pin_on(fwd) ? 1 : (dir_pin_on(rev) ? -1 : 0);
    if (dir_pin_on(fwd) && dir_pin_on(rev)) s = 0;
    return (w ? -s : s) * pwm[pwm_pin];
}
static void plant_reset(void)
{
    plant_frozen[0] = plant_frozen[1] = false;
    plant_frac[0] = plant_frac[1] = 0.0;
    plant_last_us = test_micros;
}
int32_t test_encoder_read(unsigned index)
{
    const uint32_t dt = test_micros - plant_last_us;
    plant_last_us = test_micros;
    for (unsigned w = 0u; w < 2u; ++w) {
        if (plant_frozen[w]) continue;
        plant_frac[w] += 1.4 * (double)wheel_drive(w) * (double)dt * 1e-6;
        const double whole = std::trunc(plant_frac[w]);
        plant_frac[w] -= whole;
        test_encoder_values[w] += (int32_t)whole;
    }
    return test_encoder_values[index & 1u];
}
static uint32_t start_micros = 1000u;
static void advance(unsigned ms)
{
    for (unsigned i = 0; i < ms; ++i) {
        test_micros += 1000u; test_hw_count += 24000u; pit_phase_us = 0u; test_timer_callback();
    }
}
/* fix3.3 item 1: microsecond steps with the 1 ms PIT at its own phase. The
 * control IRQ runs whenever the PIT pends it. With defer_last, a callback
 * due exactly at the end is left to fire_deferred(), so the caller can put a
 * loop pass first at the same instant. */
static bool pit_deferred;
static void fire_pit(void)
{
    const unsigned pends = test_ctl_pends;
    pit_phase_us = 0u; test_timer_callback();
    if (test_ctl_pends != pends) teensy_zd_board_tick();
}
static void advance_us(uint32_t us, bool defer_last = false)
{
    while (us > 0u) {
        const uint32_t room = 1000u - pit_phase_us;
        const uint32_t step = us < room ? us : room;
        test_micros += step; test_hw_count += step * 24u; pit_phase_us += step; us -= step;
        if (pit_phase_us == 1000u) {
            if (us == 0u && defer_last) { pit_deferred = true; return; }
            fire_pit();
        }
    }
}
static void fire_deferred(void)
{
    if (pit_deferred) { pit_deferred = false; fire_pit(); }
}
static void setup(bool timer = true)
{
    std::memset(pwm, 0, sizeof(pwm)); std::memset(gpio, 0, sizeof(gpio));
    for (int i = 0; i < 32; ++i) { pin_mode[i] = -1; pwm_muxed[i] = false; pulled[i] = false; }
    test_micros = start_micros; test_interrupt_depth = 0; pit_phase_us = 0u; pit_deferred = false;
    test_hw_count = 0xFFFFFFFFu - 30u * 24000u; /* every test crosses the 32-bit wrap */
    test_encoder_values[0] = test_encoder_values[1] = 0;
    test_timer_callback = nullptr; test_timer_available = timer; test_timer_starts = 0;
    inject_on_forward = false; rearm_injections = 0u;
    plant_reset();
    teensy_zd_board_setup();
}
/* 20 ms in which the control IRQ ran once and the sketch loop kept passing. */
static void tick(void) { advance(20u); teensy_zd_board_tick(); teensy_zd_foreground_alive(); }
/* fix3.4 item 2: after a latch, true needs a false at least 200 ms earlier. */
static void acknowledge(void)
{
    teensy_zd_set_enabled(false);
    for (int i = 0; i < 10; ++i) tick();
}
static void command(double linear = 0.05)
{
    const double twist[6] = {linear, 0.0, 0.0, 0.0, 0.0, 0.0};
    teensy_zd_cmd_vel(twist);
}
static void drive(void)
{
    setup(); teensy_zd_host_link(true); teensy_zd_set_enabled(true);
    tick(); CHECK(!teensy_zd_outputs_enabled()); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled()); CHECK(pwm[1] != 0 || pwm[5] != 0);
    /* The running direction pin is driven to the run level. */
    CHECK(dir_pin_runs(20) || dir_pin_runs(21));
}
static void boot_and_configuration(void)
{
    setup(); CHECK(test_timer_starts == 1u); CHECK(IntervalTimer::test_timer_period_us == 1000u);
    CHECK(pwm[1] == 0 && pwm[5] == 0); CHECK(outputs_at_safe_level());
    CHECK(teensy_zd.app.backend_cfg.quad[0].counter_bits == 32u);
    CHECK(teensy_zd.app.backend_cfg.quad[1].counter_bits == 32u);
    CHECK(!teensy_zd.app.backend_cfg.quad[0].invert && !teensy_zd.app.backend_cfg.quad[1].invert);
    command(); tick(); CHECK(!teensy_zd_outputs_enabled());
}
static void no_timer_never_initialises_outputs(void)
{
    setup(false); CHECK(!teensy_zd.app.initialised); CHECK(!teensy_zd_outputs_enabled());
    CHECK(pwm[1] == 0 && pwm[5] == 0);
    teensy_zd_host_link(true); teensy_zd_set_enabled(true); CHECK(!teensy_zd_outputs_enabled());
}
static void blocked_main_loop_cuts_output(void)
{
    drive(); advance(21u);
    CHECK(!teensy_zd_outputs_enabled()); CHECK(teensy_zd.safety_cutoffs != 0u);
    CHECK((teensy_zd.safety_cutoff_mask & 4u) != 0u); CHECK(pwm[1] == 0 && pwm[5] == 0);
    teensy_zd_board_tick(); CHECK(teensy_zd.app.host_loss_latched); CHECK(!teensy_zd_outputs_enabled());
}
static void command_timeout_boundary_with_live_loop(void)
{
    drive();
    /* Start at a known command, then withhold only commands for 199 ms
     * (fix3.2 item 3: 200 ms, CMD-VEL-TIMEOUT). */
    command();
    for (int i = 0; i < 9; ++i) { tick(); teensy_zd_host_activity(); }
    advance(19u); CHECK(teensy_zd_outputs_enabled());
    advance(1u); CHECK(!teensy_zd_outputs_enabled());
    CHECK((teensy_zd.safety_cutoff_mask & 1u) != 0u);
    command(); teensy_zd_board_tick(); CHECK(!teensy_zd_outputs_enabled());
}
static void host_expiry_with_live_loop(void)
{
    setup(); teensy_zd_host_link(true); teensy_zd_set_enabled(true);
    for (int i = 0; i < 100; ++i) tick();
    advance(1u); CHECK((teensy_zd.safety_cutoff_mask & 2u) != 0u);
    CHECK(!teensy_zd_outputs_enabled()); teensy_zd_host_link(true); CHECK(!teensy_zd_outputs_enabled());
}
static void cutoff_latch_and_deliberate_recovery(void)
{
    drive();
    advance(21u);
    CHECK(teensy_zd.safety_isr_latched != 0u);
    /* Opus regression: callbacks before reconciliation cannot clear cutoff. */
    command();
    teensy_zd_host_activity();
    teensy_zd_host_link(true);
    CHECK(teensy_zd.safety_isr_latched != 0u);
    CHECK(!teensy_zd_outputs_enabled());
    teensy_zd_board_tick();
    CHECK(teensy_zd.safety_main_latched != 0u);
    CHECK(teensy_zd.app.host_loss_latched);
    acknowledge();
    teensy_zd_set_enabled(true);
    tick(); /* seed after rearm */
    CHECK(!oamr_zd_output_provider_armed(&teensy_zd.provider));
    tick(); /* fresh accepted observation */
    CHECK(oamr_zd_output_provider_armed(&teensy_zd.provider));
    command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}

static void command_timeout_exact_age_and_disconnect_recovery(void)
{
    drive();
    command();
    for (int i = 0; i < 9; ++i) { tick(); teensy_zd_host_activity(); }
    advance(19u);
    CHECK(teensy_zd.safety_now_us - teensy_zd.safety_cmd_us == 199000u);
    CHECK(teensy_zd_outputs_enabled());
    advance(1u);
    CHECK(teensy_zd.safety_now_us - teensy_zd.safety_cmd_us == 200000u);
    CHECK(!teensy_zd_outputs_enabled());
    /* Reconcile, then deliberate enable and fresh feedback/command recovers. */
    teensy_zd_board_tick();
    acknowledge();
    teensy_zd_set_enabled(true);
    tick();
    tick();
    command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
    teensy_zd_host_link(false);
    CHECK(!teensy_zd_outputs_enabled());
    teensy_zd_host_link(true);
    command();
    CHECK(!teensy_zd_outputs_enabled());
}

static void invalid_commands_do_not_refresh_host_or_command(void)
{
    drive();
    const double nan_command[6] = {NAN, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double range_command[6] = {100.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double holonomic_command[6] = {0.05, 0.01, 0.0, 0.0, 0.0, 0.0};
    const uint64_t command_time = teensy_zd.safety_cmd_us;
    const uint64_t host_time = teensy_zd.safety_host_us;
    teensy_zd_command_received(nan_command);
    teensy_zd_command_received(range_command);
    teensy_zd_command_received(holonomic_command);
    CHECK(teensy_zd.safety_cmd_us == command_time);
    CHECK(teensy_zd.safety_host_us == host_time);
    for (int i = 0; i < 25; ++i) { tick(); teensy_zd_command_received(nan_command); }
    CHECK(!teensy_zd_outputs_enabled());
    CHECK((teensy_zd.safety_cutoff_mask & 1u) != 0u);
}

static void interrupted_write_cannot_restore_motion(void)
{
    drive();
    inject_on_forward = true; gpio_injections = 0u;
    /* Race the actual real-output entry point, not an assumption that a
     * controller tick must rewrite an unchanged direction pin. */
    /* fix3.3: an unchanged direction only updates the duty, so race a
     * reversal, which writes the direction pins. */
    (void)teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_REV, 512u, 1024u,
                              teensy_zd.safety_now_us);
    CHECK(gpio_injections != 0u);
    CHECK(!teensy_zd_outputs_enabled()); CHECK(pwm[1] == 0 && pwm[5] == 0);
    CHECK(outputs_at_safe_level());
    inject_on_forward = false; acknowledge(); teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
static void inject_after_provider_rearm(void *ctx)
{
    (void)ctx;
    teensy_zd.safety_tick_us = teensy_zd.safety_now_us - 21000u;
    ++rearm_injections;
    test_timer_callback();
}
static void cutoff_during_rearm_cannot_clear_latch(void)
{
    drive(); advance(21u); teensy_zd_board_tick();
    CHECK(teensy_zd.safety_main_latched != 0u);
    acknowledge();
    teensy_zd.safety_rearm_hook = inject_after_provider_rearm;
    teensy_zd_set_enabled(true);
    teensy_zd.safety_rearm_hook = NULL;
    CHECK(rearm_injections != 0u);
    CHECK(teensy_zd.safety_isr_latched != 0u);
    CHECK(teensy_zd.safety_main_latched != 0u);
    CHECK(!teensy_zd_outputs_enabled());
    command(); tick(); CHECK(!teensy_zd_outputs_enabled());
    /* A later deliberate enable can still start a fresh qualified session. */
    acknowledge(); teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
static bool all_neutral(void)
{
    return pwm[1] == 0 && pwm[5] == 0 && outputs_at_safe_level();
}
static int32_t debug_counts(uint8_t w)
{
    oamr_zd_debug_t d;
    teensy_zd_debug(&d);
    return d.wheel[w].counts;
}
static void hand_turn(int ticks)
{
    for (int i = 0; i < ticks; ++i) {
        test_encoder_values[0] += 7; test_encoder_values[1] -= 5; tick();
    }
}
/* Item 2: the raw encoder report maps left = pins 14/15, right = 11/12 and
 * separates "no edges" from "edges, no count" from "count, not published". */
static void encoder_diag_reports_raw_evidence(void)
{
    teensy_zd_encoder_diag_t d;
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
    std::memset(test_encoder_edges, 0, sizeof(test_encoder_edges));
    std::memset(test_pin_levels, 0, sizeof(test_pin_levels));
    tick(); tick();
    teensy_zd_encoder_diag(&d);
    CHECK(d.edges[0][0] == 0u && d.edges[0][1] == 0u && d.raw[0] == 0 && d.position[0] == 0);
    CHECK(d.valid[0] && d.valid[1] && d.samples[0] == 2u);
    /* Left channel A toggles alone (B dead): edges on A only, no net count. */
    test_encoder_edges[0][0] = 40u; test_pin_levels[14] = 1; test_pin_levels[15] = 0;
    /* Right: both channels, real counts. */
    test_encoder_edges[1][0] = 9u; test_encoder_edges[1][1] = 8u; test_pin_levels[12] = 1;
    test_encoder_values[1] = -17;
    tick();
    teensy_zd_encoder_diag(&d);
    CHECK(d.edges[0][0] == 40u && d.edges[0][1] == 0u);
    CHECK(d.level[0][0] == 1u && d.level[0][1] == 0u);
    CHECK(d.raw[0] == 0 && d.position[0] == 0);
    CHECK(d.edges[1][0] == 9u && d.edges[1][1] == 8u);
    CHECK(d.level[1][0] == 0u && d.level[1][1] == 1u);
    CHECK(d.raw[1] == -17 && d.position[1] == -17 && debug_counts(1) == -17);
    CHECK(d.suspect[0] == 0u && d.jumps[1] == 0u);
    /* Finding 3: a burst of spurious edges is counted, not hidden. */
    CHECK(d.max_edges_per_tick[0] == 40u && d.edge_bursts[0] == 0u);
    test_encoder_edges[0][0] += 300u; test_encoder_edges[0][1] += 10u;
    tick(); tick();
    teensy_zd_encoder_diag(&d);
    CHECK(d.max_edges_per_tick[0] == 310u && d.edge_bursts[0] == 1u && d.edge_bursts[1] == 0u);
    std::memset(test_encoder_edges, 0, sizeof(test_encoder_edges));
    std::memset(test_pin_levels, 0, sizeof(test_pin_levels));
}
/* T3 fix3.1: the control tick runs in its own IRQ, paced by the safety PIT
 * every 20 ms of counter time; every board entry point masks it. */
static void control_tick_is_paced_by_the_pit(void)
{
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
    CHECK(teensy_zd.ctl_running != 0u && IntervalTimer::test_timer_priority == 64u);
    CHECK(test_ctl_priority == 160u);
    test_ctl_pends = 0u;
    advance(200u);
    CHECK(test_ctl_pends == 10u);
    test_hw_count += 45u * 24000u; /* 45 ms masked: one callback, one pend, no burst */
    test_timer_callback();
    CHECK(test_ctl_pends == 11u);
    advance(20u);
    CHECK(test_ctl_pends == 12u);
    /* fix3.2 item 4: [41]-[43], [47] come from one snapshot taken with the
     * control IRQ and the PIT masked. */
    teensy_zd_board_tick(); advance(20u); teensy_zd_board_tick(); teensy_zd_foreground_alive();
    teensy_zd_timing_t t;
    teensy_zd_timing(&t);
    CHECK(t.ctl_ticks == 2u && t.ctl_max_gap_us == 20000u);
    CHECK(t.safety_max_gap_us == 45000u && t.fg_max_gap_us == 0u);
    CHECK(test_interrupt_depth == 0 && !test_ctl_masked && teensy_zd_ctl_lock_depth() == 0u);
}
static void entry_points_mask_the_control_tick(void)
{
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
    CHECK(!test_ctl_masked && teensy_zd_ctl_lock_depth() == 0u);
    record_mask = true; masked_at_write = false;
    teensy_zd_set_enabled(false); /* writes the pins neutral */
    record_mask = false;
    CHECK(masked_at_write);
    CHECK(!test_ctl_masked && teensy_zd_ctl_lock_depth() == 0u);
    teensy_zd_host_link(true); command(); teensy_zd_host_activity();
    oamr_zd_debug_t d; teensy_zd_debug(&d);
    oamr_zd_odom_t o; uint64_t age; (void)teensy_zd_odom_take(&o, &age);
    teensy_zd_encoder_diag_t e; teensy_zd_encoder_diag(&e);
    (void)teensy_zd_outputs_enabled(); (void)teensy_zd_inhibit();
    CHECK(!test_ctl_masked && teensy_zd_ctl_lock_depth() == 0u);
}
static void early_neutral_applies_the_safe_level_to_all_six_pins(void)
{
    scramble_outputs();
    teensy_zd_board_early_neutral();
    CHECK(outputs_at_safe_level());
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        CHECK(pin_at_safe_level(safe_cfg[i].pin, safe_cfg[i].level));
    }
}
/* Item 5: /debug/left|right z is the PJRC reader count, as on the fallback
 * f7e52cbc, even when the odometry accumulator rejects a jump. */
static void debug_counts_are_raw_reader_counts_even_after_a_jump(void)
{
    teensy_zd_encoder_diag_t d;
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
    tick(); tick();
    test_encoder_values[0] = 100000; /* one implausible step: JUMP for odometry */
    tick();
    teensy_zd_encoder_diag(&d);
    CHECK(debug_counts(0) == 100000 && d.raw[0] == 100000);
    CHECK(d.position[0] == 0 && d.jumps[0] == 1u);
    test_encoder_values[0] = 100007;
    tick();
    teensy_zd_encoder_diag(&d);
    CHECK(debug_counts(0) == 100007 && d.position[0] == 7);
    test_encoder_values[0] = 0;
}
static void safe_start_neutralises_pins(void)
{
    scramble_outputs();
    teensy_zd_board_safe_start();
    CHECK(all_neutral());
}
/* fix3.2 item 2: the fault kill rows carry the same per-pin level as the
 * boot hook, and executing them (the algorithm of the naked handler) leaves
 * every pin at its configured level from any prior state. */
extern "C" oamr_kill_row_t oamr_fault_kill_table[OAMR_MOTOR_OUTPUTS];
static void fault_kill_rows_follow_the_safe_level_table(void)
{
    uint32_t dr[32], gdir[32], pad[32], mux[32];
    teensy_zd_board_safe_start();
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t pin = safe_cfg[i].pin;
        const oamr_kill_row_t *r = &oamr_fault_kill_table[i];
        CHECK(r->level == safe_cfg[i].level);
        CHECK((r->mux_reg & 0xFFu) == pin && (r->mux_reg >> 8) == 5u);
        CHECK(oamr_kill_row_matches(r, safe_cfg[i].level, test_pin_reg(pin, 1u),
                                    test_pin_reg(pin, 2u), test_pin_bit(pin),
                                    test_pin_reg(pin, 3u), test_pin_reg(pin, 4u),
                                    test_pin_reg(pin, 5u)));
        dr[pin] = test_pin_bit(pin);    /* latch HIGH */
        gdir[pin] = test_pin_bit(pin);  /* driven */
        pad[pin] = 0x1000u | 0xB0u;     /* PKE (bit 12) set: a keeper/pull */
        mux[pin] = 1u;                  /* FlexPWM ALT1 */
    }
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const oamr_kill_row_t *r = &oamr_fault_kill_table[i];
        const uint8_t pin = (uint8_t)(r->latch_reg & 0xFFu);
        if ((r->latch_reg >> 8) == 1u) dr[pin] |= r->bit; else dr[pin] &= ~r->bit;
        gdir[r->gdir_reg & 0xFFu] = (gdir[r->gdir_reg & 0xFFu] & ~r->bit) | r->gdir_out;
    }
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const oamr_kill_row_t *r = &oamr_fault_kill_table[i];
        pad[r->pad_reg & 0xFFu] = r->pad_val;
        mux[r->mux_reg & 0xFFu] = OAMR_KILL_MUX_GPIO;
    }
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t pin = safe_cfg[i].pin;
        const uint32_t bit = test_pin_bit(pin);
        CHECK(mux[pin] == OAMR_KILL_MUX_GPIO && (pad[pin] & 0x1000u) == 0u);
        if (safe_cfg[i].level == OAMR_SAFE_HIGHZ) {
            CHECK((gdir[pin] & bit) == 0u && (dr[pin] & bit) == 0u); /* input, latch LOW */
        } else {
            CHECK((gdir[pin] & bit) != 0u);
            CHECK(((dr[pin] & bit) != 0u) == (safe_cfg[i].level == OAMR_SAFE_HIGH));
        }
    }
    CHECK(teensy_zd.fault_vectors_ok == 1u || !teensy_zd.app.initialised);
}
/* Each neutral path, one after the other, under the configured levels. */
static void every_neutral_path_applies_the_safe_level(void)
{
    scramble_outputs(); teensy_zd_board_early_neutral(); CHECK(all_neutral());   /* boot hook */
    scramble_outputs(); teensy_zd_board_safe_start(); CHECK(all_neutral());      /* setup() */
#ifndef OAMR_TEENSY_SETUP_TRACE
    drive(); advance(21u); CHECK(all_neutral());                     /* PIT cutoff (tick deadline) */
    scramble_outputs(); advance(1u); CHECK(all_neutral());           /* latched PIT, every 1 ms */
    teensy_zd_board_tick(); CHECK(all_neutral());                    /* latched control tick */
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_NONE, 0u, 1024u, teensy_zd.safety_now_us));
    CHECK(all_neutral());                                            /* neutral write */
    CHECK(!teensy_output_apply(NULL, 1u, OAMR_ZD_DIR_FWD, 512u, 1024u, teensy_zd.safety_now_us));
    CHECK(all_neutral());                                            /* refused write */
    drive(); teensy_zd_set_enabled(false); CHECK(all_neutral());     /* /debug/enable false */
    drive(); teensy_zd_host_link(false); CHECK(all_neutral());       /* disconnect */
    drive(); command(0.0);
    for (int i = 0; i < 40; ++i) { tick(); command(0.0); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled()); CHECK(all_neutral());        /* zero duty while enabled */
#else
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
    for (int i = 0; i < 3; ++i) tick();
    CHECK(all_neutral());
#endif
}
/* fix3.3 item 2: the I2C bus recovery behind TwoWire::force_clock() drives
 * only SDA/SCL, each GDIR read/modify/write with interrupts masked, and
 * never a motor pin. */
static void start_board(void)
{
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    teensy_zd_board_start_safety();
#endif
}
static unsigned wire_count(uint8_t pin, uint32_t kind)
{
    unsigned n = 0u;
    for (unsigned i = 0u; i < wire_ops; ++i) n += wire_log[i].pin == pin && wire_log[i].kind == kind;
    return n;
}
static uint32_t wire_mux_at(uint8_t pin, bool last)
{
    uint32_t v = 0xFFFFFFFFu;
    for (unsigned i = 0u; i < wire_ops; ++i) {
        if (wire_log[i].pin == pin && wire_log[i].kind == 5u) {
            v = wire_log[i].value;
            if (!last) break;
        }
    }
    return v;
}
static void wire_recovery_touches_only_sda_and_scl(void)
{
    start_board();
    wire_reset(3u);
    CHECK(oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u));
    CHECK(wire_ops > 0u && scl_pulses == 3u);
    for (unsigned i = 0u; i < wire_ops; ++i) {
        CHECK(wire_log[i].pin == 18u || wire_log[i].pin == 19u);
        if (wire_log[i].kind == 3u) {
            CHECK(wire_log[i].masked); CHECK(wire_log[i].value == test_pin_bit(wire_log[i].pin));
        }
    }
    CHECK(wire_count(18u, 3u) == 1u && wire_count(19u, 3u) == 1u);
    CHECK(wire_mux_at(18u, false) == OAMR_KILL_MUX_GPIO && wire_mux_at(18u, true) == 0x13u);
    CHECK(wire_mux_at(19u, false) == OAMR_KILL_MUX_GPIO && wire_mux_at(19u, true) == 0x13u);
    CHECK(test_interrupt_depth == 0 && teensy_zd_ctl_lock_depth() == 0u);
    /* A bus that stays stuck: nine clocks, failure, pads returned to I2C. */
    wire_reset(100u);
    CHECK(!oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u));
    CHECK(scl_pulses == 9u && wire_mux_at(18u, true) == 0x13u && wire_mux_at(19u, true) == 0x13u);
    /* Never one of the six motor pins, as SDA or as SCL. */
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t m = safe_cfg[i].pin;
        wire_reset(0u); motor_pin_ops = 0u;
        CHECK(!oamr_wire_force_clock(m, 19u, 0x13u, 0x13u));
        CHECK(!oamr_wire_force_clock(18u, m, 0x13u, 0x13u));
        CHECK(wire_ops == 0u && motor_pin_ops == 0u);
    }
    wire_reset(0u);
    CHECK(!oamr_wire_force_clock(18u, 18u, 0x13u, 0x13u)); CHECK(wire_ops == 0u);
}
/* A foreign writer has changed the motor pins (any shared register): the
 * recovery and the bus restart put all six back at the configured level. */
static void wire_recovery_reapplies_the_safe_levels(void)
{
    start_board();
    scramble_outputs(); wire_reset(0u);                   /* boot, never enabled */
    CHECK(oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u)); CHECK(all_neutral());
    teensy_zd_set_enabled(false);                         /* latched */
    scramble_outputs(); wire_reset(2u);
    CHECK(oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u)); CHECK(all_neutral());
    scramble_outputs(); wire_reset(100u);                 /* failed recovery */
    CHECK(!oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u)); CHECK(all_neutral());
    scramble_outputs(); teensy_zd_wire_restarted(); CHECK(all_neutral());
    CHECK(test_interrupt_depth == 0 && teensy_zd_ctl_lock_depth() == 0u);
}
/* T1: the RAM vector table as the Teensy 1.60 core leaves it before setup():
 * every slot at the crash handler except PendSV/SysTick, and the enabled
 * thermal panic IRQ (vector 80) at an ISR that only tail-calls it. */
void (*volatile test_vectors[OAMR_TEST_VECTORS])(void);
void test_crash_handler(void) {}
void test_panic_isr(void) {}
static void test_pendsv(void) {}
static void test_systick(void) {}
static void core_vectors(void)
{
    for (unsigned v = 0u; v < OAMR_TEST_VECTORS; ++v) test_vectors[v] = test_crash_handler;
    test_vectors[14] = test_pendsv;
    test_vectors[15] = test_systick;
    test_vectors[16u + 64u] = test_panic_isr;
}
static void no_vector_enters_the_crash_handler_without_the_kill(void)
{
    core_vectors();
    teensy_zd_board_safe_start();
    unsigned fatal = 0u;
    for (unsigned v = 2u; v < OAMR_TEST_VECTORS; ++v) {
        if (test_vectors[v] == test_crash_handler || test_vectors[v] == test_panic_isr) ++fatal;
    }
    CHECK(fatal == 0u);
    CHECK(test_vectors[16u + 64u] != test_panic_isr); /* thermal panic, IRQ 64 */
    CHECK(test_vectors[2] != test_crash_handler);     /* NMI */
    CHECK(test_vectors[3] != test_crash_handler);     /* HardFault */
    CHECK(test_vectors[14] == test_pendsv && test_vectors[15] == test_systick);
}
extern "C" void (*oamr_fault_chain[176])(void);
extern "C" void oamr_fault_entry(void);
static void fault_chain_keeps_the_original_handler(void)
{
    core_vectors();
    setup(); /* safe_start in setup() and again in the board setup */
    CHECK(test_vectors[3] == oamr_fault_entry && oamr_fault_chain[3] == test_crash_handler);
    CHECK(test_vectors[80] == oamr_fault_entry && oamr_fault_chain[80] == test_panic_isr);
    CHECK(oamr_fault_chain[175] == test_crash_handler);
    CHECK(teensy_zd.fault_vectors_ok == 1u);
    /* A handler attached later owns its slot; a second install keeps chains. */
    test_vectors[16u + 50u] = test_systick;
    teensy_zd_board_safe_start();
    CHECK(test_vectors[16u + 50u] == test_systick && oamr_fault_chain[80] == test_panic_isr);
}
#ifndef OAMR_TEENSY_SETUP_TRACE
/* T5: elapsed time is the free-running counter, not one period per callback. */
static void coalesced_callbacks_expire_on_first_callback(void)
{
    drive();
    test_hw_count += 25u * 24000u; /* 25 PIT periods masked: one pending flag */
    test_timer_callback();
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK((teensy_zd.safety_cutoff_mask & 4u) != 0u);        /* loop deadline */
    CHECK((teensy_zd.safety_cutoff_mask & (1u << 6)) != 0u); /* service gap */
    CHECK(teensy_zd.safety_max_gap_us >= 25000u);
}
static void one_missed_period_latches_service_gap(void)
{
    drive();
    test_hw_count += 2u * 24000u;
    test_timer_callback();
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 6));
}
static void late_but_serviced_callback_is_not_a_gap(void)
{
    drive();
    test_hw_count += 1999u * 24u; test_timer_callback(); /* 1.999 ms: jitter */
    CHECK(teensy_zd_outputs_enabled());
    teensy_zd_board_tick(); teensy_zd_host_activity();
    test_hw_count += 1u * 24u; test_timer_callback();
    CHECK(teensy_zd_outputs_enabled());
}
static void stopped_counter_latches(void)
{
    drive();
    test_timer_callback(); /* callback delivered, counter did not move */
    CHECK(!teensy_zd_outputs_enabled());
    CHECK((teensy_zd.safety_cutoff_mask & (1u << 7)) != 0u);
}
static void main_and_isr_share_the_counter(void)
{
    drive();
    const uint64_t isr_now = teensy_zd.safety_now_us;
    test_hw_count += 700u * 24u; /* 0.7 ms after the last callback */
    command();
    CHECK(teensy_zd.safety_cmd_us == isr_now + 700u);
    advance(1u);
    CHECK(teensy_zd.safety_now_us == isr_now + 1700u);
    CHECK(teensy_zd_outputs_enabled());
}
/* T4: encoders are sampled while a cutoff latch is set; outputs stay neutral. */
static void encoders_sampled_while_latched(void)
{
    drive(); advance(21u); teensy_zd_board_tick();
    CHECK(teensy_zd.safety_main_latched != 0u && teensy_zd.safety_isr_latched != 0u);
    const int32_t c0 = debug_counts(0), c1 = debug_counts(1);
    command();
    hand_turn(10);
    CHECK(debug_counts(0) == c0 + 70 && debug_counts(1) == c1 - 50);
    CHECK(teensy_zd.safety_main_latched != 0u); CHECK(!teensy_zd_outputs_enabled());
    CHECK(all_neutral()); CHECK(teensy_zd.app.backend.out.state == OAMR_ZD_OUT_READY);
    /* Deliberate recovery is unchanged after passive sampling. */
    acknowledge(); teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
/* T4: an odometry sample is handed out once; a cached pose is never restamped. */
static void odometry_is_taken_once_per_fresh_sample(void)
{
    oamr_zd_odom_t o;
    uint64_t age = 1u;
    drive(); advance(21u); teensy_zd_board_tick();
    hand_turn(3);
    CHECK(teensy_zd_odom_take(&o, &age)); CHECK(o.valid); CHECK(age == 0u);
    CHECK(!teensy_zd_odom_take(&o, &age)); CHECK(!o.valid);
    CHECK(o.linear_mps == 0.0f && o.angular_rps == 0.0f);
    /* Sampling stops (no tick): time passes, nothing new is published. */
    advance(30u);
    CHECK(!teensy_zd_odom_take(&o, &age)); CHECK(!o.valid);
    hand_turn(1);
    CHECK(teensy_zd_odom_take(&o, &age)); CHECK(o.valid);
    /* A valid but old sample is not fresh either. */
    hand_turn(1); advance(41u);
    CHECK(!teensy_zd_odom_take(&o, &age));
}
/* T4 residual: a long latched pause after driving is not an encoder fault. */
static void long_latched_pause_is_not_a_no_edge_fault(void)
{
    drive(); advance(21u);
    CHECK(!teensy_zd_outputs_enabled());
    advance(500u);
    teensy_zd_board_tick();
    CHECK(teensy_zd.app.backend.st.suspect[0] == 0u && teensy_zd.app.backend.st.suspect[1] == 0u);
    tick();
    CHECK(teensy_zd.app.backend.st.valid[0] && teensy_zd.app.backend.st.valid[1]);
    oamr_zd_odom_t o; uint64_t age;
    CHECK(teensy_zd_odom_take(&o, &age));
    CHECK(all_neutral());
}
/* fix3.2 item 1: the 1 ms safety PIT ends a sketch-loop stall at 100 ms by
 * construction. The control IRQ keeps running 10 ms out of phase with the
 * last loop pass, the worst case for a check sampled at control ticks. */
static void stall(unsigned ms)
{
    for (unsigned i = 1u; i <= ms; ++i) {
        advance(1u);
        if (i % 20u == 10u) teensy_zd_board_tick();
    }
}
static void armed_with_fresh_loop_pass(void)
{
    drive(); command(); teensy_zd_host_activity(); teensy_zd_foreground_alive();
    CHECK(teensy_zd_outputs_enabled()); CHECK(teensy_zd.safety_cutoff_mask == 0u);
}
static void foreground_deadline_99_100_101_ms(void)
{
    armed_with_fresh_loop_pass();
    stall(99u);
    CHECK(teensy_zd_outputs_enabled()); CHECK(teensy_zd.safety_cutoff_mask == 0u);
    stall(1u); /* 100 ms: the PIT callback at the deadline latches */
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 8));
    armed_with_fresh_loop_pass();
    stall(101u);
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 8));
}
static void completed_foreground_stall_stays_latched(void)
{
    const unsigned stalls[] = {101u, 120u, 150u, 199u, 200u, 230u, 251u};
    for (unsigned s : stalls) {
        armed_with_fresh_loop_pass();
        stall(s);
        /* The loop resumes: a late pass, commands and host activity cannot
         * erase the expiry. */
        teensy_zd_foreground_alive(); command(); teensy_zd_host_activity();
        for (int i = 0; i < 5; ++i) { tick(); command(); teensy_zd_host_activity(); }
        CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
        CHECK(teensy_zd.safety_cutoff_mask == (1u << 8)); /* before the command watchdog */
        CHECK(teensy_zd.fg_max_gap_us >= s * 1000u);
    }
    /* Deliberate re-enable starts a fresh foreground baseline. */
    acknowledge(); teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
static void foreground_deadline_not_armed_before_enable(void)
{
    setup(); /* setup() and the agent search do not pass the loop */
    for (int i = 0; i < 10; ++i) { advance(20u); teensy_zd_board_tick(); }
    CHECK((teensy_zd.safety_cutoff_mask & (1u << 8)) == 0u);
    CHECK((teensy_zd.safety_seen_mask & (1u << 8)) == 0u);
}
/* fix3.3 item 1: any completed loop gap of 100.0 ms or more latches bit 8,
 * at every PIT phase and whichever of PIT and loop pass comes first at the
 * boundary; a shorter gap does not. Command, host and tick stay healthy. */
static bool completed_gap_latches(uint32_t phase_us, uint32_t gap_us, bool pass_first,
                                  bool *wrapped = nullptr)
{
    armed_with_fresh_loop_pass();
    advance_us(phase_us);
    teensy_zd_foreground_alive(); command(); teensy_zd_host_activity(); /* last pass */
    const uint32_t last = (uint32_t)teensy_zd.safety_now_us;
    advance_us(gap_us, pass_first);
    teensy_zd_foreground_alive(); /* the loop resumes */
    fire_deferred();
    if (wrapped != nullptr) *wrapped = (uint32_t)teensy_zd.safety_now_us < last;
    command(); teensy_zd_host_activity();
    for (int i = 0; i < 3; ++i) { advance_us(1000u); teensy_zd_foreground_alive(); }
    const bool latched = (teensy_zd.safety_cutoff_mask & (1u << 8)) != 0u;
    CHECK(latched == !teensy_zd_outputs_enabled());
    if (latched) {
        CHECK(teensy_zd.safety_cutoff_mask == (1u << 8)); CHECK(all_neutral());
    } else {
        CHECK(teensy_zd.safety_cutoff_mask == 0u);
    }
    CHECK(teensy_zd.fg_max_gap_us >= gap_us);
    return latched;
}
static void any_completed_gap_from_100_ms_latches(void)
{
    const uint32_t gaps[] = {99000u, 99900u, 99999u, 100000u, 100001u, 100500u, 101000u};
    const uint32_t phases[] = {0u, 1u, 250u, 500u, 750u, 999u};
    for (uint32_t g : gaps) {
        for (uint32_t p : phases) {
            CHECK(completed_gap_latches(p, g, false) == (g >= 100000u));
            CHECK(completed_gap_latches(p, g, true) == (g >= 100000u));
        }
    }
    uint32_t seed = 0x95F1033u;
    for (int i = 0; i < 200; ++i) {
        seed = seed * 1664525u + 1013904223u;
        const uint32_t p = (seed >> 8) % 1000u;
        seed = seed * 1664525u + 1013904223u;
        const uint32_t g = 99000u + (seed >> 8) % 2501u;
        CHECK(completed_gap_latches(p, g, (seed & 0x10u) != 0u) == (g >= 100000u));
    }
}
static void completed_gap_across_the_32_bit_microsecond_wrap(void)
{
    const uint32_t gaps[] = {99999u, 100000u, 100500u};
    start_micros = 0xFFFFFFFFu - 250000u;
    for (uint32_t g : gaps) {
        bool wrapped = false;
        CHECK(completed_gap_latches(250u, g, false, &wrapped) == (g >= 100000u));
        CHECK(wrapped);
    }
    start_micros = 1000u;
}
/* The first call of the resumed pass may be a command or an enable request,
 * before any PIT has seen the expiry: neither runs on the expired stamp. */
static void stall_unobserved_by_the_pit(void)
{
    armed_with_fresh_loop_pass();
    advance_us(250u); teensy_zd_foreground_alive(); command(); teensy_zd_host_activity();
    advance_us(100250u); /* the last PIT saw 99.75 ms, the next one is 0.75 ms away */
    CHECK(teensy_zd.safety_cutoff_mask == 0u);
}
static void command_after_an_unobserved_expiry_is_refused(void)
{
    stall_unobserved_by_the_pit();
    command();
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 8));
}
static void enable_after_an_unobserved_expiry_is_refused(void)
{
    stall_unobserved_by_the_pit();
    teensy_zd_set_enabled(true);
    teensy_zd_foreground_alive();
    CHECK((teensy_zd.safety_cutoff_mask & (1u << 8)) != 0u);
    tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); command(); }
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    /* The next deliberate enable starts a fresh baseline. */
    acknowledge(); teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
/* fix3.3 item 3 (Astra fix3.2 section 1): a loop stall while already latched
 * by another cause is still recorded in [40], by the PIT or by the pass. */
static void foreground_stall_recorded_while_latched(void)
{
    drive(); teensy_zd_set_enabled(false);
    for (int i = 0; i < 5; ++i) tick();
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 3));
    CHECK((teensy_zd.safety_seen_mask & (1u << 8)) == 0u);
    advance(150u); /* PIT only: no loop pass, no control tick */
    CHECK((teensy_zd.safety_seen_mask & (1u << 8)) != 0u);
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 3)); CHECK(all_neutral());
    drive(); teensy_zd_set_enabled(false);
    advance_us(250u); teensy_zd_foreground_alive();
    advance_us(100250u); /* no callback saw 100 ms */
    CHECK((teensy_zd.safety_seen_mask & (1u << 8)) == 0u);
    teensy_zd_foreground_alive();
    CHECK((teensy_zd.safety_seen_mask & (1u << 8)) != 0u);
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 3));
}
/* fix3.3 item 3 (Astra fix3.2 section 3): rewriting an unchanged running
 * direction only updates the duty: no neutral notch, no GPIO/FlexPWM remux.
 * A reversal and a start from neutral still pass through the safe level. */
static void unchanged_direction_only_updates_the_duty(void)
{
    drive();
    const uint8_t lfwd = MOTOR1_IN_A, lrev = MOTOR1_IN_B;
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_FWD, 250u, 1024u, teensy_zd.safety_now_us));
    CHECK(pwm[1] == 250);
    motor_gpio_ops = 0u;
    for (uint32_t duty = 260u; duty <= 300u; duty += 10u) {
        CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_FWD, duty, 1024u, teensy_zd.safety_now_us));
        CHECK(pwm[1] == (int)duty);
    }
    CHECK(motor_gpio_ops == 0u && pwm[1] == 300 && pwm_muxed[1]);
    CHECK(dir_pin_runs(lfwd));
    /* Reversal: through the safe level, then the other direction. */
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_REV, 300u, 1024u, teensy_zd.safety_now_us));
    CHECK(motor_gpio_ops != 0u && pwm[1] == 300);
    CHECK(pin_at_safe_level(lfwd, safe_cfg[0].level));
    CHECK(dir_pin_runs(lrev));
    /* Zero duty: neutral; the next start writes the direction again. */
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_REV, 0u, 1024u, teensy_zd.safety_now_us));
    CHECK(pwm[1] == 0 && pin_at_safe_level(1u, safe_cfg[4].level));
    CHECK(pin_at_safe_level(lrev, safe_cfg[1].level));
    motor_gpio_ops = 0u;
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_REV, 200u, 1024u, teensy_zd.safety_now_us));
    CHECK(motor_gpio_ops != 0u && pwm[1] == 200 && dir_pin_runs(lrev));
    /* A cutoff resets it: the same direction afterwards is refused, neutral. */
    advance(21u);
    CHECK(!teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_REV, 200u, 1024u, teensy_zd.safety_now_us));
    CHECK(all_neutral());
}
/* fix3.3 item 2: while a wheel is driven, recovery and restart do not write
 * a motor pin at all. */
static void wire_recovery_while_driving_leaves_the_outputs(void)
{
    drive();
    int mode0[32], gpio0[32], pwm0[32];
    bool mux0[32];
    std::memcpy(mode0, pin_mode, sizeof(mode0)); std::memcpy(gpio0, gpio, sizeof(gpio0));
    std::memcpy(pwm0, pwm, sizeof(pwm0)); std::memcpy(mux0, pwm_muxed, sizeof(mux0));
    motor_pin_ops = 0u; wire_reset(2u);
    CHECK(oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u));
    teensy_zd_wire_restarted();
    CHECK(motor_pin_ops == 0u);
    for (unsigned i = 0u; i < OAMR_MOTOR_OUTPUTS; ++i) {
        const uint8_t p = safe_cfg[i].pin;
        CHECK(pin_mode[p] == mode0[p] && gpio[p] == gpio0[p] && pwm[p] == pwm0[p] &&
              pwm_muxed[p] == mux0[p]);
    }
    CHECK(teensy_zd_outputs_enabled());
}
/* T6: rearm under real timing only; no test-only state change in production. */
static void gap_seen_by_latched_isr(void *ctx)
{
    (void)ctx;
    test_hw_count += 3000u * 24u; /* one serviced callback after a 3 ms gap */
    ++rearm_injections;
    test_timer_callback();
}
static void deadline_passes_without_isr(void *ctx)
{
    (void)ctx;
    test_hw_count += 25000u * 24u; /* 25 ms elapse; the ISR is not serviced */
    ++rearm_injections;
}
static void rearm_refused_after_gap_seen_while_latched(void)
{
    drive(); advance(21u); teensy_zd_board_tick(); acknowledge();
    teensy_zd.safety_rearm_hook = gap_seen_by_latched_isr;
    teensy_zd_set_enabled(true);
    teensy_zd.safety_rearm_hook = NULL;
    CHECK(rearm_injections == 1u);
    CHECK(teensy_zd.safety_isr_latched != 0u && teensy_zd.safety_main_latched != 0u);
    command(); tick(); CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
}
static void rearm_refused_when_deadline_passed_unserviced(void)
{
    drive(); advance(21u); teensy_zd_board_tick(); acknowledge();
    teensy_zd.safety_rearm_hook = deadline_passes_without_isr;
    teensy_zd_set_enabled(true);
    teensy_zd.safety_rearm_hook = NULL;
    CHECK(rearm_injections == 1u);
    CHECK(teensy_zd.safety_isr_latched != 0u && teensy_zd.safety_main_latched != 0u);
    CHECK(!teensy_zd_outputs_enabled());
}
static void clean_rearm_still_works(void)
{
    drive(); advance(21u); teensy_zd_board_tick(); acknowledge();
    teensy_zd_set_enabled(true);
    CHECK(teensy_zd.safety_isr_latched == 0u && teensy_zd.safety_main_latched == 0u);
    tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled());
}
/* ---- fix3.4 item 1: no-feedback (stall) supervisor ---- */
static const uint32_t CAUSE_STALL = 1u << 9;
static const uint32_t SUSPECT_STALL = 0x08u, SUSPECT_JUMP = 0x02u;
static void command_vw(double v, double w)
{
    const double twist[6] = {v, 0.0, 0.0, 0.0, 0.0, w};
    teensy_zd_cmd_vel(twist);
}
static bool any_drive(void) { return wheel_drive(0u) != 0 || wheel_drive(1u) != 0; }
/* Called after each 20 ms tick with the time since the first drive (-1 before). */
static void (*per_tick)(int since_drive_ms);
struct motion_t {
    int first_drive_ms, off_ms; /* from the first command; -1: never */
    unsigned active_ticks;
    bool drive_after_off;
};
/* Astra's replay (fix3.3 re-check section 5): host link, one deliberate
 * enable, two sample ticks, then the command refreshed every 100 ms. */
static void start_motion(void)
{
    setup(); teensy_zd_host_link(true); teensy_zd_set_enabled(true); tick(); tick();
}
static motion_t run_motion(double v, double w, unsigned ms)
{
    motion_t r = {-1, -1, 0u, false};
    command_vw(v, w); teensy_zd_host_activity();
    for (unsigned t = 20u; t <= ms; t += 20u) {
        tick();
        if (per_tick != nullptr) per_tick(r.first_drive_ms < 0 ? -1 : (int)t - r.first_drive_ms);
        if (t % 100u == 0u) { command_vw(v, w); teensy_zd_host_activity(); }
        if (any_drive()) {
            ++r.active_ticks;
            if (r.first_drive_ms < 0) r.first_drive_ms = (int)t;
            if (r.off_ms >= 0) r.drive_after_off = true;
        }
        if (r.first_drive_ms >= 0 && r.off_ms < 0 && !teensy_zd_outputs_enabled()) r.off_ms = (int)t;
    }
    return r;
}
static const uint32_t *suspect(void) { return teensy_zd.app.backend.st.suspect; }
static void check_stall_trip(const motion_t &r, bool left, bool right)
{
    CHECK(r.first_drive_ms >= 0);
    CHECK(r.off_ms == r.first_drive_ms + 200); /* window 200 ms, seen at that tick */
    CHECK(r.active_ticks <= 10u && !r.drive_after_off);
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK((teensy_zd.safety_cutoff_mask & CAUSE_STALL) != 0u);
    CHECK(((suspect()[0] & SUSPECT_STALL) != 0u) == left);
    CHECK(((suspect()[1] & SUSPECT_STALL) != 0u) == right);
}
static void frozen_counts_trip(double v, bool left, bool right, const char *what)
{
    start_motion();
    plant_frozen[0] = left; plant_frozen[1] = right;
    const motion_t r = run_motion(v, 0.0, 3000u);
    std::printf("  fix3.4 replay %s: first drive %d ms, outputs off %d ms, %u active ticks\n", what,
                r.first_drive_ms, r.off_ms, r.active_ticks);
    check_stall_trip(r, left, right);
}
static void frozen_counts_at_0_05_mps(void) { frozen_counts_trip(0.05, true, true, "0.05 m/s both frozen"); }
static void frozen_counts_at_0_3_mps(void) { frozen_counts_trip(0.3, true, true, "0.3 m/s both frozen"); }
static void frozen_counts_reverse(void) { frozen_counts_trip(-0.05, true, true, "-0.05 m/s both frozen"); }
static void frozen_counts_with_zero_integral(void)
{
    start_motion();
    const double ki0[6] = {2.0, 0.0, 0.1, 0.0, 0.0, 92.0};
    teensy_zd_tune(ki0);
    CHECK(teensy_zd.app.backend.wheel[0].cfg.tuning.ki == 0.0f);
    CHECK(teensy_zd.app.backend.wheel[1].cfg.tuning.dither_amp == 92.0f);
    plant_frozen[0] = plant_frozen[1] = true;
    const motion_t r = run_motion(0.05, 0.0, 10000u);
    std::printf("  fix3.4 replay 0.05 m/s Ki=0: first drive %d ms, outputs off %d ms, %u active ticks\n",
                r.first_drive_ms, r.off_ms, r.active_ticks);
    check_stall_trip(r, true, true);
}
static void one_wheel_frozen_disables_both(void)
{
    frozen_counts_trip(0.05, true, false, "0.05 m/s left frozen");
    frozen_counts_trip(0.05, false, true, "0.05 m/s right frozen");
    frozen_counts_trip(0.3, true, false, "0.3 m/s left frozen");
}
/* Restored counts, commands, host activity and a queued true do not resume;
 * a deliberate re-enable with a fresh command does. */
static void encoder_returns_no_resume_until_deliberate_rearm(void)
{
    start_motion();
    plant_frozen[0] = plant_frozen[1] = true;
    motion_t r = run_motion(0.05, 0.0, 1000u);
    check_stall_trip(r, true, true);
    plant_frozen[0] = plant_frozen[1] = false;
    teensy_zd_set_enabled(true); /* a true queued before the trip */
    r = run_motion(0.05, 0.0, 2000u);
    CHECK(r.first_drive_ms < 0 && !teensy_zd_outputs_enabled()); CHECK(all_neutral());
    acknowledge(); teensy_zd_set_enabled(true); tick(); tick();
    const int32_t before = test_encoder_values[0];
    r = run_motion(0.05, 0.0, 5000u);
    CHECK(r.first_drive_ms >= 0 && r.off_ms < 0); CHECK(teensy_zd_outputs_enabled());
    CHECK(suspect()[0] == 0u && suspect()[1] == 0u);
    CHECK(test_encoder_values[0] - before > 300); /* about 81 counts/s for ~5 s */
}
/* Healthy slow start, reverse, genuine idle and a wheel at rest in a turn
 * never trip. */
static void healthy_motion_and_idle_do_not_trip(void)
{
    const double cases[][2] = {{0.05, 0.0}, {-0.05, 0.0}, {0.3, 0.0}, {0.0, 0.0}, {0.0, 0.2}};
    for (const auto &c : cases) {
        start_motion();
        const motion_t r = run_motion(c[0], c[1], 5000u);
        CHECK(r.off_ms < 0); CHECK(teensy_zd_outputs_enabled());
        CHECK(teensy_zd.safety_cutoff_mask == 0u);
        CHECK(teensy_zd.app.backend.st.stalls == 0u);
        CHECK((r.first_drive_ms >= 0) == (c[0] != 0.0 || c[1] != 0.0));
    }
    /* Zero demand with frozen counts: nothing driven, nothing supervised. */
    start_motion(); plant_frozen[0] = plant_frozen[1] = true;
    motion_t r = run_motion(0.0, 0.0, 5000u);
    CHECK(r.first_drive_ms < 0 && r.off_ms < 0 && teensy_zd_outputs_enabled());
    /* Turn about the left wheel: its target goes to zero once both ramps are
     * done; frozen from then on, it is not a stall. */
    start_motion();
    r = run_motion(0.05, 0.05 / 0.23, 1000u);
    CHECK(r.off_ms < 0);
    plant_frozen[0] = true;
    r = run_motion(0.05, 0.05 / 0.23, 3000u);
    CHECK(r.off_ms < 0 && teensy_zd_outputs_enabled()); CHECK(wheel_drive(0u) == 0);
    CHECK(teensy_zd.app.backend.st.stalls == 0u);
}
/* Counts injected by hand (plant frozen), at 0.05 m/s. */
static int inject_mode;
/* Astra fix3.4 re-check section 1: a bounded excursion every 120 ms, with a
 * burst (> 64 counts) on one leg; never past the starting reading. The
 * first call after the first drive has since = 20. */
static const int32_t rock_back_burst[6] = {-65, 33, 32, 0, 0, 0};
static const int32_t rock_fwd_burst[6] = {-33, -32, 65, 0, 0, 0};
static void inject_counts(int since)
{
    int32_t d = 0;
    if (since < 0) return;
    switch (inject_mode) {
    case 0: d = since == 100 ? 1 : 0; break;               /* below the 2-count threshold */
    case 1: d = since == 160 ? 2 : 0; break;               /* at the threshold, seen at +180 */
    case 2: d = (since / 20) % 2 == 0 ? -1 : 1; break;     /* rocking 0/1 */
    case 3: d = -3; break;                                 /* wrong sign */
    case 4: d = since == 100 ? 100 : 0; break;             /* one burst (no JUMP: < 512) */
    case 5: d = rock_back_burst[(since / 20 - 1) % 6]; break; /* fix3.5: burst back, small return */
    case 6: d = rock_fwd_burst[(since / 20 - 1) % 6]; break;  /* small back, burst return */
    default: break;
    }
    test_encoder_values[0] += d; test_encoder_values[1] += d;
}
static motion_t injected_run(int mode, unsigned ms = 1500u)
{
    start_motion(); plant_frozen[0] = plant_frozen[1] = true;
    inject_mode = mode; per_tick = inject_counts;
    const motion_t r = run_motion(0.05, 0.0, ms);
    per_tick = nullptr;
    return r;
}
static void progress_threshold_rocking_wrong_sign_and_bursts(void)
{
    motion_t r = injected_run(0);
    check_stall_trip(r, true, true);
    r = injected_run(1); /* progress at +180 ms restarts the window there */
    CHECK(r.first_drive_ms >= 0 && r.off_ms == r.first_drive_ms + 380);
    CHECK((teensy_zd.safety_cutoff_mask & CAUSE_STALL) != 0u); CHECK(all_neutral());
    r = injected_run(2);
    check_stall_trip(r, true, true);
    r = injected_run(3);
    check_stall_trip(r, true, true);
    CHECK((suspect()[0] & SUSPECT_JUMP) == 0u);
    r = injected_run(4);
    check_stall_trip(r, true, true);
    CHECK((suspect()[0] & SUSPECT_JUMP) == 0u && teensy_zd.app.backend.st.stall_bursts[0] == 1u);
}
/* fix3.5 item 1: only net progress past the starting reading counts. */
static void rocking_with_a_burst_trips_like_frozen_counts(void)
{
    for (int mode = 5; mode <= 6; ++mode) {
        const motion_t r = injected_run(mode, 5040u);
        std::printf("  fix3.5 rocking (burst %s): first drive %d ms, outputs off %d ms, %u active ticks\n",
                    mode == 5 ? "back" : "forward", r.first_drive_ms, r.off_ms, r.active_ticks);
        check_stall_trip(r, true, true);
        CHECK(teensy_zd.app.backend.st.stall_bursts[0] >= 1u);
    }
}
/* ---- fix3.4 item 2: repeated and queued enables ---- */
static void duplicate_enable_inside_the_gap_keeps_the_baseline(void)
{
    armed_with_fresh_loop_pass();
    advance_us(250u); teensy_zd_foreground_alive(); command(); teensy_zd_host_activity();
    const uint32_t stamp = teensy_zd.safety_fg_us;
    const uint64_t cmd = teensy_zd.safety_cmd_us;
    const unsigned enables = teensy_zd.provider.enables;
    advance_us(10000u);
    teensy_zd_set_enabled(true); /* already armed: ignored */
    CHECK(teensy_zd.safety_fg_us == stamp && teensy_zd.safety_cmd_us == cmd);
    CHECK(teensy_zd.provider.enables == enables); CHECK(teensy_zd_outputs_enabled());
    advance_us(90500u); /* 100.5 ms after the last pass */
    teensy_zd_foreground_alive();
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 8)); CHECK(!teensy_zd_outputs_enabled());
    CHECK(all_neutral());
}
static void queued_enable_after_expiry(bool pit_first)
{
    armed_with_fresh_loop_pass();
    advance_us(250u); teensy_zd_foreground_alive(); command(); teensy_zd_host_activity();
    if (pit_first) {
        stall(150u); /* control ticks continue, no loop pass */
        CHECK(teensy_zd.safety_cutoff_mask == (1u << 8));
    } else {
        advance_us(100500u); /* the PIT before the pass saw 99.75 ms */
    }
    teensy_zd_foreground_alive(); /* pass start, then the executor delivers a queued true */
    teensy_zd_set_enabled(true);
    CHECK(teensy_zd.safety_cutoff_mask == (1u << 8));
    for (int i = 0; i < 10; ++i) { tick(); command(); teensy_zd_host_activity(); }
    CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_isr_latched != 0u || teensy_zd.safety_main_latched != 0u);
}
static void queued_enable_after_pass_first_expiry_is_refused(void) { queued_enable_after_expiry(false); }
static void queued_enable_after_pit_first_expiry_is_refused(void) { queued_enable_after_expiry(true); }
static bool enable_then_drive(void)
{
    teensy_zd_set_enabled(true); tick(); tick(); command();
    for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
    return teensy_zd_outputs_enabled();
}
static void acknowledged_enable_boundary_and_recovery(void)
{
    queued_enable_after_expiry(false);
    teensy_zd_set_enabled(false);
    for (int i = 0; i < 9; ++i) tick();
    advance_us(19999u); teensy_zd_foreground_alive(); /* 199.999 ms after the false */
    CHECK(!enable_then_drive());
    for (int i = 0; i < 15; ++i) tick(); /* the refused attempt used the acknowledgement */
    CHECK(!enable_then_drive());
    teensy_zd_set_enabled(false);
    for (int i = 0; i < 9; ++i) tick();
    advance_us(20000u); teensy_zd_foreground_alive(); /* exactly 200 ms */
    CHECK(enable_then_drive());
    CHECK(teensy_zd.enable_refused == 3u); /* the queued true and two above */
}
/* fix3.5 item 2: a PIT cutoff at any unmask inside the first enable stays
 * latched (Astra fix3.4 re-check section 2). */
static unsigned unmask_target, unmask_count;
static void gap_at_unmask(void)
{
    if (++unmask_count != unmask_target) return;
    teensy_zd.safety_tick_us = teensy_zd.safety_now_us - 21000u; /* control tick 21 ms late */
    test_timer_callback();
}
static void first_enable_keeps_a_concurrent_cutoff(void)
{
    unsigned k = 1u;
    for (;; ++k) {
        setup(); teensy_zd_host_link(true);
        unmask_target = k; unmask_count = 0u; test_unmask_hook = gap_at_unmask;
        teensy_zd_set_enabled(true);
        test_unmask_hook = nullptr;
        if (unmask_count < k) break; /* past the last unmask of the call */
        CHECK((teensy_zd.safety_cutoff_mask & (1u << 2)) != 0u);
        CHECK(teensy_zd.safety_isr_latched != 0u || teensy_zd.safety_main_latched != 0u);
        tick(); tick(); command();
        for (int i = 0; i < 8; ++i) { tick(); teensy_zd_host_activity(); }
        CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
    }
    CHECK(k > 4u);
    setup(); teensy_zd_host_link(true);
    CHECK(enable_then_drive()); /* without a cutoff the first enable works */
}
/* fix3.5 item 3: an acknowledgement belongs to one agent session. */
static void unused_acknowledgement_does_not_survive_a_disconnect(void)
{
    drive(); advance(21u); teensy_zd_board_tick();
    teensy_zd_set_enabled(false);
    teensy_zd_host_link(false);
    for (int i = 0; i < 10; ++i) tick();
    teensy_zd_host_link(true);
    for (int i = 0; i < 10; ++i) tick();
    CHECK(!enable_then_drive()); CHECK(all_neutral());
    CHECK(teensy_zd.safety_isr_latched != 0u || teensy_zd.safety_main_latched != 0u);
    /* A false after the reconnect is a fresh acknowledgement. */
    acknowledge();
    CHECK(enable_then_drive());
}
/* ---- fix3.4 item 4 (Astra fix3.3 section 2): an enabled idle wheel ---- */
static void scramble_wheel(unsigned w)
{
    for (unsigned i = 0u; i < 3u; ++i) {
        const uint8_t p = w ? (i == 0u ? MOTOR2_PWM : i == 1u ? MOTOR2_IN_A : MOTOR2_IN_B)
                            : (i == 0u ? MOTOR1_PWM : i == 1u ? MOTOR1_IN_A : MOTOR1_IN_B);
        pwm[p] = 512; gpio[p] = OAMR_ZD_DIR_ACTIVE_LEVEL; pin_mode[p] = -1; pwm_muxed[p] = true;
        pulled[p] = true;
    }
}
static void wire_recovery_reasserts_an_enabled_idle_wheel(void)
{
    drive(); command(0.0);
    for (int i = 0; i < 40; ++i) { tick(); command(0.0); teensy_zd_host_activity(); }
    CHECK(teensy_zd_outputs_enabled()); CHECK(all_neutral());
    scramble_outputs(); wire_reset(1u);
    CHECK(oamr_wire_force_clock(18u, 19u, 0x13u, 0x13u));
    CHECK(all_neutral()); CHECK(teensy_zd_outputs_enabled());
    /* Mixed: the right wheel neutral, the left one running. */
    drive();
    CHECK(teensy_output_apply(NULL, 1u, OAMR_ZD_DIR_NONE, 0u, 1024u, teensy_zd.safety_now_us));
    CHECK(teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_FWD, 300u, 1024u, teensy_zd.safety_now_us));
    const int lmode = pin_mode[MOTOR1_IN_A], lgpio = gpio[MOTOR1_IN_A];
    scramble_wheel(1u); motor_pin_ops = 0u; wire_reset(0u);
    teensy_zd_wire_restarted();
    CHECK(pin_at_safe_level(MOTOR2_PWM, safe_cfg[5].level));
    CHECK(pin_at_safe_level(MOTOR2_IN_A, safe_cfg[2].level));
    CHECK(pin_at_safe_level(MOTOR2_IN_B, safe_cfg[3].level));
    CHECK(pwm[MOTOR1_PWM] == 300 && pwm_muxed[MOTOR1_PWM]);
    CHECK(pin_mode[MOTOR1_IN_A] == lmode && gpio[MOTOR1_IN_A] == lgpio);
    CHECK(teensy_zd_outputs_enabled());
}
/* Direct ZBLD wiring (manual V1.02 4.1.2: FWD and REV together forbidden):
 * every reversal releases the running direction pin before the other one
 * is pulled LOW, on both wheels, by the output entry point and by the
 * controller; the PWM duty follows. */
static bool released_before_run(uint8_t old_pin, uint8_t new_pin, unsigned from)
{
    unsigned off = 1024u, on = 1024u;
    for (unsigned i = from; i < dir_edges; ++i) {
        if (dir_log[i].pin == old_pin && !dir_log[i].on && off == 1024u) off = i;
        if (dir_log[i].pin == new_pin && dir_log[i].on && on == 1024u) on = i;
    }
    return off < on && on < 1024u;
}
static void reversal_breaks_before_make(void)
{
    const unsigned overlaps = dir_overlaps, push_pull = dir_push_pull;
    drive();
    for (uint8_t w = 0u; w < 2u; ++w) {
        const uint8_t fwd = w ? MOTOR2_IN_A : MOTOR1_IN_A, rev = w ? MOTOR2_IN_B : MOTOR1_IN_B;
        const uint8_t pwm_pin = w ? MOTOR2_PWM : MOTOR1_PWM;
        CHECK(teensy_output_apply(NULL, w, OAMR_ZD_DIR_FWD, 300u, 1024u, teensy_zd.safety_now_us));
        for (unsigned k = 0u; k < 6u; ++k) {
            const bool to_rev = (k % 2u) == 0u;
            const uint8_t from_pin = to_rev ? fwd : rev, to_pin = to_rev ? rev : fwd;
            dir_edges = 0u;
            CHECK(teensy_output_apply(NULL, w, to_rev ? OAMR_ZD_DIR_REV : OAMR_ZD_DIR_FWD, 300u,
                                      1024u, teensy_zd.safety_now_us));
            CHECK(released_before_run(from_pin, to_pin, 0u));
            CHECK(dir_pin_runs(to_pin) && !dir_pin_on(from_pin));
            CHECK(pin_at_safe_level(from_pin, safe_cfg[from_pin == fwd ? 2u * w : 2u * w + 1u].level));
            CHECK(pwm[pwm_pin] == 300 && pwm_muxed[pwm_pin]);
        }
    }
    /* Through the controller: forward, then reverse (the low-speed dither
     * pulses the pin), then stop. Left forward is FWD (MOTOR1 not inverted). */
    dir_edges = 0u;
    bool ran_fwd = false, ran_rev = false;
    for (int i = 0; i < 25; ++i) {
        command(0.05); tick(); teensy_zd_host_activity();
        ran_fwd = ran_fwd || dir_pin_runs(MOTOR1_IN_A);
    }
    unsigned last_fwd_on = 0u;
    for (unsigned i = 0u; i < dir_edges; ++i) {
        if (dir_log[i].pin == MOTOR1_IN_A && dir_log[i].on) last_fwd_on = i;
    }
    for (int i = 0; i < 25; ++i) {
        command(-0.05); tick(); teensy_zd_host_activity();
        ran_rev = ran_rev || dir_pin_runs(MOTOR1_IN_B);
    }
    CHECK(teensy_zd_outputs_enabled() && ran_fwd && ran_rev && dir_edges < 1024u);
    CHECK(released_before_run(MOTOR1_IN_A, MOTOR1_IN_B, last_fwd_on));
    for (int i = 0; i < 10; ++i) { command(0.0); tick(); teensy_zd_host_activity(); }
    CHECK(!dir_pin_on(MOTOR1_IN_A) && !dir_pin_on(MOTOR1_IN_B));
    CHECK(!dir_pin_on(MOTOR2_IN_A) && !dir_pin_on(MOTOR2_IN_B));
    CHECK(dir_overlaps == overlaps && dir_push_pull == push_pull);
}
#else
/* T9: trace images (A, and B with the late PIT) never enable or actuate. */
static void trace_build_never_actuates(void)
{
    setup();
#ifdef OAMR_TEENSY_LATE_PIT
    CHECK(test_timer_starts == 0u);
    teensy_zd_board_start_safety();
    CHECK(teensy_zd.safety_running != 0u);
#endif
    CHECK(test_timer_starts == 1u);
    CHECK(teensy_zd.safety_isr_latched != 0u && teensy_zd.safety_main_latched != 0u);
    CHECK(all_neutral());
    for (int round = 0; round < 3; ++round) {
        teensy_zd_host_link(true);
        teensy_zd_set_enabled(true);
        CHECK((teensy_zd.safety_cutoff_mask & (1u << 5)) != 0u);
        for (int i = 0; i < 30; ++i) {
            command(0.1); tick(); teensy_zd_host_activity();
            CHECK(!teensy_zd_outputs_enabled()); CHECK(all_neutral());
            CHECK(!oamr_zd_output_provider_armed(&teensy_zd.provider));
        }
    }
    /* Even a direct adapter write is refused and leaves the pins neutral. */
    CHECK(!teensy_output_apply(NULL, 0u, OAMR_ZD_DIR_FWD, 512u, 1024u, teensy_zd.safety_now_us));
    CHECK(all_neutral());
    /* Hand-turn counts remain visible in the diagnostic image. */
    const int32_t c0 = debug_counts(0);
    hand_turn(4);
    CHECK(debug_counts(0) == c0 + 28);
}
#endif
/* Over every test of this build: FWD and REV of one drive were never on
 * together, and a HIGH-Z direction pin was never a push-pull output. */
static void direction_pins_never_overlapped_or_pushed(void)
{
    CHECK(dir_overlaps == 0u);
    CHECK(dir_push_pull == 0u);
}
int main(void)
{
    RUN(safe_start_neutralises_pins);
    RUN(no_vector_enters_the_crash_handler_without_the_kill);
    RUN(fault_chain_keeps_the_original_handler);
    RUN(encoder_diag_reports_raw_evidence);
    RUN(control_tick_is_paced_by_the_pit);
    RUN(entry_points_mask_the_control_tick);
    RUN(early_neutral_applies_the_safe_level_to_all_six_pins);
    RUN(fault_kill_rows_follow_the_safe_level_table);
    RUN(every_neutral_path_applies_the_safe_level);
    RUN(debug_counts_are_raw_reader_counts_even_after_a_jump);
    RUN(wire_recovery_touches_only_sda_and_scl);
    RUN(wire_recovery_reapplies_the_safe_levels);
#ifdef OAMR_TEENSY_SETUP_TRACE
    RUN(trace_build_never_actuates);
    RUN(direction_pins_never_overlapped_or_pushed);
    return TEST_END();
#else
    RUN(coalesced_callbacks_expire_on_first_callback);
    RUN(one_missed_period_latches_service_gap); RUN(late_but_serviced_callback_is_not_a_gap);
    RUN(stopped_counter_latches); RUN(main_and_isr_share_the_counter);
    RUN(encoders_sampled_while_latched); RUN(odometry_is_taken_once_per_fresh_sample);
    RUN(boot_and_configuration); RUN(no_timer_never_initialises_outputs);
    RUN(blocked_main_loop_cuts_output); RUN(command_timeout_boundary_with_live_loop);
    RUN(cutoff_latch_and_deliberate_recovery);
    RUN(command_timeout_exact_age_and_disconnect_recovery);
    RUN(host_expiry_with_live_loop); RUN(invalid_commands_do_not_refresh_host_or_command);
    RUN(interrupted_write_cannot_restore_motion); RUN(cutoff_during_rearm_cannot_clear_latch);
    RUN(long_latched_pause_is_not_a_no_edge_fault);
    RUN(foreground_deadline_99_100_101_ms);
    RUN(completed_foreground_stall_stays_latched);
    RUN(foreground_deadline_not_armed_before_enable);
    RUN(any_completed_gap_from_100_ms_latches);
    RUN(completed_gap_across_the_32_bit_microsecond_wrap);
    RUN(command_after_an_unobserved_expiry_is_refused);
    RUN(enable_after_an_unobserved_expiry_is_refused);
    RUN(wire_recovery_while_driving_leaves_the_outputs);
    RUN(foreground_stall_recorded_while_latched);
    RUN(unchanged_direction_only_updates_the_duty);
    RUN(rearm_refused_after_gap_seen_while_latched);
    RUN(rearm_refused_when_deadline_passed_unserviced);
    RUN(clean_rearm_still_works);
    RUN(frozen_counts_at_0_05_mps); RUN(frozen_counts_at_0_3_mps); RUN(frozen_counts_reverse);
    RUN(frozen_counts_with_zero_integral); RUN(one_wheel_frozen_disables_both);
    RUN(encoder_returns_no_resume_until_deliberate_rearm);
    RUN(healthy_motion_and_idle_do_not_trip);
    RUN(progress_threshold_rocking_wrong_sign_and_bursts);
    RUN(rocking_with_a_burst_trips_like_frozen_counts);
    RUN(duplicate_enable_inside_the_gap_keeps_the_baseline);
    RUN(queued_enable_after_pass_first_expiry_is_refused);
    RUN(queued_enable_after_pit_first_expiry_is_refused);
    RUN(acknowledged_enable_boundary_and_recovery);
    RUN(first_enable_keeps_a_concurrent_cutoff);
    RUN(unused_acknowledgement_does_not_survive_a_disconnect);
    RUN(wire_recovery_reasserts_an_enabled_idle_wheel);
    RUN(reversal_breaks_before_make);
    RUN(direction_pins_never_overlapped_or_pushed);
    return TEST_END();
#endif
}

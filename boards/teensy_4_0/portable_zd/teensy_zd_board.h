/* SPDX-License-Identifier: MIT */
#ifndef TEENSY_ZD_BOARD_H
#define TEENSY_ZD_BOARD_H

#include "oamr/zd_session.h"
#include "teensy_zd_i2c_guard.h"
#include "teensy_zd_safe_level.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    oamr_zd_app_t app;
    oamr_drive_safety_hooks_t hooks;
    oamr_zd_output_provider_t provider;
    uint32_t boot_disabled;
    uint32_t fault_vectors_ok; /* every fatal vector carries the motor kill (T1) */
    /* Encoder edge-rate plausibility (bench finding 3), diagnostic only. */
    uint32_t enc_edge_last[OAMR_ZD_WHEELS];
    uint32_t enc_edge_max_tick[OAMR_ZD_WHEELS];
    uint32_t enc_edge_bursts[OAMR_ZD_WHEELS];
    /* Control tick in its own IRQ (T3): pacing and measured timing. */
    volatile uint8_t ctl_running;
    volatile uint64_t ctl_req_us;
    uint64_t ctl_last_us;
    uint32_t ctl_max_gap_us; /* longest interval between two control ticks */
    uint32_t ctl_ticks;
    volatile uint32_t fg_alive_us; /* low 32 bits of board time at the last loop pass */
    volatile uint8_t fg_seen;
    uint32_t fg_max_gap_us;        /* longest interval between two loop passes */
    volatile uint32_t safety_fg_us; /* low 32 bits of board time at the last loop pass (PIT deadline) */
    volatile uint8_t safety_fg_armed; /* foreground deadline checked by the PIT (first enable on) */
    uint32_t publish_errors;
    uint64_t odom_taken_us; /* stamp of the last odometry sample handed out */
    /* Only these small scalars are shared with the 1 ms safety ISR. */
    volatile uint64_t safety_now_us;
    volatile uint64_t safety_cmd_us;
    volatile uint64_t safety_host_us;
    volatile uint64_t safety_tick_us;
    volatile uint32_t safety_cutoffs;
    volatile uint32_t safety_cutoff_mask;
    volatile uint32_t safety_hw_last; /* free-running counter at the last callback */
    volatile uint32_t safety_hw_rem;  /* sub-microsecond counter remainder */
    volatile uint32_t safety_max_gap_us;
    volatile uint32_t safety_events;    /* deadline/clock violations seen, latched or not */
    volatile uint32_t safety_seen_mask; /* causes seen while already latched */
    volatile uint8_t safety_running;
    volatile uint8_t safety_isr_latched;
    uint8_t safety_main_latched;
    /* fix3.4 item 2: /debug/enable false latches and acknowledges every
     * latch so far; true from a latched state needs it, ENABLE_ACK_MIN_US
     * earlier, and consumes it. */
    uint8_t enable_ack_valid;
    uint64_t enable_ack_us;
    uint32_t enable_refused;     /* true refused for lack of acknowledgement */
    uint32_t enable_duplicates;  /* true while already armed: ignored */
    uint32_t stall_seen;         /* backend stall trips already latched (bit 9) */
#ifdef OAMR_TEENSY_HOST_TEST
    /* Test-only event hook: production leaves it NULL and adds no behavior. */
    void (*safety_rearm_hook)(void *ctx);
    void *safety_rearm_hook_ctx;
#endif
} teensy_zd_board_t;

extern teensy_zd_board_t teensy_zd;
/* Per-pin safe level of the six motor outputs, as linked (fix3.2 item 2). */
extern const oamr_safe_out_t oamr_motor_safe_outputs[OAMR_MOTOR_OUTPUTS];
/* Every I2Cdev::readBytes of the image (linked wrapper, T7). */
extern oamr_i2c_stats_t teensy_zd_i2c;

/* Raw encoder evidence for the bench: tells "no edges at the pins" from
 * "edges but no count" from "count but not published". */
typedef struct {
    int32_t raw[OAMR_ZD_WHEELS];      /* PJRC reader (quadrature-decoded, config inversion) */
    int32_t position[OAMR_ZD_WHEELS]; /* portable odometry accumulator (/debug/encoders [1]/[9]) */
    uint32_t edges[OAMR_ZD_WHEELS][2]; /* pin-change interrupts since boot, channel A, B */
    uint8_t level[OAMR_ZD_WHEELS][2];  /* present input level, channel A, B */
    uint32_t samples[OAMR_ZD_WHEELS];
    uint32_t jumps[OAMR_ZD_WHEELS];
    uint32_t suspect[OAMR_ZD_WHEELS];  /* OAMR_ZD_SUSPECT_* */
    bool valid[OAMR_ZD_WHEELS];
    uint32_t max_edges_per_tick[OAMR_ZD_WHEELS]; /* A+B edges in one 20 ms tick, maximum */
    uint32_t edge_bursts[OAMR_ZD_WHEELS]; /* ticks above OAMR_TEENSY_EDGE_BURST_PER_S */
} teensy_zd_encoder_diag_t;

/* Serviced A+B edges per second, over the measured control-tick interval,
 * above which the tick is counted as an implausible burst: 6,400/s = 6.25
 * wheel rev/s at 1,024 edges/rev, 4.7x the 80 rpm ceiling. Diagnostic only,
 * nothing is dropped. The quadrature layer separately rejects a net step of
 * more than 512 counts per tick (JUMP) from the odometry accumulator; the raw
 * PJRC count on /debug/left|right z is never filtered. */
#define OAMR_TEENSY_EDGE_BURST_PER_S 6400u

/* Called from the core's startup_middle_hook (before the USB delay and the
 * C++ constructors): the six motor pins go to their configured safe level. */
void teensy_zd_board_early_neutral(void);

/* First call in setup(), before any USB wait or trace output: configures the
 * six motor pins inactive and installs the fault-context motor kill. Also
 * called by teensy_zd_board_setup(); repeating it is harmless. */
void teensy_zd_board_safe_start(void);

/* Call before IMU, micro-ROS or other potentially blocking initialisation.
 * Constructs the real PWM/GPIO adapter and confirms both wheels disabled. */
void teensy_zd_board_setup(void);

#ifdef OAMR_TEENSY_LATE_PIT
/* DEBUG ONLY, never for motion: starts the 1 kHz safety timer that
 * teensy_zd_board_setup() otherwise starts. Call once at the end of setup(). */
void teensy_zd_board_start_safety(void);
#endif

/* The 50 Hz control tick. On the target it runs only in the control IRQ
 * (IRQ_SOFTWARE, paced by the safety PIT); the sketch must not call it. Host
 * tests call it directly in place of that IRQ. The 1 ms PIT cuts physical
 * outputs if this tick, a command or the host misses its deadline. */
void teensy_zd_board_tick(void);
/* Nesting depth of the control-IRQ mask held by board entry points (0 when
 * no entry point is active). */
uint32_t teensy_zd_ctl_lock_depth(void);
/* Timing evidence /debug/encoders [41]-[43], [47], copied in one snapshot
 * with the control IRQ and interrupts masked (fix3.2 item 4). */
typedef struct {
    uint32_t ctl_max_gap_us;    /* [41] longest control-tick interval */
    uint32_t safety_max_gap_us; /* [42] longest safety-PIT interval */
    uint32_t fg_max_gap_us;     /* [43] longest interval between loop passes */
    uint32_t ctl_ticks;         /* [47] control ticks run */
} teensy_zd_timing_t;
void teensy_zd_timing(teensy_zd_timing_t *timing);
/* Called once per sketch loop pass. After the first deliberate enable, the
 * 1 ms safety PIT latches neutral (cause bit 8) when no pass was seen for
 * 100 ms; a later pass cannot clear it. The pass checks the previous stamp
 * before replacing it, so a completed gap >= 100 ms latches too (fix3.3). */
void teensy_zd_foreground_alive(void);

/* fix3.3 item 2: I2C bus recovery. build.sh patches PJRC's
 * TwoWire::force_clock() (Wire 1.60) to call this. It drives only the SDA
 * and SCL pins (mux, DR_SET/DR_CLEAR, their own GDIR bit, each GDIR write
 * with interrupts masked) and refuses a motor pin; then, unless a wheel is
 * being driven, the six motor outputs go back to their safe levels. */
bool oamr_wire_force_clock(uint8_t sda_pin, uint8_t scl_pin, uint32_t sda_mux, uint32_t scl_mux);
void oamr_wire_gdir_output(uint8_t pin);
/* After an I2C bus restart (Wire.begin in the IMU recovery): the six motor
 * outputs back to their safe levels unless a wheel is being driven. */
void teensy_zd_wire_restarted(void);

bool teensy_zd_cmd_vel(const double twist[6]);
void teensy_zd_tune(const double twist[6]);
void teensy_zd_enc_cal(const float *data, uint32_t count);
void teensy_zd_set_enabled(bool enable);
void teensy_zd_host_link(bool up);
void teensy_zd_host_activity(void);

bool teensy_zd_outputs_enabled(void);
uint32_t teensy_zd_inhibit(void);
void teensy_zd_debug(oamr_zd_debug_t *debug);
void teensy_zd_encoder_diag(teensy_zd_encoder_diag_t *diag);
#ifdef OAMR_TEENSY_FAULT_TEST
/* FAULT-INJECTION FIXTURE IMAGE ONLY (variant F, manual CI build; both
 * motors unplugged AND both drive DC inputs isolated). 'T': left PWM 10 %
 * then the thermal panic IRQ; 'H': left REV high then a HardFault. Returns
 * false (refused) unless the fault kill is on every vector; otherwise never
 * returns. */
bool teensy_zd_fault_test(char kind);
#endif
void teensy_zd_odom(oamr_zd_odom_t *odom);
/* True once per new valid odometry sample no older than two control periods;
 * *age_us is its age on the board clock. Otherwise odom is marked invalid with
 * zero velocity and must not be published (no restamping of cached poses). */
bool teensy_zd_odom_take(oamr_zd_odom_t *odom, uint64_t *age_us);

#ifdef __cplusplus
}
#endif

#endif

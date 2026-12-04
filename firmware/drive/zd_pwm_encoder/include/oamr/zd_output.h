/* SPDX-License-Identifier: MIT */
/*
 * Option B output adapter: speed command (PWM duty) and FWD/REV direction for
 * one ZBLD.C20-120L2R driver per wheel.
 *
 * Two implementations of oamr_zd_output_ops_t:
 *   - the real one on the board (boards/stm32/OpenAMRobot/App/Src/
 *     app_zd_output.c): timer PWM and GPIO, built only when the firmware owner
 *     has released the pins and the conditioning;
 *   - the no-output adapter here (oamr_zd_output_log_ops): touches nothing,
 *     logs every request it would have applied. Used on the host, in SIL, in
 *     Renode and in every board image until the pins are released.
 *
 * Rules enforced here, before any adapter sees a request:
 *   - never FWD and REV at the same time (one direction value per wheel);
 *   - a direction change passes through NONE with zero duty for one tick
 *     (break before make);
 *   - zero duty whenever the direction is NONE;
 *   - outputs start disabled: before oamr_zd_output_enable(true) every
 *     request is turned into NONE / zero duty;
 *   - the adapter's state is what it confirmed, not what was asked: an apply
 *     or disable call that returns false leaves the pins unknown. The
 *     output then latches (NOT_READY at start, UNCERTAIN later), refuses
 *     every request and every enable on both wheels, and leaves the latch
 *     only through oamr_zd_output_rearm() after a confirmed disable of both
 *     wheels. Break before make compares against the confirmed direction.
 * Whether and when outputs are enabled is not decided here: it is the
 * firmware owner's enable boundary (drive_safety_hooks.h, permit provider).
 */
#ifndef OAMR_ZD_OUTPUT_H
#define OAMR_ZD_OUTPUT_H

#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OAMR_ZD_WHEEL_LEFT 0u
#define OAMR_ZD_WHEEL_RIGHT 1u
#define OAMR_ZD_WHEELS 2u

typedef enum {
    OAMR_ZD_DIR_NONE = 0, /* both direction outputs inactive */
    OAMR_ZD_DIR_FWD = 1,
    OAMR_ZD_DIR_REV = 2
} oamr_zd_dir_t;

typedef enum {
    OAMR_ZD_EVT_BOOT = 1,       /* adapter initialised, outputs inactive */
    OAMR_ZD_EVT_APPLY = 2,      /* a wheel request */
    OAMR_ZD_EVT_DISABLE = 3,    /* all outputs inactive */
    OAMR_ZD_EVT_HOST_UP = 4,    /* host link session up (reconnect) */
    OAMR_ZD_EVT_HOST_DOWN = 5,  /* host link session lost */
    OAMR_ZD_EVT_CMD_REJECTED = 6, /* malformed command (NaN, Inf, out of range) */
    OAMR_ZD_EVT_CMD_STALE = 7   /* command older than the timeout baseline */
} oamr_zd_event_t;

typedef struct {
    /* Apply one wheel: direction then compare value (0..period). The adapter
     * must leave the other direction inactive before it asserts this one. */
    bool (*apply)(void *ctx, uint8_t wheel, oamr_zd_dir_t dir, uint32_t compare, uint32_t period,
                  uint64_t now_us);
    /* Every output inactive (both wheels NONE, zero duty). */
    bool (*disable_all)(void *ctx, uint64_t now_us);
    /* Optional: record an event that is not an output (may be NULL). */
    void (*note)(void *ctx, oamr_zd_event_t event, uint32_t detail, uint64_t now_us);
    void *ctx;
} oamr_zd_output_ops_t;

typedef struct {
    oamr_zd_dir_t dir;
    uint32_t compare;
} oamr_zd_wheel_out_t;

/* Output adapter state. Zero is NOT_READY so a zeroed object never drives. */
typedef enum {
    OAMR_ZD_OUT_NOT_READY = 0, /* not initialised, or the startup disable failed */
    OAMR_ZD_OUT_READY = 1,     /* every pin state confirmed by the adapter */
    OAMR_ZD_OUT_UNCERTAIN = 2  /* an apply or disable failed: pins unknown */
} oamr_zd_output_state_t;

typedef struct {
    oamr_zd_output_ops_t ops;
    uint32_t period;          /* timer compare range (ARR + 1) */
    float pwm_max;            /* controller PWM scale that maps to full duty */
    bool enabled;             /* false at start */
    bool motor_invert[OAMR_ZD_WHEELS]; /* legacy MOTOR1_INV / MOTOR2_INV */
    oamr_zd_output_state_t state;
    /* Last value handed to the adapter, whatever it answered. */
    oamr_zd_wheel_out_t requested[OAMR_ZD_WHEELS];
    /* Last value the adapter confirmed (apply or disable returned true).
     * Meaningful only while confirmed_valid[wheel]. */
    oamr_zd_wheel_out_t confirmed[OAMR_ZD_WHEELS];
    bool confirmed_valid[OAMR_ZD_WHEELS];
    uint32_t requests;
    uint32_t forced_neutral;  /* direction change held at NONE for one tick */
    uint32_t adapter_failures;
    uint32_t refused;         /* requests refused while NOT_READY or UNCERTAIN */
    uint32_t latches;         /* entries into UNCERTAIN */
    uint32_t rearms;          /* successful oamr_zd_output_rearm() calls */
} oamr_zd_output_t;

/* Converts a signed controller PWM value to direction and compare value. */
oamr_zd_wheel_out_t oamr_zd_output_plan(float pwm, float pwm_max, uint32_t period, bool invert);

/* INVALID: bad arguments (nothing usable). ERROR: arguments fine but the
 * startup disable was not confirmed; the object holds the ops and stays
 * NOT_READY (refuses every request and enable until a rearm). OK: READY,
 * both wheels confirmed NONE, outputs disabled. */
oamr_status_t oamr_zd_output_init(oamr_zd_output_t *out, const oamr_zd_output_ops_t *ops,
                                  uint32_t period, float pwm_max, bool left_invert,
                                  bool right_invert, uint64_t now_us);
/* The enable boundary. false forces every output inactive at once (a failed
 * disable latches UNCERTAIN). true is refused unless the state is READY. */
void oamr_zd_output_enable(oamr_zd_output_t *out, bool enabled, uint64_t now_us);
/* Leave NOT_READY or UNCERTAIN. Always commands a fresh disable of every
 * output; READY only when the adapter confirms it (both wheels NONE). Outputs stay disabled: enabling again is a
 * separate oamr_zd_output_enable(true). OK when READY on return, ERROR when
 * still latched. Called only from the enable authority (the firmware
 * owner's permit provider); nothing in this module or the board image calls
 * it on its own. */
oamr_status_t oamr_zd_output_rearm(oamr_zd_output_t *out, uint64_t now_us);
bool oamr_zd_output_ready(const oamr_zd_output_t *out);
/* Request one wheel's signed PWM. Applies the rules above. ERROR when the
 * adapter refused (the output is then UNCERTAIN) or when the request was
 * refused because the output is not READY (the wheel is then driven to NONE
 * if the adapter accepts it, to collect a confirmed disable). */
oamr_status_t oamr_zd_output_set(oamr_zd_output_t *out, uint8_t wheel, float pwm,
                                 uint64_t now_us);
void oamr_zd_output_disable_all(oamr_zd_output_t *out, uint64_t now_us);
void oamr_zd_output_note(oamr_zd_output_t *out, oamr_zd_event_t event, uint32_t detail,
                         uint64_t now_us);

/* ---- no-output adapter ---- */
#define OAMR_ZD_LOG_DEPTH 64u

typedef struct {
    uint64_t at_us;
    uint8_t event;   /* oamr_zd_event_t */
    uint8_t wheel;   /* APPLY only */
    uint8_t dir;     /* APPLY only */
    uint32_t compare; /* APPLY: compare value; others: detail */
    uint32_t period;
} oamr_zd_log_entry_t;

typedef struct {
    oamr_zd_log_entry_t ring[OAMR_ZD_LOG_DEPTH];
    uint32_t head;     /* next write */
    uint32_t total;    /* entries ever written */
    uint32_t by_event[8];
    uint32_t both_dirs_seen; /* stays 0: would mean FWD and REV together */
    oamr_zd_wheel_out_t state[OAMR_ZD_WHEELS]; /* what the pins would show */
    /* Optional sink for every entry (printf on the host, a Renode-visible
     * buffer on the board). May be NULL. */
    void (*sink)(void *sink_ctx, const oamr_zd_log_entry_t *entry);
    void *sink_ctx;
} oamr_zd_output_log_t;

extern const oamr_zd_output_ops_t oamr_zd_output_log_ops_template;
/* ops for a log instance (ctx = log). */
oamr_zd_output_ops_t oamr_zd_output_log_ops(oamr_zd_output_log_t *log);
void oamr_zd_output_log_init(oamr_zd_output_log_t *log);
/* n-th newest entry (0 = newest); false if not held. */
bool oamr_zd_output_log_get(const oamr_zd_output_log_t *log, uint32_t n,
                            oamr_zd_log_entry_t *entry);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_ZD_OUTPUT_H */

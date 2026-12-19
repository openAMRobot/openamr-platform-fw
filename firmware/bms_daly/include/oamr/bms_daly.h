/* SPDX-License-Identifier: MIT */
#ifndef OAMR_BMS_DALY_H
#define OAMR_BMS_DALY_H

#include "oamr/can_frame.h"
#include "oamr/status.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Decoder, freshness and poll timing for the Daly BMS DL-R10K-FTJ on a CAN bus, protocol "KVMS internal network CAN protocol,
 * customer version 2026" (Daly, sheet "real-time information"; the frame table with the sheet rows is in
 * docs/hardware/stm32h723/daly-bms-can.md). Portable C11: no HAL, no clock, no allocation. The caller passes every time.
 *
 * Identifier (29 bit, extended): 0x04 | data ID | destination | source.
 *   query    0x0400FF80: data ID 0, destination 0xFF (all boards), source 0x80 (the host), 8 data bytes, all 0.
 *   reply    0x04 | data ID | 0x80 | board number, for example 0x04028001 for data ID 2 of board 1.
 * Multi-byte fields are big-endian (the sheet names them _H and _L). This is NOT the older Daly V1.0 layout (0x18 | 0x90...).
 *
 * Nothing here is guessed: a frame with the wrong identifier pattern, an unknown data ID, a data length shorter than the
 * frame needs, a field outside what its definition allows, or error flags is counted and not stored. A field the sheet
 * does not define (the coding of the MOS states, the sign of the current) is stored raw.
 *
 * Freshness (see oamr_bms_daly_health): the pack-voltage frame (data ID 2) counts as a sign of life only when its Life
 * counter differs from the Life of the previous accepted data-ID-2 frame (the first one counts). If no such frame has
 * arrived for stale_periods poll periods the health is STALE. A BMS that answers with a frozen Life counter therefore
 * goes stale like one that does not answer.
 */

#define OAMR_BMS_DALY_PRIORITY UINT8_C(0x04)
#define OAMR_BMS_DALY_HOST_ADDRESS UINT8_C(0x80)
#define OAMR_BMS_DALY_BROADCAST UINT8_C(0xFF)
#define OAMR_BMS_DALY_QUERY_ID UINT32_C(0x0400FF80)

#define OAMR_BMS_DALY_ID_CELL_VOLTAGES UINT8_C(0x00)
#define OAMR_BMS_DALY_ID_CELL_TEMPERATURES UINT8_C(0x01)
#define OAMR_BMS_DALY_ID_TOTAL0 UINT8_C(0x02)
#define OAMR_BMS_DALY_ID_TOTAL1 UINT8_C(0x03)
#define OAMR_BMS_DALY_ID_CELL_STATS UINT8_C(0x04)
#define OAMR_BMS_DALY_ID_TEMPERATURE_STATS UINT8_C(0x05)
#define OAMR_BMS_DALY_ID_MOS_STATES UINT8_C(0x06)
#define OAMR_BMS_DALY_ID_STATUS1 UINT8_C(0x07)
#define OAMR_BMS_DALY_ID_STATUS2 UINT8_C(0x08)
#define OAMR_BMS_DALY_ID_FAULTS_HW UINT8_C(0x09)
#define OAMR_BMS_DALY_ID_CHARGE_INFO UINT8_C(0x0B)
#define OAMR_BMS_DALY_ID_CURRENT_LIMIT UINT8_C(0x0D)
#define OAMR_BMS_DALY_ID_FAULTS_PAGED UINT8_C(0x0E)
#define OAMR_BMS_DALY_ID_COUNT 15u /* counters are kept for data IDs 0x00 to 0x0E */

#define OAMR_BMS_DALY_MAX_CELL_FRAMES 11u /* 3 cells per frame: 33 cells */
#define OAMR_BMS_DALY_MAX_CELLS (OAMR_BMS_DALY_MAX_CELL_FRAMES * 3u)
#define OAMR_BMS_DALY_MAX_TEMP_FRAMES 4u /* 7 sensors per frame: 28 sensors */
#define OAMR_BMS_DALY_MAX_TEMPS (OAMR_BMS_DALY_MAX_TEMP_FRAMES * 7u)
#define OAMR_BMS_DALY_FAULT_PAGES 4u /* pages 1 to 4 of data ID 0x0E are kept */

#define OAMR_BMS_DALY_CURRENT_OFFSET_DA 30000 /* raw current minus this is 0.1 A; the direction of positive is an open question */
#define OAMR_BMS_DALY_TEMPERATURE_OFFSET_C 40 /* raw temperature minus this is degrees Celsius */

/* The board number must not be 0, the host address 0x80 or the broadcast address 0xFF; 1 to 0x7F is accepted. */
#define OAMR_BMS_DALY_BOARD_MIN 1u
#define OAMR_BMS_DALY_BOARD_MAX 0x7Fu

typedef struct {
    uint8_t board;              /* source address of the replies, 1 to 0x7F */
    uint32_t poll_period_us;    /* the period of the query: the unit of the stale limit */
    uint32_t stale_periods;     /* periods without a sign of life before STALE, 1 to 100 */
    bool require_life_progress; /* true: a frozen Life counter is no sign of life (the rule above); false: any valid data-ID-2 frame is */
    uint16_t pack_max_dv;       /* plausibility ceiling of the pack voltage in 0.1 V, 0 = no check (TODO(Evans): a board setting) */
    uint16_t current_abs_max_da; /* plausibility limit of |current| in 0.1 A, 0 = no check (TODO(Evans): the rating is not in the sheet) */
} oamr_bms_daly_config_t;

typedef struct { /* data ID 0x02 */
    bool valid;
    uint64_t rx_us;
    uint16_t pack_dv;   /* total voltage, 0.1 V */
    int32_t current_da; /* raw - 30000, 0.1 A; the sign is NOT yet tied to charge or discharge */
    uint16_t soc_dpct;  /* 0.1 %, 0 to 1000 */
    uint8_t life;
} oamr_bms_total0_t;

typedef struct { /* data ID 0x04 */
    bool valid;
    uint64_t rx_us;
    uint16_t max_mv;
    uint8_t max_cell;
    uint16_t min_mv;
    uint8_t min_cell;
    uint16_t diff_mv;
} oamr_bms_cell_stats_t;

typedef struct { /* data ID 0x05 */
    bool valid;
    uint64_t rx_us;
    int16_t max_c;
    uint8_t max_sensor;
    int16_t min_c;
    uint8_t min_sensor;
    uint8_t diff_c;
} oamr_bms_temperature_stats_t;

typedef struct { /* data ID 0x06: the coding of each state is not given by the sheet, raw bytes */
    bool valid;
    uint64_t rx_us;
    uint8_t charge_mos;
    uint8_t discharge_mos;
    uint8_t precharge_mos;
    uint8_t heater_mos;
    uint8_t fan_mos;
} oamr_bms_mos_states_t;

typedef struct { /* data ID 0x07 */
    bool valid;
    uint64_t rx_us;
    uint8_t battery_state; /* 0 idle, 1 charging, 2 discharging */
    uint8_t charger_detected;
    uint8_t load_detected;
    uint8_t do_state; /* bit n = DO(n+1) */
    uint8_t di_state; /* bit0 power key, bit1 key, bit2 soft switch, bit3 to bit7 DI1 to DI5 */
} oamr_bms_status1_t;

typedef struct { /* data ID 0x08; the byte order of the remaining capacity is not stated by the sheet: big-endian assumed */
    bool valid;
    uint64_t rx_us;
    uint8_t cell_count;
    uint8_t ntc_count;
    uint32_t remaining_mah;
    uint16_t cycles;
} oamr_bms_status2_t;

typedef struct { /* data ID 0x09: eight bytes of flags, see docs/hardware/stm32h723/daly-bms-can.md */
    bool valid;
    uint64_t rx_us;
    uint8_t flags[8];
} oamr_bms_faults_hw_t;

typedef struct { /* data ID 0x0E: seven bytes per page; page n of the sheet is index n - 1 */
    uint8_t pages_seen; /* bit n - 1 set when page n has arrived */
    uint64_t rx_us[OAMR_BMS_DALY_FAULT_PAGES];
    uint8_t bytes[OAMR_BMS_DALY_FAULT_PAGES][7];
} oamr_bms_faults_paged_t;

typedef struct {
    uint32_t frames;            /* every frame offered to the decoder */
    uint32_t accepted;          /* decoded and stored */
    uint32_t not_bms;           /* not an extended data frame of the pattern 0x04 | data ID | 0x80 | source */
    uint32_t other_board;       /* the pattern, another source */
    uint32_t unknown_id;        /* a data ID that the sheet does not define */
    uint32_t known_not_decoded; /* a data ID of the sheet that this decoder does not use (0x03, 0x0B, 0x0D) */
    uint32_t malformed_length;  /* fewer data bytes than the frame needs */
    uint32_t malformed_range;   /* a field outside what its definition allows */
    uint32_t error_flagged;     /* the frame carried error flags */
    uint32_t time_regressed;    /* the receive time is older than the last sign of life */
    uint32_t life_repeats;      /* accepted data-ID-2 frames whose Life equals the previous one */
    uint32_t per_id[OAMR_BMS_DALY_ID_COUNT]; /* accepted frames per data ID */
} oamr_bms_daly_stats_t;

typedef enum {
    OAMR_BMS_HEALTH_WAITING = 0, /* no sign of life yet, and fewer than stale_periods since the start */
    OAMR_BMS_HEALTH_FRESH = 1,
    OAMR_BMS_HEALTH_STALE = 2 /* no sign of life for more than stale_periods x poll period (never heard counts from the start) */
} oamr_bms_health_t;

typedef struct {
    oamr_bms_daly_config_t config;
    uint64_t start_us;
    uint64_t last_progress_us;
    bool have_progress;
    bool have_life;
    uint8_t last_life;

    oamr_bms_total0_t total0;
    oamr_bms_cell_stats_t cell_stats;
    oamr_bms_temperature_stats_t temperature_stats;
    oamr_bms_mos_states_t mos;
    oamr_bms_status1_t status1;
    oamr_bms_status2_t status2;
    oamr_bms_faults_hw_t faults_hw;
    oamr_bms_faults_paged_t faults_paged;

    uint16_t cell_mv[OAMR_BMS_DALY_MAX_CELLS]; /* data ID 0x00, by cell index; valid where the frame number is in cell_frames */
    uint16_t cell_frames;                      /* bit n - 1 set when frame number n of data ID 0x00 has arrived */
    int16_t temperature_c[OAMR_BMS_DALY_MAX_TEMPS]; /* data ID 0x01, by sensor index, positional (see the document) */
    uint8_t temperature_frames;                /* bit n - 1 set when frame number n of data ID 0x01 has arrived */

    uint64_t last_rx_us[OAMR_BMS_DALY_ID_COUNT]; /* receive time of the last accepted frame of each data ID */
    oamr_bms_daly_stats_t stats;
} oamr_bms_daly_t;

typedef enum {
    OAMR_BMS_FRAME_ACCEPTED = 0,
    OAMR_BMS_FRAME_NOT_BMS,
    OAMR_BMS_FRAME_OTHER_BOARD,
    OAMR_BMS_FRAME_UNKNOWN_ID,
    OAMR_BMS_FRAME_NOT_DECODED,
    OAMR_BMS_FRAME_MALFORMED_LENGTH,
    OAMR_BMS_FRAME_MALFORMED_RANGE,
    OAMR_BMS_FRAME_ERROR_FLAGGED,
    OAMR_BMS_FRAME_TIME_REGRESSED
} oamr_bms_frame_result_t;

/* The reply identifier of a data ID and a board. */
static inline uint32_t oamr_bms_daly_reply_id(uint8_t data_id, uint8_t board)
{
    return ((uint32_t)OAMR_BMS_DALY_PRIORITY << 24) | ((uint32_t)data_id << 16) | ((uint32_t)OAMR_BMS_DALY_HOST_ADDRESS << 8) | (uint32_t)board;
}

/* OAMR_STATUS_INVALID for a NULL pointer, a board outside 1 to 0x7F, a zero poll period, or stale_periods outside 1 to 100. */
oamr_status_t oamr_bms_daly_init(oamr_bms_daly_t *bms, const oamr_bms_daly_config_t *config, uint64_t now_us);

/* Start the freshness baselines again (a clock discontinuity: times kept so far prove nothing). The data and the counters stay. */
void oamr_bms_daly_restart(oamr_bms_daly_t *bms, uint64_t now_us);

/* The query frame 0x0400FF80 with eight zero bytes. */
void oamr_bms_daly_query_frame(oamr_can_frame_t *frame);

/* Decode one received frame; rx_us is its receive time. Never stores a frame that the result does not call accepted. */
oamr_bms_frame_result_t oamr_bms_daly_on_frame(oamr_bms_daly_t *bms, const oamr_can_frame_t *frame, uint64_t rx_us);

oamr_bms_health_t oamr_bms_daly_health(const oamr_bms_daly_t *bms, uint64_t now_us);

/* The stale limit in microseconds: stale_periods x poll period. */
uint64_t oamr_bms_daly_stale_limit_us(const oamr_bms_daly_t *bms);

/* True when an accepted frame of the data ID is not older than max_age_us (false for an ID without a frame). */
bool oamr_bms_daly_id_fresh(const oamr_bms_daly_t *bms, uint8_t data_id, uint64_t now_us, uint64_t max_age_us);

/* Pack voltage in millivolts when the health is FRESH and the data-ID-2 frame is valid; false otherwise. */
bool oamr_bms_daly_pack_mv(const oamr_bms_daly_t *bms, uint64_t now_us, uint32_t *pack_mv);

/* A 3-bit alarm level of the paged fault frame (data ID 0x0E): bits shift+2 to shift of a byte (0 = none, 1 to 7 = level). */
static inline uint8_t oamr_bms_daly_alarm_level(uint8_t byte, uint8_t shift)
{
    return (uint8_t)(((uint32_t)byte >> shift) & 0x07u);
}

/*
 * Poll timing. due() says whether the query is to be sent now; the caller sends it and calls sent(). A query is sent only when
 * the bus is healthy and the transmit side is idle (the previous query has left): otherwise the schedule waits, never queues a
 * second query and never bursts after an outage (at most one query per call). The first query is due at the first call.
 */
typedef struct {
    uint32_t period_us;
    uint64_t next_due_us;
    bool started;
    uint32_t sent;
    uint32_t skipped_unhealthy; /* due episodes with an unhealthy bus or a busy transmit side (counted once each) */
    bool skipping;
} oamr_bms_poll_t;

oamr_status_t oamr_bms_poll_init(oamr_bms_poll_t *poll, uint32_t period_us);
bool oamr_bms_poll_due(oamr_bms_poll_t *poll, uint64_t now_us, bool bus_healthy, bool tx_idle);
void oamr_bms_poll_sent(oamr_bms_poll_t *poll, uint64_t now_us);
void oamr_bms_poll_restart(oamr_bms_poll_t *poll);

#ifdef __cplusplus
}
#endif

#endif /* OAMR_BMS_DALY_H */

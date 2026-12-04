/* SPDX-License-Identifier: MIT */
#include "app_drive_can.h"
#include "fdcan_adapter.h"
#include "main.h"
#include "test_harness.h"

#include <stdio.h>
#include <string.h>

FDCAN_GlobalTypeDef fake_fdcan1;
FDCAN_HandleTypeDef hfdcan1 = {.Instance = FDCAN1};

enum event { ADMITTED, REJECTED, ACCEPTED, CANCEL_REQUEST, CANCELLED, BUS_COMPLETED };
static enum event events[32];
static unsigned event_count;
static oamr_can_frame_t hardware_frame;
static oamr_can_frame_t bus_frames[8];
static unsigned bus_count;
static bool fifo_blocked;
static bool off;

static void event_add(enum event event)
{
    events[event_count++] = event;
}

static void reset(void)
{
    fake_fdcan1.TXBRP = 0u;
    event_count = 0u;
    bus_count = 0u;
    fifo_blocked = false;
    off = false;
    app_drive_can_init();
}

oamr_status_t fdcan_adapter_send_drive_frame(const oamr_can_frame_t *frame)
{
    if (fifo_blocked || fake_fdcan1.TXBRP != 0u) {
        event_add(REJECTED);
        return OAMR_STATUS_OVERFLOW;
    }
    event_add(ACCEPTED);
    hardware_frame = *frame;
    fake_fdcan1.TXBRP = 1u;
    return OAMR_STATUS_OK;
}

uint32_t fdcan_adapter_drive_tx_free(void)
{
    return fifo_blocked || fake_fdcan1.TXBRP != 0u ? 0u : 1u;
}

uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *handle)
{
    (void)handle;
    return 1u;
}

HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *handle, uint32_t mask)
{
    (void)handle;
    if (mask != 1u || fake_fdcan1.TXBRP != 1u) {
        return HAL_ERROR;
    }
    event_add(CANCEL_REQUEST);
    return HAL_OK;
}

bool fdcan_adapter_diagnostics(fdcan_adapter_bus_t bus, fdcan_adapter_diagnostics_t *out)
{
    if (bus != FDCAN_ADAPTER_FDCAN1) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->bus_off = off;
    return true;
}

oamr_status_t fdcan_adapter_receive(fdcan_adapter_bus_t bus, oamr_can_frame_t *frame)
{
    (void)bus;
    (void)frame;
    return OAMR_STATUS_INVALID;
}

static void complete(bool cancelled)
{
    fake_fdcan1.TXBRP = 0u;
    if (cancelled) {
        event_add(CANCELLED);
        return;
    }
    event_add(BUS_COMPLETED);
    bus_frames[bus_count++] = hardware_frame;
}

static bool offer_target(uint8_t velocity, uint64_t time_us)
{
    oamr_co_frame_t f = {.id = 0x301u, .dlc = 8u, .data = {velocity}};
    if (!app_drive_can_send(&time_us, &f)) {
        return false;
    }
    event_add(ADMITTED);
    return true;
}

static void superseded_and_expired_targets(void)
{
    reset();
    fifo_blocked = true;
    CHECK(offer_target(20u, 1000u));
    app_drive_can_flush(1000u, true);
    CHECK(offer_target(30u, 2000u));
    fifo_blocked = false;
    app_drive_can_flush(2000u, true);
    complete(false);
    CHECK(bus_count == 1u && bus_frames[0].data[0] == 30u);
    CHECK(event_count == 5u && events[0] == ADMITTED && events[1] == REJECTED &&
          events[2] == ADMITTED && events[3] == ACCEPTED && events[4] == BUS_COMPLETED);
    CHECK(offer_target(40u, 3000u));
    app_drive_can_flush(23000u, true);
    complete(false);
    CHECK(bus_count == 2u && bus_frames[1].data[0] == 0u);
}

static void permit_withdrawal_and_completion_race(void)
{
    reset();
    CHECK(offer_target(20u, 1000u));
    app_drive_can_flush(1000u, true);
    app_drive_can_flush(2000u, false);
    CHECK(event_count == 4u && events[2] == CANCEL_REQUEST && events[3] == REJECTED);
    complete(false); /* completion wins the cancellation race */
    app_drive_can_flush(3000u, false);
    complete(false);
    CHECK(bus_count == 2u && bus_frames[0].data[0] == 20u && bus_frames[1].data[0] == 0u);
    app_drive_can_flush(4000u, true);
    CHECK(fake_fdcan1.TXBRP == 0u);
}

static void bus_off_and_recovery_prioritize_zero(void)
{
    reset();
    CHECK(offer_target(20u, 1000u));
    app_drive_can_flush(1000u, true);
    off = true;
    app_drive_can_new_session();
    app_drive_can_flush(2000u, false);
    CHECK(event_count == 3u && events[2] == CANCEL_REQUEST);
    complete(true);
    app_drive_can_flush(3000u, true);
    CHECK(fake_fdcan1.TXBRP == 0u && bus_count == 0u);
    off = false;
    oamr_co_frame_t sdo = {.id = 0x601u, .dlc = 8u};
    CHECK(!app_drive_can_send(NULL, &sdo));
    app_drive_can_flush(4000u, true);
    complete(false);
    CHECK(bus_count == 1u && bus_frames[0].id == 0x301u && bus_frames[0].data[0] == 0u);
    CHECK(app_drive_can_send(NULL, &sdo));
}

int main(void)
{
    puts("Simulated bus order");
    RUN(superseded_and_expired_targets);
    RUN(permit_withdrawal_and_completion_race);
    RUN(bus_off_and_recovery_prioritize_zero);
    return TEST_END();
}

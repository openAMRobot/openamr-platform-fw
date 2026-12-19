/* SPDX-License-Identifier: MIT */
#include "fake_fdcan.h"

#include "board_clock.h"
#include "oamr/fdcan_rx.h"

#include <string.h>

#define MAX_TX 32u
#define RX_ELEMENTS 16u
#define ELEMENT_WORDS 4u
#define WIRE_LOG 64u

typedef struct {
    bool used;
    bool pending;
    bool in_flight;
    bool transmitted_flag;
    bool cancelled_flag;
    uint32_t id;
    uint8_t data[8];
} slot_t;

typedef struct {
    FDCAN_GlobalTypeDef regs;
    uint32_t depth;
    slot_t slot[MAX_TX];
    uint32_t get;
    uint32_t put;
    uint32_t latest;
    uint32_t wire_id[WIRE_LOG];
    uint8_t wire_data[WIRE_LOG][8];
    unsigned n_wire;
    uint32_t rx_ram[RX_ELEMENTS * ELEMENT_WORDS];
    uint32_t rx_fill;
    uint32_t rx_get;
    uint32_t rx_put;
    uint32_t rx_mode;
    unsigned rx_lost;
    bool isr_pending;
    bool fail_start;
} ctl_t;

static ctl_t ctl[2];
FDCAN_HandleTypeDef hfdcan1;
FDCAN_HandleTypeDef hfdcan2;
uint64_t fake_vt;
fake_calls_t fake_calls[2];

static fake_hook_t clock_hook;
static uint32_t primask;

static int index_of(const FDCAN_HandleTypeDef *h)
{
    return (h == &hfdcan1) ? 0 : 1;
}

static FDCAN_HandleTypeDef *handle_of(int c)
{
    return (c == 0) ? &hfdcan1 : &hfdcan2;
}

static void sync(ctl_t *c)
{
    uint32_t i;
    uint32_t brp = 0u;
    uint32_t bto = 0u;
    uint32_t bcf = 0u;

    for (i = 0u; i < c->depth; ++i) {
        brp |= c->slot[i].pending ? (UINT32_C(1) << i) : 0u;
        bto |= c->slot[i].transmitted_flag ? (UINT32_C(1) << i) : 0u;
        bcf |= c->slot[i].cancelled_flag ? (UINT32_C(1) << i) : 0u;
    }
    c->regs.TXBRP = brp;
    c->regs.TXBTO = bto;
    c->regs.TXBCF = bcf;
    c->regs.RXF0C = (RX_ELEMENTS << FDCAN_RXF0C_F0S_Pos) | ((c->rx_mode == FDCAN_RX_FIFO_OVERWRITE) ? FDCAN_RXF0C_F0OM : 0u);
    c->regs.RXF0S = (c->rx_fill & FDCAN_RXF0S_F0FL) | (c->rx_get << FDCAN_RXF0S_F0GI_Pos) | ((c->rx_fill == RX_ELEMENTS) ? FDCAN_RXF0S_F0F : 0u);
}

static void reclaim(ctl_t *c)
{
    while (c->slot[c->get].used && !c->slot[c->get].pending) {
        c->slot[c->get].used = false;
        c->get = (c->get + 1u) % c->depth;
    }
}

void fake_reset(uint32_t tx_depth1, uint64_t start_us)
{
    int i;

    (void)memset(ctl, 0, sizeof(ctl));
    (void)memset(fake_calls, 0, sizeof(fake_calls));
    hfdcan1.Instance = &ctl[0].regs;
    hfdcan2.Instance = &ctl[1].regs;
    for (i = 0; i < 2; ++i) {
        FDCAN_HandleTypeDef *h = handle_of(i);

        ctl[i].depth = (i == 0) ? tx_depth1 : 8u;
        ctl[i].rx_mode = FDCAN_RX_FIFO_BLOCKING;
        h->Init.RxFifo0ElmtSize = ELEMENT_WORDS;
        h->Init.RxFifo0ElmtsNbr = RX_ELEMENTS;
        h->Init.TxFifoQueueElmtsNbr = ctl[i].depth;
        h->msgRam.RxFIFO0SA = (uintptr_t)ctl[i].rx_ram;
        sync(&ctl[i]);
    }
    fake_vt = start_us;
    clock_hook = NULL;
    primask = 0u;
}

void fake_clock_hook(fake_hook_t hook)
{
    clock_hook = hook;
}

oamr_tick_status_t board_clock_now_us(uint64_t *now_us)
{
    fake_hook_t h = clock_hook;

    *now_us = fake_vt;
    if (h != NULL) {
        clock_hook = NULL;
        h();
    }
    return OAMR_TICK_OK;
}

uint32_t __get_PRIMASK(void)
{
    return primask;
}

void __disable_irq(void)
{
    primask = 1u;
}

void __set_PRIMASK(uint32_t value)
{
    primask = value;
    if (value == 0u) {
        int i;

        for (i = 0; i < 2; ++i) {
            if (ctl[i].isr_pending) {
                ctl[i].isr_pending = false;
                HAL_FDCAN_RxFifo0Callback(handle_of(i), FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
            }
        }
    }
}

/* ---- HAL ----------------------------------------------------------------------------------------------------------------------------------- */

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan, const FDCAN_FilterTypeDef *filter)
{
    (void)filter;
    fake_calls[index_of(hfdcan)].config_filter++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan, uint32_t a, uint32_t b, uint32_t c, uint32_t d)
{
    (void)a;
    (void)b;
    (void)c;
    (void)d;
    fake_calls[index_of(hfdcan)].config_global++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t its, uint32_t buffers)
{
    (void)its;
    (void)buffers;
    fake_calls[index_of(hfdcan)].activate_notification++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan)
{
    const int i = index_of(hfdcan);

    fake_calls[i].start++;
    return ctl[i].fail_start ? HAL_ERROR : HAL_OK;
}

void fake_fail_start(int c, bool fail)
{
    ctl[c].fail_start = fail;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *header, const uint8_t *data)
{
    ctl_t *c = &ctl[index_of(hfdcan)];
    slot_t *s;

    reclaim(c);
    s = &c->slot[c->put];
    if (s->used) {
        return HAL_ERROR;
    }
    s->used = true;
    s->pending = true;
    s->in_flight = false;
    s->transmitted_flag = false; /* a new request for the buffer clears its TXBTO and TXBCF bits */
    s->cancelled_flag = false;
    s->id = header->Identifier;
    (void)memcpy(s->data, data, 8u);
    c->latest = UINT32_C(1) << c->put;
    c->put = (c->put + 1u) % c->depth;
    sync(c);
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *hfdcan)
{
    return ctl[index_of(hfdcan)].latest;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *hfdcan)
{
    ctl_t *c = &ctl[index_of(hfdcan)];
    uint32_t i;
    uint32_t n = 0u;

    reclaim(c);
    for (i = 0u; i < c->depth; ++i) {
        n += c->slot[i].used ? 0u : 1u;
    }
    sync(c);
    return n;
}

HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *hfdcan, uint32_t mask)
{
    ctl_t *c = &ctl[index_of(hfdcan)];
    uint32_t i;

    for (i = 0u; i < c->depth; ++i) {
        if ((mask & (UINT32_C(1) << i)) != 0u && c->slot[i].used && c->slot[i].pending && !c->slot[i].in_flight) {
            c->slot[i].pending = false;
            c->slot[i].cancelled_flag = true;
        }
    }
    sync(c);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *hfdcan, FDCAN_ProtocolStatusTypeDef *status)
{
    (void)hfdcan;
    status->BusOff = 0u;
    status->ErrorPassive = 0u;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *hfdcan, FDCAN_ErrorCountersTypeDef *counters)
{
    (void)hfdcan;
    counters->TxErrorCnt = 0u;
    counters->RxErrorCnt = 0u;
    return HAL_OK;
}

/* ---- the bus ------------------------------------------------------------------------------------------------------------------------------- */

bool fake_bus_start(int ci)
{
    ctl_t *c = &ctl[ci];
    uint32_t i;

    reclaim(c);
    for (i = 0u; i < c->depth; ++i) {
        slot_t *s = &c->slot[(c->get + i) % c->depth];

        if (s->used && s->in_flight) {
            return false;
        }
        if (s->used && s->pending) {
            s->in_flight = true;
            return true;
        }
    }
    return false;
}

void fake_bus_finish(int ci)
{
    ctl_t *c = &ctl[ci];
    uint32_t i;

    for (i = 0u; i < c->depth; ++i) {
        slot_t *s = &c->slot[i];

        if (s->used && s->in_flight) {
            s->in_flight = false;
            s->pending = false;
            s->transmitted_flag = true;
            if (c->n_wire < WIRE_LOG) {
                c->wire_id[c->n_wire] = s->id;
                (void)memcpy(c->wire_data[c->n_wire], s->data, 8u);
                c->n_wire++;
            }
            sync(c);
            return;
        }
    }
}

unsigned fake_wire_count(int ci)
{
    return ctl[ci].n_wire;
}

uint32_t fake_wire_id(int ci, unsigned n)
{
    return ctl[ci].wire_id[n];
}

const uint8_t *fake_wire_data(int ci, unsigned n)
{
    return ctl[ci].wire_data[n];
}

/* ---- the receive FIFO ---------------------------------------------------------------------------------------------------------------------- */

void fake_rx_arrive(int ci, uint32_t id, const uint8_t data[8], uint8_t dlc, bool raise)
{
    ctl_t *c = &ctl[ci];

    if (c->rx_fill >= RX_ELEMENTS) {
        c->rx_lost++; /* blocking mode: the frame that finds the FIFO full is lost */
    } else {
        uint32_t *e = &c->rx_ram[c->rx_put * ELEMENT_WORDS];

        e[0] = (id & UINT32_C(0x7FF)) << 18;
        e[1] = ((uint32_t)dlc) << 16;
        e[2] = (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
        e[3] = (uint32_t)data[4] | ((uint32_t)data[5] << 8) | ((uint32_t)data[6] << 16) | ((uint32_t)data[7] << 24);
        c->rx_put = (c->rx_put + 1u) % RX_ELEMENTS;
        c->rx_fill++;
        sync(c);
    }
    if (raise) {
        if (primask != 0u) {
            c->isr_pending = true;
        } else {
            HAL_FDCAN_RxFifo0Callback(handle_of(ci), FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
        }
    }
}

void fake_isr(int ci)
{
    HAL_FDCAN_RxFifo0Callback(handle_of(ci), FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}

unsigned fake_rx_fill(int ci)
{
    return ctl[ci].rx_fill;
}

unsigned fake_rx_lost(int ci)
{
    return ctl[ci].rx_lost;
}

void fake_set_rx_fifo_mode(int ci, uint32_t mode)
{
    ctl[ci].rx_mode = mode;
    sync(&ctl[ci]);
}

/* The decoder is the real one; the model takes the element off the FIFO at the moment it has been read (the firmware acknowledges it by writing RXF0A right after). */
oamr_fdcan_rx_status_t oamr_fdcan_rx_decode_modelled(const volatile uint32_t *element, uint32_t element_words, oamr_fdcan_rx_frame_t *out)
{
    const oamr_fdcan_rx_status_t status = oamr_fdcan_rx_decode(element, element_words, out);
    int i;

    for (i = 0; i < 2; ++i) {
        ctl_t *c = &ctl[i];

        if ((const volatile uint32_t *)element >= c->rx_ram && (const volatile uint32_t *)element < c->rx_ram + (RX_ELEMENTS * ELEMENT_WORDS)) {
            if (c->rx_fill > 0u) {
                c->rx_fill--;
                c->rx_get = (c->rx_get + 1u) % RX_ELEMENTS;
                sync(c);
            }
        }
    }
    return status;
}

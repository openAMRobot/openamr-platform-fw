#ifndef FDCAN_ADAPTER_H
#define FDCAN_ADAPTER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "oamr/can_frame.h"
#include "oamr/status.h"
#include "main.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FDCAN_ADAPTER_RX_QUEUE_CAPACITY 8U
/* Frames taken from the hardware RX FIFO per interrupt: the whole 16-element
 * FIFO0 of every bus (main.c RxFifo0ElmtsNbr), so no frame waits in hardware
 * for the next interrupt. Bounded: at most this many HAL reads per call. */
#define FDCAN_ADAPTER_POLL_LIMIT 16U
/* OAMR_LIFT_NODE_NMT_START: send the bounded CiA 301 NMT "start remote node"
 * 0x000 [01 10] to the CTL-017 lift node (node 0x10 only) after its boot-up or
 * PRE-OPERATIONAL heartbeat, and route exactly that frame on FDCAN3.
 * Default ON in development images (OAMR_ZLAC_DEVELOPMENT_CALIBRATION), OFF
 * otherwise; override with -DOAMR_LIFT_NODE_NMT_START=0 or =1.
 * TODO(Evans): decide whether the base is the lift node's NMT master. */
#ifndef OAMR_LIFT_NODE_NMT_START
#if defined(OAMR_ZLAC_DEVELOPMENT_CALIBRATION)
#define OAMR_LIFT_NODE_NMT_START 1
#else
#define OAMR_LIFT_NODE_NMT_START 0
#endif
#endif
/* FDCAN kernel clock (.ioc RCC.FDCANFreq_Value, PLL source) and the RX
 * timestamp counter prescaler: one counter unit is 16 nominal bit times
 * (32 us at 500 kbit/s, 64 us at 250 kbit/s; the 16-bit counter wraps after
 * 2.1 s and 4.2 s). Frame capture time = interrupt time minus the counter
 * difference between the frame's RX timestamp and the counter value read in
 * the interrupt. */
#define FDCAN_ADAPTER_KERNEL_CLOCK_HZ UINT32_C(48000000)
#define FDCAN_ADAPTER_TIMESTAMP_BITS_PER_UNIT 16U

#define FDCAN_ADAPTER_DALY_RX_ID UINT32_C(0x18104001)
#define FDCAN_ADAPTER_DALY_TX_ID UINT32_C(0x18100140)
#define FDCAN_ADAPTER_DRIVE_FILTER_ID UINT32_C(0x001)
#define FDCAN_ADAPTER_DRIVE_FILTER_MASK UINT32_C(0x07F)
#define FDCAN_ADAPTER_DALY_DLC 8U

typedef enum
{
  FDCAN_ADAPTER_FDCAN1 = 0,
  FDCAN_ADAPTER_FDCAN2,
  FDCAN_ADAPTER_FDCAN3,
  FDCAN_ADAPTER_BUS_COUNT
} fdcan_adapter_bus_t;

typedef struct
{
  uint32_t start_errors;
  uint32_t rx_events;
  uint32_t rx_frames;
  uint32_t rx_queue_overflows;
  uint32_t rx_fifo_overflows;
  uint32_t rx_malformed_frames;
  uint32_t rx_hal_errors;
  uint32_t error_events;
  uint32_t warning_events;
  uint32_t passive_events;
  uint32_t bus_off_events;
  uint32_t tx_submitted;
  uint32_t tx_complete;
  uint32_t tx_aborted;
  uint32_t tx_rejected;
  uint32_t tx_hal_errors;
  uint32_t last_hal_error;
  uint32_t last_protocol_error;
  uint32_t tx_error_count;
  uint32_t rx_error_count;
  bool started;
  bool warning;
  bool passive;
  bool bus_off;
} fdcan_adapter_diagnostics_t;

/* Call only after all three generated MX_FDCAN*_Init functions have run.
 *
 * FDCAN1 (ZLAC8015D, Option A) accepts the standard COB-IDs of CANopen node 1
 * only: mask filter ID 0x001, mask 0x07F, i.e. function code + node 1 (EMCY
 * 081h, TPDO 181h..481h, SDO 581h, heartbeat 701h and the other node-1 codes).
 * This is the proposed production filter for #65, firmware owner to approve.
 * FDCAN1 transmits only through fdcan_adapter_send_drive_frame().
 * FDCAN3 keeps its broad 0x000..0x7FF standard receive filter. It has a
 * separate TX path restricted to CTL-017 RPDO2; extended frames are rejected.
 * FDCAN2 accepts only the specified extended Daly response ID. All queues are
 * statically owned by this adapter; there is no dynamic allocation.
 *
 * This initialization starts CAN reception only. It does not queue a request,
 * enable an actuator, or change motor/lift/safety state. Failure to start one
 * bus is recorded and does not prevent independent initialization of the others.
 */
bool fdcan_adapter_init(void);

/* Snapshot hardware error counters/status in foreground context. Recovery is
 * deliberately not automatic: the approved backoff and TX-state policy belong
 * to a separate integration step. now_ms is reserved for that step. */
void fdcan_adapter_poll(uint64_t now_ms);

/* Pop one copied Classical CAN frame in application context. The queue holds
 * raw frames only; no Daly/CANopen decoding is performed here. timestamp_us
 * is the capture time on the bus (FDCAN RX timestamp) in the app_monotonic_us
 * base, not the time the interrupt or the application handled the frame. */
oamr_status_t fdcan_adapter_receive(fdcan_adapter_bus_t bus,
                                    oamr_can_frame_t *frame);

/* FDCAN2-only, nonblocking request submission. The supplied eight bytes are
 * copied into TX message RAM unchanged; this API performs no payload scheduling
 * or interpretation. Success means queued by HAL, not acknowledged on the bus.
 */
oamr_status_t fdcan_adapter_send_daly_request(const uint8_t data[FDCAN_ADAPTER_DALY_DLC]);

/* FDCAN1 drive-bus submission of one Classical CAN standard data frame.
 * Refused (INVALID, tx_rejected counted) unless the bus is started in normal
 * mode with a TX FIFO and the recovery state allows normal TX (not bus-off,
 * not in a recovery attempt). OVERFLOW when the hardware FIFO is full.
 * Success means queued by HAL; tx_complete / tx_aborted count the outcome. */
oamr_status_t fdcan_adapter_send_drive_frame(const oamr_can_frame_t *frame);

/* FDCAN3 accepts only a classical standard CTL-017 RPDO2 frame (0x310,
 * three bytes). HAL admission and TX outcome never confirm device state. */
oamr_status_t fdcan_adapter_send_aux_frame(const oamr_can_frame_t *frame);

/* Free FDCAN1 TX FIFO slots, 0 while not started, bus-off or not in normal
 * mode with a TX FIFO. */
uint32_t fdcan_adapter_drive_tx_free(void);

bool fdcan_adapter_diagnostics(fdcan_adapter_bus_t bus,
                               fdcan_adapter_diagnostics_t *diagnostics);

/* HAL weak-callback dispatch. Only HAL_FDCAN_IRQHandler should call these from
 * interrupt context; they copy frames/update counters and never decode data. */
void fdcan_adapter_rx_fifo0(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts);
void fdcan_adapter_tx_complete(FDCAN_HandleTypeDef *hfdcan, uint32_t buffer_indexes);
void fdcan_adapter_tx_aborted(FDCAN_HandleTypeDef *hfdcan, uint32_t buffer_indexes);
void fdcan_adapter_error(FDCAN_HandleTypeDef *hfdcan);
void fdcan_adapter_error_status(FDCAN_HandleTypeDef *hfdcan, uint32_t interrupts);

#ifdef __cplusplus
}
#endif

#endif /* FDCAN_ADAPTER_H */

/* SPDX-License-Identifier: MIT */
#ifndef OAMR_HOST_STUB_STM32H7XX_HAL_H
#define OAMR_HOST_STUB_STM32H7XX_HAL_H

/* Host stand-in for the part of the vendor HAL and CMSIS that board_can.c, board_can2.c and board_fdcan_rx.c use. The registers are plain words; the controller behind them is the model in
 * fake_fdcan.c. Only what those files touch is declared. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;

#define FDCAN_RXF0C_F0S_Pos 16U
#define FDCAN_RXF0C_F0S (0x7FUL << FDCAN_RXF0C_F0S_Pos)
#define FDCAN_RXF0C_F0OM_Pos 31U
#define FDCAN_RXF0C_F0OM (0x1UL << FDCAN_RXF0C_F0OM_Pos)
#define FDCAN_RXF0S_F0FL 0x0000007FUL
#define FDCAN_RXF0S_F0GI_Pos 8U
#define FDCAN_RXF0S_F0GI (0x3FUL << FDCAN_RXF0S_F0GI_Pos)
#define FDCAN_RXF0S_F0F_Pos 24U
#define FDCAN_RXF0S_F0F (0x1UL << FDCAN_RXF0S_F0F_Pos)

#define FDCAN_RX_FIFO_BLOCKING 0x00000000U
#define FDCAN_RX_FIFO_OVERWRITE 0x00000001U

#define FDCAN_STANDARD_ID 0x00000000U
#define FDCAN_EXTENDED_ID 0x40000000U
#define FDCAN_FILTER_MASK 0x00000002U
#define FDCAN_FILTER_TO_RXFIFO0 0x00000001U
#define FDCAN_REJECT 0x00000001U
#define FDCAN_REJECT_REMOTE 0x00000001U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE 0x00000001U
#define FDCAN_DATA_FRAME 0x00000000U
#define FDCAN_ESI_ACTIVE 0x00000000U
#define FDCAN_BRS_OFF 0x00000000U
#define FDCAN_CLASSIC_CAN 0x00000000U
#define FDCAN_NO_TX_EVENTS 0x00000000U
#define FDCAN_STORE_TX_EVENTS 0x00800000U

typedef struct {
    volatile uint32_t TXBRP;
    volatile uint32_t TXBTO;
    volatile uint32_t TXBCF;
    volatile uint32_t RXF0C;
    volatile uint32_t RXF0S;
    volatile uint32_t RXF0A;
} FDCAN_GlobalTypeDef;

typedef struct {
    uint32_t RxFifo0ElmtSize;
    uint32_t RxFifo0ElmtsNbr;
    uint32_t TxFifoQueueElmtsNbr;
} FDCAN_InitTypeDef;

typedef struct {
    uintptr_t RxFIFO0SA;
} FDCAN_MsgRamAddressTypeDef;

typedef struct {
    FDCAN_GlobalTypeDef *Instance;
    FDCAN_InitTypeDef Init;
    FDCAN_MsgRamAddressTypeDef msgRam;
} FDCAN_HandleTypeDef;

typedef struct {
    uint32_t IdType;
    uint32_t FilterIndex;
    uint32_t FilterType;
    uint32_t FilterConfig;
    uint32_t FilterID1;
    uint32_t FilterID2;
} FDCAN_FilterTypeDef;

typedef struct {
    uint32_t Identifier;
    uint32_t IdType;
    uint32_t TxFrameType;
    uint32_t DataLength;
    uint32_t ErrorStateIndicator;
    uint32_t BitRateSwitch;
    uint32_t FDFormat;
    uint32_t TxEventFifoControl;
    uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct {
    uint32_t BusOff;
    uint32_t ErrorPassive;
} FDCAN_ProtocolStatusTypeDef;

typedef struct {
    uint32_t TxErrorCnt;
    uint32_t RxErrorCnt;
} FDCAN_ErrorCountersTypeDef;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan, const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan, uint32_t a, uint32_t b, uint32_t c, uint32_t d);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t its, uint32_t buffers);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan, const FDCAN_TxHeaderTypeDef *header, const uint8_t *data);
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *hfdcan);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *hfdcan, uint32_t buffer_index);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *hfdcan, FDCAN_ProtocolStatusTypeDef *status);
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *hfdcan, FDCAN_ErrorCountersTypeDef *counters);

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

/* CMSIS: the interrupt mask is a variable of the model; the barrier does nothing on the host. */
uint32_t __get_PRIMASK(void);
void __set_PRIMASK(uint32_t primask);
void __disable_irq(void);
#define __DMB() ((void)0)

#endif

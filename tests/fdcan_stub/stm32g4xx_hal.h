#ifndef FDCAN_TEST_HAL_H
#define FDCAN_TEST_HAL_H

/* 仅供 FDCAN 本机测试使用的 HAL 替身，不进入目标固件构建。 */
#include <stdint.h>
typedef int HAL_StatusTypeDef;
#define HAL_OK 0
#define HAL_ERROR 1
#define ENABLE 1U
#define DISABLE 0U
typedef enum { FDCAN1_IT0_IRQn, FDCAN1_IT1_IRQn } IRQn_Type;
typedef struct { volatile uint32_t IR, IE, PSR; } FDCAN_GlobalTypeDef;
extern FDCAN_GlobalTypeDef fdcan_test_registers;
#define FDCAN1 (&fdcan_test_registers)
#define RCC_PERIPHCLK_FDCAN 1U
#define FDCAN_PSR_BO 1U
#define FDCAN_CLOCK_DIV1 0U
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_FRAME_FD_NO_BRS 1U
#define FDCAN_FRAME_FD_BRS 2U
#define FDCAN_MODE_NORMAL 0U
#define FDCAN_TX_FIFO_OPERATION 0U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_EXTENDED_ID 1U
#define FDCAN_FILTER_MASK 2U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_FILTER_TO_RXFIFO1 2U
#define FDCAN_REJECT 2U
#define FDCAN_REJECT_REMOTE 1U
#define FDCAN_INTERRUPT_LINE0 0U
#define FDCAN_INTERRUPT_LINE1 1U
#define FDCAN_IT_GROUP_RX_FIFO0 1U
#define FDCAN_IT_GROUP_RX_FIFO1 2U
#define FDCAN_IT_GROUP_BIT_LINE_ERROR 4U
#define FDCAN_IT_GROUP_PROTOCOL_ERROR 8U
#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE (1U<<0)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST (1U<<1)
#define FDCAN_IT_RX_FIFO1_NEW_MESSAGE (1U<<2)
#define FDCAN_IT_RX_FIFO1_MESSAGE_LOST (1U<<3)
#define FDCAN_IT_BUS_OFF (1U<<4)
#define FDCAN_IT_ERROR_PASSIVE (1U<<5)
#define FDCAN_IT_ERROR_WARNING (1U<<6)
#define FDCAN_RX_FIFO0 0U
#define FDCAN_RX_FIFO1 1U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_REMOTE_FRAME 1U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_BRS_ON 1U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_FD_CAN 1U
#define FDCAN_NO_TX_EVENTS 0U

typedef struct {
    uint32_t ClockDivider, FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
    uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
    uint32_t DataPrescaler, DataSyncJumpWidth, DataTimeSeg1, DataTimeSeg2;
    uint32_t StdFiltersNbr, ExtFiltersNbr, TxFifoQueueMode;
} FDCAN_InitTypeDef;
typedef struct { FDCAN_GlobalTypeDef *Instance; FDCAN_InitTypeDef Init; } FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, DataLength, BitRateSwitch, FDFormat; } FDCAN_RxHeaderTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;

uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint32_t peripheral);
HAL_StatusTypeDef HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle,const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle,uint32_t std,uint32_t ext,uint32_t rstd,uint32_t rext);
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *handle,uint32_t groups,uint32_t line);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle,uint32_t events,uint32_t buffers);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *handle,uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle,uint32_t fifo,FDCAN_RxHeaderTypeDef *header,uint8_t *data);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *handle);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,const FDCAN_TxHeaderTypeDef *header,const uint8_t *data);
void HAL_NVIC_SetPriority(IRQn_Type irq,uint32_t priority,uint32_t subpriority);
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq);
void HAL_NVIC_SetPendingIRQ(IRQn_Type irq);
void HAL_NVIC_EnableIRQ(IRQn_Type irq);
void HAL_NVIC_DisableIRQ(IRQn_Type irq);
void fdcan_test_clear_flags(uint32_t flags);
#define __HAL_FDCAN_CLEAR_FLAG(handle,flags) ((void)(handle),fdcan_test_clear_flags(flags))
#endif

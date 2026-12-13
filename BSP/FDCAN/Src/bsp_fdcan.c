#include "bsp_fdcan.h"
#include "bsp_system.h"
#include "stm32g4xx_hal.h"
#include <string.h>

extern FDCAN_HandleTypeDef hfdcan1;
#define RX_RING_SIZE 32U
#define IRQ_RX_BUDGET 3U
#define MAX_FILTERS 36U
static bsp_can_frame_t rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_head, rx_tail, rx_count;
static volatile bsp_fdcan_diagnostics_t diagnostics;
static bsp_fdcan_notify_t notify_callback;
static void *notify_user;
static bsp_fdcan_priority_rx_t priority_callback;
static void *priority_user;
static volatile bool priority_notify_pending;
/* 两个中断分别写各自计数，避免高优先级抢占低优先级的读改写操作。 */
static volatile uint32_t priority_rx_lost, priority_rx_rejected;
static bool initialized, started, fd_allowed, brs_allowed;
static bsp_fdcan_filter_t filters[MAX_FILTERS];
static const uint8_t dlc_lengths[16]={0,1,2,3,4,5,6,7,8,12,16,20,24,32,48,64};

static void notify(void) { if (notify_callback!=NULL) notify_callback(notify_user); }

static bool valid_id(uint32_t id,bool extended)
{
    return id<=(extended ? 0x1FFFFFFFU : 0x7FFU);
}

static int length_to_dlc(uint8_t length)
{
    for (int i=0;i<16;++i) if (dlc_lengths[i]==length) return i;
    return -1;
}

jm_status_t BSP_FDCAN_Init(const bsp_fdcan_config_t *config,bsp_fdcan_notify_t callback,void *user)
{
    if (config==NULL || config->filter_count>MAX_FILTERS ||
        (config->filter_count!=0U && config->filters==NULL) ||
        (config->allow_brs && !config->allow_fd)) return JM_INVALID_ARGUMENT;
    if (started) return JM_BUSY;
    /* 当前板级适配器明确支持 170 MHz 内核时钟、500 k 仲裁及可选 2 M 数据段。 */
    if (config->nominal_bitrate!=500000U ||
        (config->allow_fd && config->data_bitrate!=2000000U) ||
        HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN)!=170000000U) return JM_UNSUPPORTED;
    unsigned standard=0U,extended=0U;
    for (size_t i=0;i<config->filter_count;++i) {
        const bsp_fdcan_filter_t *f=&config->filters[i];
        if (!valid_id(f->id,f->extended_id) || !valid_id(f->mask,f->extended_id) ||
            (unsigned)f->fifo>BSP_FDCAN_FIFO1 ||
            (f->fifo==BSP_FDCAN_FIFO1 && config->priority_rx==NULL)) return JM_INVALID_ARGUMENT;
        if (f->extended_id) ++extended; else ++standard;
    }
    if (standard>28U || extended>8U) return JM_UNSUPPORTED;
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn); HAL_NVIC_DisableIRQ(FDCAN1_IT1_IRQn);
    initialized=false;
    if (HAL_FDCAN_DeInit(&hfdcan1)!=HAL_OK) return JM_IO_ERROR;
    hfdcan1.Instance=FDCAN1;
    hfdcan1.Init.ClockDivider=FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat=config->allow_fd ?
        (config->allow_brs ? FDCAN_FRAME_FD_BRS : FDCAN_FRAME_FD_NO_BRS) : FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode=FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission=ENABLE;
    hfdcan1.Init.TransmitPause=DISABLE;
    hfdcan1.Init.ProtocolException=DISABLE;
    hfdcan1.Init.NominalPrescaler=10U; hfdcan1.Init.NominalSyncJumpWidth=4U;
    hfdcan1.Init.NominalTimeSeg1=27U; hfdcan1.Init.NominalTimeSeg2=6U;
    hfdcan1.Init.DataPrescaler=5U; hfdcan1.Init.DataSyncJumpWidth=3U;
    hfdcan1.Init.DataTimeSeg1=13U; hfdcan1.Init.DataTimeSeg2=3U;
    hfdcan1.Init.StdFiltersNbr=standard; hfdcan1.Init.ExtFiltersNbr=extended;
    hfdcan1.Init.TxFifoQueueMode=FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan1)!=HAL_OK) return JM_IO_ERROR;
    standard=0U; extended=0U;
    for (size_t i=0;i<config->filter_count;++i) {
        filters[i]=config->filters[i];
        FDCAN_FilterTypeDef filter={0};
        filter.IdType=filters[i].extended_id ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
        filter.FilterIndex=filters[i].extended_id ? extended++ : standard++;
        filter.FilterType=FDCAN_FILTER_MASK;
        filter.FilterConfig=filters[i].fifo==BSP_FDCAN_FIFO1 ? FDCAN_FILTER_TO_RXFIFO1 : FDCAN_FILTER_TO_RXFIFO0;
        filter.FilterID1=filters[i].id; filter.FilterID2=filters[i].mask;
        if (HAL_FDCAN_ConfigFilter(&hfdcan1,&filter)!=HAL_OK) return JM_IO_ERROR;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,
            FDCAN_REJECT_REMOTE,FDCAN_REJECT_REMOTE)!=HAL_OK ||
        HAL_FDCAN_ConfigInterruptLines(&hfdcan1,FDCAN_IT_GROUP_RX_FIFO0|
            FDCAN_IT_GROUP_BIT_LINE_ERROR|FDCAN_IT_GROUP_PROTOCOL_ERROR,FDCAN_INTERRUPT_LINE0)!=HAL_OK ||
        HAL_FDCAN_ConfigInterruptLines(&hfdcan1,FDCAN_IT_GROUP_RX_FIFO1,FDCAN_INTERRUPT_LINE1)!=HAL_OK)
        return JM_IO_ERROR;
    rx_head=0U; rx_tail=0U; rx_count=0U;
    bsp_fdcan_diagnostics_t empty={0}; diagnostics=empty;
    notify_callback=callback; notify_user=user;
    priority_callback=config->priority_rx; priority_user=config->priority_user;
    priority_notify_pending=false; priority_rx_lost=0U; priority_rx_rejected=0U;
    fd_allowed=config->allow_fd; brs_allowed=config->allow_brs;
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn,6U,0U);
    HAL_NVIC_SetPriority(FDCAN1_IT1_IRQn,1U,0U);
    HAL_NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn); HAL_NVIC_ClearPendingIRQ(FDCAN1_IT1_IRQn);
    initialized=true;
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn); HAL_NVIC_EnableIRQ(FDCAN1_IT1_IRQn);
    return JM_OK;
}

jm_status_t BSP_FDCAN_Start(void)
{
    if (!initialized) return JM_NOT_READY;
    if (started) return JM_BUSY;
    if (HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE|
            FDCAN_IT_RX_FIFO0_MESSAGE_LOST|FDCAN_IT_RX_FIFO1_NEW_MESSAGE|
            FDCAN_IT_RX_FIFO1_MESSAGE_LOST|FDCAN_IT_BUS_OFF|FDCAN_IT_ERROR_PASSIVE|
            FDCAN_IT_ERROR_WARNING,0U)!=HAL_OK || HAL_FDCAN_Start(&hfdcan1)!=HAL_OK) return JM_IO_ERROR;
    started=true; return JM_OK;
}

jm_status_t BSP_FDCAN_TryReceive(bsp_can_frame_t *frame)
{
    if (frame==NULL) return JM_INVALID_ARGUMENT;
    if (!started) return JM_NOT_READY;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if (rx_count==0U) { BSP_CriticalExit(key); return JM_EMPTY; }
    *frame=rx_ring[rx_tail]; rx_tail=(rx_tail+1U)%RX_RING_SIZE; --rx_count;
    BSP_CriticalExit(key); return JM_OK;
}

jm_status_t BSP_FDCAN_TrySend(const bsp_can_frame_t *frame)
{
    if (frame==NULL || !valid_id(frame->id,frame->extended_id) ||
        (!frame->fd && frame->length>8U) || (frame->brs && !frame->fd)) return JM_INVALID_ARGUMENT;
    int dlc=length_to_dlc(frame->length);
    if (dlc<0) return JM_INVALID_ARGUMENT;
    if (!started) return JM_NOT_READY;
    if ((frame->fd && !fd_allowed) || (frame->brs && !brs_allowed)) return JM_UNSUPPORTED;
    if (diagnostics.bus_off || (FDCAN1->PSR&FDCAN_PSR_BO)!=0U) return JM_FAULT;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1)==0U) return JM_BUSY;
    FDCAN_TxHeaderTypeDef header={0};
    header.Identifier=frame->id; header.IdType=frame->extended_id ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    header.TxFrameType=FDCAN_DATA_FRAME; header.DataLength=(uint32_t)dlc;
    header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    header.BitRateSwitch=frame->brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    header.FDFormat=frame->fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1,&header,frame->data)!=HAL_OK) {
        bsp_irq_key_t key=BSP_CriticalEnter(); ++diagnostics.tx_errors; BSP_CriticalExit(key);
        return JM_IO_ERROR;
    }
    return JM_OK;
}

jm_status_t BSP_FDCAN_GetDiagnostics(bsp_fdcan_diagnostics_t *out)
{
    if (out==NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if ((FDCAN1->PSR&FDCAN_PSR_BO)!=0U) diagnostics.bus_off=true;
    *out=diagnostics;
    out->rx_hardware_lost+=priority_rx_lost;
    out->rejected_frames+=priority_rx_rejected;
    BSP_CriticalExit(key); return JM_OK;
}

static jm_status_t read_frame(uint32_t fifo,bsp_can_frame_t *frame)
{
    FDCAN_RxHeaderTypeDef header;
    if (HAL_FDCAN_GetRxMessage(&hfdcan1,fifo,&header,frame->data)!=HAL_OK) return JM_IO_ERROR;
    if (header.DataLength>15U || header.RxFrameType!=FDCAN_DATA_FRAME ||
        (header.FDFormat==FDCAN_FD_CAN && !fd_allowed) ||
        (header.BitRateSwitch==FDCAN_BRS_ON && !brs_allowed)) return JM_INVALID_ARGUMENT;
    frame->id=header.Identifier; frame->extended_id=header.IdType==FDCAN_EXTENDED_ID;
    frame->fd=header.FDFormat==FDCAN_FD_CAN; frame->brs=header.BitRateSwitch==FDCAN_BRS_ON;
    frame->length=dlc_lengths[header.DataLength]; frame->timestamp_us=BSP_TimeNowUs();
    if ((!frame->fd && frame->length>8U) || !valid_id(frame->id,frame->extended_id)) return JM_INVALID_ARGUMENT;
    return JM_OK;
}

void BSP_FDCAN_IRQHandler(void)
{
    if (!initialized) return;
    /* HAL 的共享入口不按当前 CPU 中断线筛选事件；这里仅清除 IT0 的事件。 */
    const uint32_t mask=FDCAN_IT_RX_FIFO0_NEW_MESSAGE|FDCAN_IT_RX_FIFO0_MESSAGE_LOST|
        FDCAN_IT_BUS_OFF|FDCAN_IT_ERROR_PASSIVE|FDCAN_IT_ERROR_WARNING;
    uint32_t events=FDCAN1->IR & FDCAN1->IE & mask;
    __HAL_FDCAN_CLEAR_FLAG(&hfdcan1,events);
    if ((events&FDCAN_IT_RX_FIFO0_MESSAGE_LOST)!=0U) ++diagnostics.rx_hardware_lost;
    if ((events&FDCAN_IT_BUS_OFF)!=0U && (FDCAN1->PSR&FDCAN_PSR_BO)!=0U) diagnostics.bus_off=true;
    bsp_irq_key_t key=BSP_CriticalEnter();
    bool priority_received=priority_notify_pending; priority_notify_pending=false;
    BSP_CriticalExit(key);
    bool received=false;
    for (unsigned i=0;i<IRQ_RX_BUDGET;++i) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO0)==0U) break;
        received=true;
        bsp_can_frame_t frame={0};
        jm_status_t result=read_frame(FDCAN_RX_FIFO0,&frame);
        if (result==JM_IO_ERROR) {
            ++diagnostics.rx_hardware_lost; break;
        }
        if (result!=JM_OK) {
            ++diagnostics.rejected_frames; continue;
        }
        if (rx_count==RX_RING_SIZE) { ++diagnostics.rx_ring_dropped; continue; }
        rx_ring[rx_head]=frame; rx_head=(rx_head+1U)%RX_RING_SIZE; ++rx_count;
    }
    if (received || priority_received || events!=0U) notify();
    /* 即使新消息标志已清除，也不能遗留预算之外的硬件 FIFO 数据。 */
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO0)!=0U) HAL_NVIC_SetPendingIRQ(FDCAN1_IT0_IRQn);
}

void BSP_FDCAN_PriorityIRQHandler(void)
{
    if (!initialized) return;
    const uint32_t mask=FDCAN_IT_RX_FIFO1_NEW_MESSAGE|FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
    uint32_t events=FDCAN1->IR & FDCAN1->IE & mask;
    __HAL_FDCAN_CLEAR_FLAG(&hfdcan1,events);
    if ((events&FDCAN_IT_RX_FIFO1_MESSAGE_LOST)!=0U) ++priority_rx_lost;
    bool received=false;
    for (unsigned i=0U;i<IRQ_RX_BUDGET;++i) {
        if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO1)==0U) break;
        bsp_can_frame_t frame={0};
        jm_status_t result=read_frame(FDCAN_RX_FIFO1,&frame);
        if (result==JM_IO_ERROR) { ++priority_rx_lost; received=true; break; }
        received=true;
        if (result!=JM_OK) { ++priority_rx_rejected; continue; }
        if (priority_callback!=NULL) priority_callback(&frame,priority_user);
    }
    if (received || events!=0U) {
        priority_notify_pending=true;
        /* 只挂起低优先级中断；严禁从当前高优先级上下文调用 RTOS 通知。 */
        HAL_NVIC_SetPendingIRQ(FDCAN1_IT0_IRQn);
    }
    if (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1,FDCAN_RX_FIFO1)!=0U)
        HAL_NVIC_SetPendingIRQ(FDCAN1_IT1_IRQn);
}

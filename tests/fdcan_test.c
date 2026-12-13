#include "bsp_fdcan.h"
#include "bsp_system.h"
#include "stm32g4xx_hal.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#x); exit(1); } } while (0)
FDCAN_GlobalTypeDef fdcan_test_registers;
FDCAN_HandleTypeDef hfdcan1;
static FDCAN_FilterTypeDef configured[36];
static unsigned filter_count, notifications, priority_frames;
static uint32_t groups[2], priorities[2], irq_key;
static bool enabled[2], pending[2], in_priority, preempt_fifo0;
static bsp_can_frame_t last_priority_frame;
typedef struct { FDCAN_RxHeaderTypeDef header; uint8_t data[64]; } fake_frame_t;
static fake_frame_t fifo_frames[2][128];
static unsigned fifo_read[2],fifo_write[2];
static bool read_failure[2];

uint32_t BSP_TimeNowUs(void) { return 12345U; }
bsp_irq_key_t BSP_CriticalEnter(void) { uint32_t previous=irq_key; irq_key=1U; return previous; }
void BSP_CriticalExit(bsp_irq_key_t previous) { irq_key=previous; }
uint32_t HAL_RCCEx_GetPeriphCLKFreq(uint32_t peripheral) { (void)peripheral; return 170000000U; }
HAL_StatusTypeDef HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *handle) { (void)handle; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *handle) { (void)handle; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle,const FDCAN_FilterTypeDef *filter)
{
    (void)handle; CHECK(filter_count<36U); configured[filter_count++]=*filter; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle,uint32_t std,uint32_t ext,uint32_t rstd,uint32_t rext)
{
    (void)handle;
    CHECK(std==FDCAN_REJECT && ext==FDCAN_REJECT && rstd==FDCAN_REJECT_REMOTE && rext==FDCAN_REJECT_REMOTE);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *handle,uint32_t value,uint32_t line)
{
    (void)handle; CHECK(line<2U); groups[line]=value; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle,uint32_t events,uint32_t buffers)
{
    (void)buffers; handle->Instance->IE=events; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle) { (void)handle; return HAL_OK; }
void HAL_NVIC_SetPriority(IRQn_Type irq,uint32_t priority,uint32_t subpriority)
{
    CHECK(subpriority==0U); priorities[irq]=priority;
}
void HAL_NVIC_ClearPendingIRQ(IRQn_Type irq) { pending[irq]=false; }
void HAL_NVIC_SetPendingIRQ(IRQn_Type irq) { pending[irq]=true; }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { enabled[irq]=true; }
void HAL_NVIC_DisableIRQ(IRQn_Type irq) { enabled[irq]=false; }
void fdcan_test_clear_flags(uint32_t flags)
{
    const uint32_t fifo1=FDCAN_IT_RX_FIFO1_NEW_MESSAGE|FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
    CHECK(in_priority ? (flags&~fifo1)==0U : (flags&fifo1)==0U);
    fdcan_test_registers.IR&=~flags; /* 模拟 W1C，保留另一中断线的事件。 */
}
static void run_priority(void)
{
    CHECK(!in_priority && irq_key==0U);
    in_priority=true; pending[FDCAN1_IT1_IRQn]=false;
    BSP_FDCAN_PriorityIRQHandler();
    in_priority=false;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *handle,uint32_t fifo)
{
    (void)handle; CHECK(fifo<2U); return fifo_write[fifo]-fifo_read[fifo];
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle,uint32_t fifo,FDCAN_RxHeaderTypeDef *header,uint8_t *data)
{
    (void)handle; CHECK(fifo<2U && in_priority==(fifo==1U));
    if (read_failure[fifo]) { read_failure[fifo]=false; return HAL_ERROR; }
    CHECK(fifo_read[fifo]<fifo_write[fifo]);
    if (fifo==0U && preempt_fifo0) { preempt_fifo0=false; run_priority(); }
    fake_frame_t *source=&fifo_frames[fifo][fifo_read[fifo]++];
    *header=source->header; memcpy(data,source->data,64U); return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *handle) { (void)handle; return 3U; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle,const FDCAN_TxHeaderTypeDef *header,const uint8_t *data)
{
    (void)handle; (void)header; (void)data; CHECK(!in_priority); return HAL_OK;
}
static void notify_task(void *user) { CHECK(user==&notifications && !in_priority); ++notifications; }
static void fast_receive(const bsp_can_frame_t *frame,void *user)
{
    CHECK(in_priority && user==&priority_frames);
    CHECK(frame->timestamp_us==12345U);
    ++priority_frames; last_priority_frame=*frame;
}
static fake_frame_t *push(uint32_t fifo,uint32_t id)
{
    CHECK(fifo_write[fifo]<128U);
    fake_frame_t *out=&fifo_frames[fifo][fifo_write[fifo]++];
    *out=(fake_frame_t){.header={.Identifier=id,.DataLength=5U},.data={0x53,0x54,0x4F,0x50,0}};
    fdcan_test_registers.IR|=fifo==0U ? FDCAN_IT_RX_FIFO0_NEW_MESSAGE : FDCAN_IT_RX_FIFO1_NEW_MESSAGE;
    return out;
}
static void test_configuration(void)
{
    bsp_fdcan_filter_t filters[]={
        {.id=0x081U,.mask=0x7FFU,.fifo=BSP_FDCAN_FIFO1},
        {.id=0x101U,.mask=0x7FFU,.fifo=BSP_FDCAN_FIFO0}
    };
    bsp_fdcan_config_t config={.nominal_bitrate=500000U,.data_bitrate=500000U,.filters=filters,.filter_count=2U};
    CHECK(BSP_FDCAN_Init(&config,notify_task,&notifications)==JM_INVALID_ARGUMENT);
    config.priority_rx=fast_receive; config.priority_user=&priority_frames;
    filters[0].fifo=(bsp_fdcan_rx_fifo_t)2;
    CHECK(BSP_FDCAN_Init(&config,notify_task,&notifications)==JM_INVALID_ARGUMENT);
    filters[0].fifo=BSP_FDCAN_FIFO1;
    CHECK(BSP_FDCAN_Init(&config,notify_task,&notifications)==JM_OK);
    CHECK(filter_count==2U && configured[0].FilterID1==0x081U && configured[0].FilterID2==0x7FFU);
    CHECK(configured[0].FilterConfig==FDCAN_FILTER_TO_RXFIFO1 && configured[1].FilterConfig==FDCAN_FILTER_TO_RXFIFO0);
    CHECK(groups[1]==FDCAN_IT_GROUP_RX_FIFO1 && (groups[0]&FDCAN_IT_GROUP_RX_FIFO0)!=0U);
    CHECK((groups[0]&FDCAN_IT_GROUP_RX_FIFO1)==0U);
    CHECK(priorities[0]==6U && priorities[1]==1U && enabled[0] && enabled[1]);
    CHECK(BSP_FDCAN_Start()==JM_OK);
    CHECK((fdcan_test_registers.IE&FDCAN_IT_RX_FIFO1_NEW_MESSAGE)!=0U);
}
static void test_routing_and_preemption(void)
{
    bsp_can_frame_t frame;
    push(0U,0x101U); push(1U,0x081U);
    BSP_FDCAN_IRQHandler();
    CHECK(priority_frames==0U && (fdcan_test_registers.IR&FDCAN_IT_RX_FIFO1_NEW_MESSAGE)!=0U);
    CHECK(BSP_FDCAN_TryReceive(&frame)==JM_OK && frame.id==0x101U);
    unsigned before=notifications;
    run_priority();
    CHECK(priority_frames==1U && last_priority_frame.id==0x081U && notifications==before);
    CHECK(pending[FDCAN1_IT0_IRQn] && BSP_FDCAN_TryReceive(&frame)==JM_EMPTY);
    BSP_FDCAN_IRQHandler(); CHECK(notifications==before+1U);

    push(0U,0x101U); push(1U,0x081U); preempt_fifo0=true;
    BSP_FDCAN_IRQHandler();
    CHECK(priority_frames==2U && BSP_FDCAN_TryReceive(&frame)==JM_OK && frame.id==0x101U);
    BSP_FDCAN_IRQHandler(); /* 处理中途被抢占后留下的延后唤醒。 */
}
static void test_full_queue_and_budget(void)
{
    bsp_can_frame_t frame;
    for (unsigned i=0U;i<33U;++i) { push(0U,0x101U); BSP_FDCAN_IRQHandler(); }
    bsp_fdcan_diagnostics_t d;
    CHECK(BSP_FDCAN_GetDiagnostics(&d)==JM_OK && d.rx_ring_dropped==1U);
    unsigned before=priority_frames;
    push(1U,0x081U); run_priority();
    CHECK(priority_frames==before+1U); /* 普通软件队列满，快速回调仍执行。 */
    for (unsigned i=0U;i<32U;++i) CHECK(BSP_FDCAN_TryReceive(&frame)==JM_OK && frame.id==0x101U);
    CHECK(BSP_FDCAN_TryReceive(&frame)==JM_EMPTY);
    before=priority_frames;
    for (unsigned i=0U;i<4U;++i) push(1U,0x081U); /* 模拟处理过程中持续到帧。 */
    run_priority(); CHECK(priority_frames==before+3U && pending[FDCAN1_IT1_IRQn]);
    run_priority(); CHECK(priority_frames==before+4U);
}
static void test_errors(void)
{
    unsigned before=priority_frames;
    push(1U,0x081U)->header.RxFrameType=FDCAN_REMOTE_FRAME;
    push(1U,0x081U)->header.FDFormat=FDCAN_FD_CAN;
    push(1U,0x081U)->header.DataLength=16U;
    run_priority(); CHECK(priority_frames==before);
    fdcan_test_registers.IR|=FDCAN_IT_RX_FIFO0_MESSAGE_LOST|FDCAN_IT_RX_FIFO1_MESSAGE_LOST;
    run_priority();
    CHECK((fdcan_test_registers.IR&FDCAN_IT_RX_FIFO0_MESSAGE_LOST)!=0U);
    BSP_FDCAN_IRQHandler();
    bsp_fdcan_diagnostics_t d;
    CHECK(BSP_FDCAN_GetDiagnostics(&d)==JM_OK && d.rx_hardware_lost==2U && d.rejected_frames==3U);
    push(1U,0x081U); read_failure[1]=true;
    run_priority(); CHECK(priority_frames==before && pending[FDCAN1_IT1_IRQn]);
    run_priority(); CHECK(priority_frames==before+1U);
    CHECK(BSP_FDCAN_GetDiagnostics(&d)==JM_OK && d.rx_hardware_lost==3U);
    fdcan_test_registers.IR|=FDCAN_IT_BUS_OFF; fdcan_test_registers.PSR|=FDCAN_PSR_BO;
    BSP_FDCAN_IRQHandler();
    CHECK(BSP_FDCAN_GetDiagnostics(&d)==JM_OK && d.bus_off);
}
int main(void)
{
    test_configuration(); test_routing_and_preemption(); test_full_queue_and_budget(); test_errors();
    puts("FDCAN FIFO routing/priority/deferred notification tests passed"); return 0;
}

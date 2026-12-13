#include "bsp_i2c.h"
#include "bsp_system.h"
#include "stm32g4xx_hal.h"
#include <stdbool.h>
#include <string.h>

extern I2C_HandleTypeDef hi2c1;
typedef enum { BUS_IDLE, BUS_TX, BUS_RX, BUS_DONE } bus_state_t;
static volatile bus_state_t state;
static bsp_i2c_transaction_t transaction;
static bsp_i2c_completion_t completion;
static bsp_i2c_notify_t notify_callback;
static void *notify_user;
static bool initialized;

static void notify(void) { if (notify_callback!=NULL) notify_callback(notify_user); }

static void finish(bsp_i2c_transfer_result_t result,size_t received,uint32_t errors)
{
    if (state!=BUS_TX && state!=BUS_RX) return;
    completion.result=result; completion.received_length=received;
    completion.completed_us=BSP_TimeNowUs(); completion.error_flags=errors;
    state=BUS_DONE;
}

/* 无 DMA 后端可通过关中断和复位外设立即取消缓冲访问，不等待丢失的总线中断。 */
static void force_abort(bsp_i2c_transfer_result_t result,uint32_t errors)
{
    I2C1->CR1=0U;
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    I2C1->TIMINGR=hi2c1.Init.Timing;
    I2C1->CR1=I2C_CR1_PE;
    hi2c1.State=HAL_I2C_STATE_READY; hi2c1.Mode=HAL_I2C_MODE_NONE;
    hi2c1.Lock=HAL_UNLOCKED; hi2c1.PreviousState=0U;
    hi2c1.XferISR=NULL; hi2c1.pBuffPtr=NULL;
    hi2c1.XferCount=0U; hi2c1.XferSize=0U;
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn); HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    finish(result,0U,errors);
}

jm_status_t BSP_I2C_Init(bsp_i2c_notify_t callback,void *user)
{
    if (hi2c1.Instance!=I2C1 || HAL_I2C_GetState(&hi2c1)!=HAL_I2C_STATE_READY) return JM_NOT_READY;
    if (initialized && state!=BUS_IDLE) return JM_BUSY;
    notify_callback=callback; notify_user=user; state=BUS_IDLE;
    HAL_NVIC_SetPriority(I2C1_EV_IRQn,7U,0U); HAL_NVIC_SetPriority(I2C1_ER_IRQn,7U,0U);
    HAL_NVIC_ClearPendingIRQ(I2C1_EV_IRQn); HAL_NVIC_ClearPendingIRQ(I2C1_ER_IRQn);
    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn); HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    initialized=true; return JM_OK;
}

jm_status_t BSP_I2C_Submit(const bsp_i2c_transaction_t *request)
{
    if (!initialized) return JM_NOT_READY;
    if (request==NULL) return JM_INVALID_ARGUMENT;
    /* MT6701 固定出厂地址 0x06，是本板明确允许的器件例外。 */
    if (((request->address_7bit<0x08U || request->address_7bit>0x77U) && request->address_7bit!=0x06U) ||
        request->timeout_us==0U || request->timeout_us>=0x80000000U ||
        request->tx_length>UINT16_MAX || request->rx_length>UINT16_MAX ||
        (request->tx_length==0U && request->rx_length==0U) ||
        (request->tx_length!=0U && request->tx_data==NULL) ||
        (request->rx_length!=0U && request->rx_data==NULL)) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if (state!=BUS_IDLE || (I2C1->ISR&I2C_ISR_BUSY)!=0U) { BSP_CriticalExit(key); return JM_BUSY; }
    transaction=*request; memset(&completion,0,sizeof(completion));
    completion.transaction_id=request->transaction_id; completion.started_us=BSP_TimeNowUs();
    HAL_StatusTypeDef status;
    if (request->tx_length!=0U) {
        state=BUS_TX;
        uint32_t option=request->rx_length!=0U ? I2C_FIRST_FRAME : I2C_FIRST_AND_LAST_FRAME;
        status=HAL_I2C_Master_Seq_Transmit_IT(&hi2c1,(uint16_t)(request->address_7bit<<1),
                    (uint8_t *)request->tx_data,(uint16_t)request->tx_length,option);
    } else {
        state=BUS_RX;
        status=HAL_I2C_Master_Seq_Receive_IT(&hi2c1,(uint16_t)(request->address_7bit<<1),
                    request->rx_data,(uint16_t)request->rx_length,I2C_FIRST_AND_LAST_FRAME);
    }
    if (status!=HAL_OK) { state=BUS_IDLE; memset(&transaction,0,sizeof(transaction)); }
    BSP_CriticalExit(key);
    return status==HAL_OK ? JM_OK : (status==HAL_BUSY ? JM_BUSY : JM_IO_ERROR);
}

jm_status_t BSP_I2C_PollCompletion(bsp_i2c_completion_t *out)
{
    if (out==NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if (state!=BUS_DONE) { BSP_CriticalExit(key); return JM_EMPTY; }
    *out=completion; state=BUS_IDLE; memset(&transaction,0,sizeof(transaction));
    BSP_CriticalExit(key); return JM_OK;
}

jm_status_t BSP_I2C_ServiceTimeout(uint32_t now_us)
{
    if (!initialized) return JM_NOT_READY;
    bool expired=false;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if ((state==BUS_TX || state==BUS_RX) &&
        (uint32_t)(now_us-completion.started_us)>=transaction.timeout_us) {
        force_abort(BSP_I2C_TRANSFER_TIMEOUT,1U); expired=true;
    }
    BSP_CriticalExit(key);
    if (expired) notify();
    return expired ? JM_TIMEOUT : JM_OK;
}

jm_status_t BSP_I2C_Cancel(uint32_t transaction_id)
{
    bool cancelled=false;
    bsp_irq_key_t key=BSP_CriticalEnter();
    if (state==BUS_IDLE || transaction_id!=transaction.transaction_id) {
        BSP_CriticalExit(key); return JM_STALE;
    }
    if (state!=BUS_DONE) { force_abort(BSP_I2C_TRANSFER_CANCELLED,0U); cancelled=true; }
    BSP_CriticalExit(key);
    if (cancelled) notify();
    return JM_OK;
}

void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *handle)
{
    if (handle!=&hi2c1 || state!=BUS_TX) return;
    if (transaction.rx_length==0U) { finish(BSP_I2C_TRANSFER_COMPLETE,0U,0U); notify(); return; }
    state=BUS_RX;
    if (HAL_I2C_Master_Seq_Receive_IT(&hi2c1,(uint16_t)(transaction.address_7bit<<1),
        transaction.rx_data,(uint16_t)transaction.rx_length,I2C_LAST_FRAME)!=HAL_OK) {
        force_abort(BSP_I2C_TRANSFER_BUS_ERROR,2U); notify();
    }
}
void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *handle)
{
    if (handle!=&hi2c1 || state!=BUS_RX) return;
    finish(BSP_I2C_TRANSFER_COMPLETE,transaction.rx_length,0U); notify();
}
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *handle)
{
    if (handle!=&hi2c1 || (state!=BUS_TX && state!=BUS_RX)) return;
    /* 对外错误标志只表达总线错误类别，不传递 HAL 枚举。 */
    force_abort(BSP_I2C_TRANSFER_BUS_ERROR,4U); notify();
}
void BSP_I2C_EventIRQHandler(void) { HAL_I2C_EV_IRQHandler(&hi2c1); }
void BSP_I2C_ErrorIRQHandler(void) { HAL_I2C_ER_IRQHandler(&hi2c1); }

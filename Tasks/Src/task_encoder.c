#include "tasks_private.h"
#include "control_exchange.h"
#include "bsp_i2c.h"
#include "mt6701qt.h"

void TaskEncoder_Run(void *argument)
{
    (void)argument;
    (void)osThreadFlagsWait(TASK_FLAG_START, osFlagsWaitAny, osWaitForever);
    const mt6701qt_config_t config = {
        .address_7bit = APP_ENCODER_ADDRESS,
        .transaction_timeout_us = APP_ENCODER_TIMEOUT_US
    };
    if (BSP_I2C_Init(Tasks_EncoderNotify, NULL) != JM_OK || MT6701QT_Init(&config) != JM_OK) {
        Tasks_RequestStop(MOTOR_FAULT_ENCODER);
        osThreadExit();
    }
    uint32_t last_start = BSP_TimeNowUs() - 1000U;
    for (;;) {
        uint32_t now = BSP_TimeNowUs();
        encoder_sample_t sample = {0};
        jm_status_t status = MT6701QT_Poll(now, &sample);
        if (status != JM_EMPTY && status != JM_BUSY) ControlExchange_PublishEncoder(&sample);
        if ((uint32_t)(now - last_start) >= 1000U) {
            status = MT6701QT_RequestSample(now);
            if (status == JM_OK) last_start = now;
        }
        /* IRQ 只通知任务；没有 IRQ 时也在一个 tick 内服务超时。 */
        (void)osThreadFlagsWait(TASK_FLAG_IO, osFlagsWaitAny, 1U);
    }
}

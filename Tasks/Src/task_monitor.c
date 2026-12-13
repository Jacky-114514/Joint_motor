#include "tasks_private.h"
#include "control_exchange.h"

/* 供调试器观察，监测任务不直接访问算法内部状态。 */
volatile uint32_t g_task_stack_free_bytes[4];
volatile uint32_t g_monitor_last_snapshot_us;

void TaskMonitor_Run(void *argument)
{
    (void)argument;
    (void)osThreadFlagsWait(TASK_FLAG_START, osFlagsWaitAny, osWaitForever);
    for (;;) {
        g_task_stack_free_bytes[0] = osThreadGetStackSpace(g_encoder_thread);
        g_task_stack_free_bytes[1] = osThreadGetStackSpace(g_supervisor_thread);
        g_task_stack_free_bytes[2] = osThreadGetStackSpace(g_comm_thread);
        g_task_stack_free_bytes[3] = osThreadGetStackSpace(g_monitor_thread);
        motor_snapshot_t snapshot;
        if (ControlExchange_ReadSnapshot(&snapshot)) g_monitor_last_snapshot_us = snapshot.stamp.time_us;
        (void)osDelay(100U);
    }
}

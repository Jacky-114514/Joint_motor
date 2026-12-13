#include "tasks_private.h"
#include "control_exchange.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_pwm.h"

osThreadId_t g_encoder_thread, g_comm_thread, g_monitor_thread, g_supervisor_thread;
static StaticTask_t task_blocks[4];
static StackType_t encoder_stack[384], supervisor_stack[512], comm_stack[1024], monitor_stack[256];

jm_status_t Tasks_Init(void)
{
    ControlExchange_Init();
    const osThreadAttr_t encoder = {
        .name = "Encoder", .priority = osPriorityHigh,
        .cb_mem = &task_blocks[0], .cb_size = sizeof(task_blocks[0]),
        .stack_mem = encoder_stack, .stack_size = sizeof(encoder_stack)
    };
    const osThreadAttr_t supervisor = {
        .name = "Supervisor", .priority = osPriorityAboveNormal,
        .cb_mem = &task_blocks[1], .cb_size = sizeof(task_blocks[1]),
        .stack_mem = supervisor_stack, .stack_size = sizeof(supervisor_stack)
    };
    const osThreadAttr_t comm = {
        .name = "Comm", .priority = osPriorityNormal,
        .cb_mem = &task_blocks[2], .cb_size = sizeof(task_blocks[2]),
        .stack_mem = comm_stack, .stack_size = sizeof(comm_stack)
    };
    const osThreadAttr_t monitor = {
        .name = "Monitor", .priority = osPriorityBelowNormal,
        .cb_mem = &task_blocks[3], .cb_size = sizeof(task_blocks[3]),
        .stack_mem = monitor_stack, .stack_size = sizeof(monitor_stack)
    };
    g_encoder_thread = osThreadNew(TaskEncoder_Run, NULL, &encoder);
    g_supervisor_thread = osThreadNew(TaskSupervisor_Run, NULL, &supervisor);
    g_comm_thread = osThreadNew(TaskComm_Run, NULL, &comm);
    g_monitor_thread = osThreadNew(TaskMonitor_Run, NULL, &monitor);
    return g_encoder_thread && g_supervisor_thread && g_comm_thread && g_monitor_thread ? JM_OK : JM_NOT_READY;
}

void Tasks_EncoderNotify(void *context)
{
    (void)context;
    if (g_encoder_thread != NULL) (void)osThreadFlagsSet(g_encoder_thread, TASK_FLAG_IO);
}

void Tasks_CanNotify(void *context)
{
    (void)context;
    if (g_comm_thread != NULL) (void)osThreadFlagsSet(g_comm_thread, TASK_FLAG_IO);
}

void Tasks_FatalError(void)
{
    BSP_PWM_FatalDisable();
    (void)BSP_CriticalEnter();
    for (;;) { }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task; (void)name;
    Tasks_FatalError();
}

void vApplicationMallocFailedHook(void)
{
    Tasks_FatalError();
}

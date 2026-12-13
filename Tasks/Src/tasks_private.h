#ifndef TASKS_PRIVATE_H
#define TASKS_PRIVATE_H

#include "tasks.h"
#include "app_config.h"
#include "bsp_system.h"
#include "cmsis_os2.h"

#define TASK_FLAG_START 1U
#define TASK_FLAG_IO    2U
extern osThreadId_t g_encoder_thread;
extern osThreadId_t g_comm_thread;
extern osThreadId_t g_monitor_thread;
extern osThreadId_t g_supervisor_thread;

void TaskEncoder_Run(void *argument);
void TaskSupervisor_Run(void *argument);
void TaskComm_Run(void *argument);
void TaskMonitor_Run(void *argument);
jm_status_t ControlFast_Init(void);
void ControlFast_ResyncAfterQuiesce(void);
uint32_t ControlFast_LastActivityUs(void);
void ControlFast_AdcError(uint32_t errors, uint32_t sequence, void *context);
void ControlFast_Watchdog(void *context);
void Tasks_EncoderNotify(void *context);
void Tasks_CanNotify(void *context);

#endif

#include "tasks_private.h"
#include "control_exchange.h"
#include "motor_power.h"
#include <math.h>

static host_command_t pending_command;
static bool waiting_result;
static motor_mode_t confirmed_mode;
static uint32_t request_sequence, target_sequence;

static host_reply_t reply_for(const host_command_t *command, jm_status_t result)
{
    motor_snapshot_t snapshot = {0};
    bsp_pwm_safety_state_t safety = {0};
    (void)ControlExchange_ReadSnapshot(&snapshot);
    MotorPower_GetSafetyState(&safety);
    host_reply_t reply = {
        .session_id = command->session_id, .host_sequence = command->host_sequence,
        .stage = result == JM_OK ? HOST_REPLY_APPLIED :
                 (result == JM_BUSY ? HOST_REPLY_BUSY : HOST_REPLY_REJECTED),
        .result = result, .state = snapshot.state, .faults = safety.faults,
        .stop_epoch = safety.stop_epoch
    };
    return reply;
}

static void complete_result(void)
{
    if (!waiting_result) return;
    control_request_result_t result;
    if (ControlExchange_TryTakeResult(&result) != JM_OK) return;
    host_reply_t reply = reply_for(&pending_command, result.result);
    reply.state = result.state;
    reply.faults = result.faults;
    reply.stop_epoch = result.stop_epoch;
    if (result.result == JM_OK && pending_command.payload.request.kind == CONTROL_REQUEST_SET_MODE)
        confirmed_mode = pending_command.payload.request.requested_mode;
    /* 入队时已经预留一个结果槽；失败表示内部契约遭破坏。 */
    if (ControlExchange_TryPostReply(&reply) != JM_OK) Tasks_FatalError();
    waiting_result = false;
    (void)osThreadFlagsSet(g_comm_thread, TASK_FLAG_IO);
}

static jm_status_t publish_target(const host_command_t *command, uint32_t now)
{
    motor_setpoint_t target = command->payload.setpoint;
    if (target.mode == MOTOR_MODE_DISABLED || target.mode != confirmed_mode ||
        !isfinite(target.id_a) || !isfinite(target.iq_a) || !isfinite(target.velocity_rad_s) ||
        !isfinite(target.position.angle_rad) || !isfinite(target.feedforward_iq_a) ||
        fabsf(target.id_a) > g_motor_config.limits.max_iq_a ||
        fabsf(target.iq_a) > g_motor_config.limits.max_iq_a ||
        fabsf(target.feedforward_iq_a) > g_motor_config.limits.max_iq_a ||
        fabsf(target.velocity_rad_s) > g_motor_config.limits.max_velocity_rad_s ||
        target.position.angle_rad < 0.0f || target.position.angle_rad >= 6.28318530718f)
        return JM_INVALID_ARGUMENT;
    if ((uint32_t)(now - command->received_us) >= g_motor_config.limits.command_timeout_us)
        return JM_TIMEOUT;
    target.sequence = ++target_sequence;
    target.received_us = command->received_us;
    target.published_us = now;
    target.expected_stop_epoch = command->expected_stop_epoch;
    return ControlExchange_PublishSetpoint(&target);
}

static void process_commands(bool ready)
{
    /* 每轮上限限制任务运行时间，不能在突发流量下永久饿死低优先级任务。 */
    for (unsigned i = 0; i < 8U; ++i) {
        host_command_t command;
        if (ControlExchange_TryTakeCommand(&command) != JM_OK) break;
        bsp_pwm_safety_state_t safety;
        MotorPower_GetSafetyState(&safety);
        jm_status_t status = JM_OK;
        if (!ready) status = JM_NOT_READY;
        else if (command.expected_stop_epoch != safety.stop_epoch) status = JM_STALE;
        else if (command.kind == HOST_COMMAND_SETPOINT) {
            status = publish_target(&command, BSP_TimeNowUs());
        } else if (command.kind == HOST_COMMAND_CONTROL_REQUEST) {
            if (waiting_result) status = JM_BUSY;
            else {
                control_request_t request = command.payload.request;
                request.request_id = ++request_sequence;
                request.expected_stop_epoch = command.expected_stop_epoch;
                status = ControlExchange_TryRequest(&request);
                if (status == JM_OK) {
                    pending_command = command;
                    waiting_result = true;
                    continue;
                }
            }
        } else status = JM_INVALID_ARGUMENT;
        host_reply_t reply = reply_for(&command, status);
        /* 连续目标只确认邮箱接收，实际采用序号由实时快照给出。 */
        if (command.kind == HOST_COMMAND_SETPOINT && status == JM_OK) reply.stage = HOST_REPLY_ACCEPTED;
        if (ControlExchange_TryPostReply(&reply) != JM_OK) Tasks_FatalError();
        (void)osThreadFlagsSet(g_comm_thread, TASK_FLAG_IO);
    }
}

static jm_status_t start_sampling(void)
{
    jm_status_t status = BSP_ADC_Start();
    if (status != JM_OK) return status;
    status = BSP_ControlWatchdog_Start(APP_CONTROL_WATCHDOG_US, ControlFast_Watchdog, NULL);
    if (status == JM_OK) status = BSP_PWM_StartTimebase();
    if (status != JM_OK) {
        BSP_ControlWatchdog_Stop();
        (void)BSP_PWM_StopTimebase();
        (void)BSP_ADC_Stop();
    }
    return status;
}

static void quiesce_sampling(void)
{
    Tasks_RequestStop(MOTOR_FAULT_ADC_FRAME);
    BSP_ControlWatchdog_Stop();
    /* 无法确认回调静止时，不允许任务接管快速入口的请求槽。 */
    if (BSP_PWM_StopTimebase() != JM_OK || BSP_ADC_Stop() != JM_OK) Tasks_FatalError();
    bsp_pwm_safety_state_t safety;
    MotorPower_GetSafetyState(&safety);
    (void)ControlExchange_AbortRequestAfterQuiesce(JM_FAULT, safety.stop_epoch, safety.faults);
    ControlFast_ResyncAfterQuiesce();
}

static jm_status_t recover_sampling(void)
{
    quiesce_sampling();
    jm_status_t status = BSP_ADC_Init(Tasks_ControlFastCallback, ControlFast_AdcError, NULL);
    return status == JM_OK ? start_sampling() : status;
}

void TaskSupervisor_Run(void *argument)
{
    (void)argument;
    if (BSP_System_Init() != JM_OK) Tasks_FatalError();
    const bsp_pwm_config_t pwm = {
        .carrier_hz = g_motor_config.fast_loop_hz, .dead_time_ns = 588U,
        .duty_min = g_motor_config.duty_min, .duty_max = g_motor_config.duty_max,
        .sample_guard_us = 2.0f
    };
    bool ready = BSP_PWM_Init(&pwm) == JM_OK && MotorPower_Init() == JM_OK &&
        BSP_ADC_Init(Tasks_ControlFastCallback, ControlFast_AdcError, NULL) == JM_OK &&
        ControlFast_Init() == JM_OK && start_sampling() == JM_OK;
    if (!ready) Tasks_RequestStop(MOTOR_FAULT_CONFIGURATION);
    (void)osThreadFlagsSet(g_encoder_thread, TASK_FLAG_START);
    (void)osThreadFlagsSet(g_comm_thread, TASK_FLAG_START);
    (void)osThreadFlagsSet(g_monitor_thread, TASK_FLAG_START);
    uint32_t recovery_time = BSP_TimeNowUs(), watchdog_epoch = UINT32_MAX;
    unsigned recovery_attempts = 0U;
    for (;;) {
        uint32_t now = BSP_TimeNowUs();
        if (ready && (uint32_t)(now - ControlFast_LastActivityUs()) > 2000U &&
            (uint32_t)(now - recovery_time) >= 10000U) {
            recovery_time = now;
            if (++recovery_attempts > 3U) {
                /* 用尽恢复次数后仍须结束在途请求，不能留下永久占用的请求槽。 */
                quiesce_sampling();
                ready = false;
            } else if (recover_sampling() != JM_OK) {
                ready = false;
                Tasks_RequestStop(MOTOR_FAULT_ADC_FRAME);
            }
        }
        bsp_pwm_safety_state_t safety;
        MotorPower_GetSafetyState(&safety);
        if (ready && !safety.armed && (safety.faults & MOTOR_FAULT_DEADLINE) != 0U &&
            safety.stop_epoch != watchdog_epoch) {
            watchdog_epoch = safety.stop_epoch;
            /* 重新建立监测，不清除锁存故障，也不恢复输出。 */
            (void)BSP_ControlWatchdog_Start(APP_CONTROL_WATCHDOG_US, ControlFast_Watchdog, NULL);
        }
        complete_result();
        process_commands(ready);
        (void)osDelay(1U);
    }
}

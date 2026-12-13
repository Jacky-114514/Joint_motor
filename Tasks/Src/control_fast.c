#include "tasks_private.h"
#include "control_exchange.h"
#include "current_sense.h"
#include "motor_power.h"
#include "motor_control.h"
#include "bsp_cordic.h"
#include <math.h>
#include <string.h>

static motor_state_t state;
static motor_mode_t mode;
static control_request_t active_request;
static bool request_active;
static uint32_t observed_epoch, arming_cycles, publication_divider;
static uint32_t rejected_frames, deadline_misses, applied_sequence;
static uint32_t last_frame_time, last_activity;
static bool have_frame;
static motor_position_t observed_position;
static float observed_velocity;
static const phase_abc_t neutral_duty = {0.5f, 0.5f, 0.5f};

volatile control_fast_timing_t g_fast_loop_timing;
static uint64_t timing_sum_us;
static uint32_t timing_window_count;

void Tasks_RecordFastLoopTime(uint32_t elapsed_us)
{
    g_fast_loop_timing.last_us = elapsed_us;
    if (elapsed_us > g_fast_loop_timing.max_us) g_fast_loop_timing.max_us = elapsed_us;
    if (elapsed_us >= 50U && g_fast_loop_timing.overrun_count != UINT32_MAX)
        ++g_fast_loop_timing.overrun_count;
    if (g_fast_loop_timing.sample_count != UINT32_MAX) ++g_fast_loop_timing.sample_count;

    /* 64 位累加容纳异常长样本；每 1024 次仅用移位求平均，不在中断内做除法。 */
    timing_sum_us += elapsed_us;
    if (++timing_window_count == 1024U) {
        g_fast_loop_timing.average_us = (uint32_t)((timing_sum_us + 512U) >> 10);
        timing_sum_us = 0U;
        timing_window_count = 0U;
    }
}

static bool expired(uint32_t now, uint32_t deadline)
{
    return (uint32_t)(now - deadline) < UINT32_C(0x80000000);
}

static bool encoder_valid(const encoder_sample_t *sample, uint32_t now)
{
    return sample->valid && isfinite(sample->mechanical_angle_rad) &&
           (uint32_t)(now - sample->stamp.time_us) <= g_motor_config.limits.encoder_max_age_us;
}

static bool target_matches_session(const motor_setpoint_t *target, uint32_t now, uint32_t epoch)
{
    return target->expected_stop_epoch == epoch && target->mode == mode &&
           mode != MOTOR_MODE_DISABLED &&
           (uint32_t)(now - target->received_us) < g_motor_config.limits.command_timeout_us &&
           fabsf(target->id_a) <= g_motor_config.limits.max_iq_a;
}

/* 使能前还没有执行 Step，需要在这里校验完整的目标范围。 */
static bool target_valid(const motor_setpoint_t *target, uint32_t now, uint32_t epoch)
{
    return target_matches_session(target, now, epoch) &&
           fabsf(target->iq_a) <= g_motor_config.limits.max_iq_a &&
           fabsf(target->feedforward_iq_a) <= g_motor_config.limits.max_iq_a &&
           fabsf(target->velocity_rad_s) <= g_motor_config.limits.max_velocity_rad_s &&
           target->position.angle_rad >= 0.0f && target->position.angle_rad < 6.28318530718f;
}

static void finish_request(jm_status_t status)
{
    if (!request_active) return;
    bsp_pwm_safety_state_t safety = {0};
    (void)BSP_PWM_GetSafetyState(&safety);
    control_request_result_t reply = {
        .request_id = active_request.request_id, .result = status,
        .state = state, .faults = safety.faults, .stop_epoch = safety.stop_epoch
    };
    (void)ControlExchange_CompleteRequest(&reply);
    request_active = false;
}

static bool synchronize_stop(const bsp_pwm_safety_state_t *safety)
{
    if (safety->stop_epoch == observed_epoch) return false;
    observed_epoch = safety->stop_epoch;
    if (state == MOTOR_STATE_CALIBRATING) CurrentSense_InvalidateCalibration();
    state = safety->faults ? MOTOR_STATE_FAULT :
            (CurrentSense_IsCalibrated() ? MOTOR_STATE_READY : MOTOR_STATE_UNCALIBRATED);
    MotorControl_Reset();
    finish_request(safety->faults ? JM_FAULT : JM_STALE);
    return true;
}

static bool synchronize_latest_stop(void)
{
    bsp_pwm_safety_state_t safety;
    MotorPower_GetSafetyState(&safety);
    /* 输出提交期间被抢占的 STOP 已经完成硬件关断，不再追加虚假的截止故障。 */
    return synchronize_stop(&safety);
}

void Tasks_RequestStop(motor_faults_t reasons)
{
    MotorPower_Trip(reasons);
}

static void trip(motor_faults_t reasons)
{
    bsp_pwm_safety_state_t safety;
    (void)BSP_PWM_GetSafetyState(&safety);
    /* 已锁存的同一故障不逐周期重发，保留可确认的停止代次。 */
    if ((safety.faults & reasons) != reasons || safety.armed) MotorPower_Trip(reasons);
    state = MOTOR_STATE_FAULT;
    MotorControl_Reset();
    finish_request(JM_FAULT);
}

jm_status_t ControlFast_Init(void)
{
    /* 此初始化在采样启动前执行，运行中由 ADC3 IRQ 独占写入统计数据。 */
    g_fast_loop_timing = (control_fast_timing_t){0};
    timing_sum_us = 0U;
    timing_window_count = 0U;
    bsp_adc_scale_t scale;
    if (BSP_ADC_GetScale(&scale) != JM_OK) return JM_NOT_READY;
    const current_sense_config_t sense = {
        .adc_reference_v = scale.reference_voltage_v,
        .adc_full_scale_count = scale.full_scale_count,
        .shunt_ohm = {0.01f, 0.01f, 0.01f},
        .amplifier_gain = {30.0f, 30.0f, 30.0f},
        .current_sign = {APP_CURRENT_SIGN_A, APP_CURRENT_SIGN_B, APP_CURRENT_SIGN_C},
        .offset_sample_count = APP_CURRENT_OFFSET_SAMPLES,
        /* 用满量程比例保持阈值语义，移植 ADC 分辨率时无需修改任务层。 */
        .max_offset_stddev_counts = (float)scale.full_scale_count * (8.0f / 4096.0f),
        .offset_min_counts = (float)scale.full_scale_count * (1600.0f / 4096.0f),
        .offset_max_counts = (float)scale.full_scale_count * (2500.0f / 4096.0f)
    };
    jm_status_t status = CurrentSense_Init(&sense);
    if (status != JM_OK) return status;
    status = BSP_CORDIC_Init();
    if (status != JM_OK) return status;
    const motor_math_ops_t math = {.sincos_rad = BSP_CORDIC_SinCosRad};
    status = MotorControl_Init(&g_motor_config, &math);
    if (status != JM_OK) return status;
    state = MOTOR_STATE_UNCALIBRATED;
    mode = MOTOR_MODE_DISABLED;
    request_active = false;
    publication_divider = rejected_frames = deadline_misses = applied_sequence = 0U;
    have_frame = false;
    last_activity = BSP_TimeNowUs();
    bsp_pwm_safety_state_t safety;
    (void)BSP_PWM_GetSafetyState(&safety);
    observed_epoch = safety.stop_epoch;
    return JM_OK;
}

void ControlFast_ResyncAfterQuiesce(void)
{
    /* 仅在采样回调已停止后由恢复任务接管，不能与快速入口并发。 */
    if (state == MOTOR_STATE_CALIBRATING) CurrentSense_InvalidateCalibration();
    request_active = false;
    state = MOTOR_STATE_FAULT;
    have_frame = false;
    MotorControl_Reset();
    last_activity = BSP_TimeNowUs();
}

uint32_t ControlFast_LastActivityUs(void)
{
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t value = last_activity;
    BSP_CriticalExit(key);
    return value;
}

void ControlFast_AdcError(uint32_t errors, uint32_t sequence, void *context)
{
    (void)errors; (void)sequence; (void)context;
    rejected_frames++;
    bsp_pwm_safety_state_t safety;
    MotorPower_GetSafetyState(&safety);
    /* ADC 后端可能已经关断同一帧，不为同一个错误再次推进停止代次。 */
    if ((safety.faults & MOTOR_FAULT_ADC_FRAME) == 0U)
        MotorPower_Trip(MOTOR_FAULT_ADC_FRAME);
    else MotorPower_Disarm();
}

void ControlFast_Watchdog(void *context)
{
    (void)context;
    bsp_pwm_safety_state_t safety;
    MotorPower_GetSafetyState(&safety);
    /* 监测重建期间仍须立即关断，但持续超时不能反复使恢复代次失效。 */
    if ((safety.faults & MOTOR_FAULT_DEADLINE) == 0U)
        MotorPower_Trip(MOTOR_FAULT_DEADLINE);
    else MotorPower_Disarm();
}

static void begin_request(const bsp_adc_frame_t *frame, const encoder_sample_t *angle,
                          const motor_setpoint_t *target, bool target_ready,
                          uint32_t now, jm_status_t angle_status)
{
    if (request_active || ControlExchange_TryBeginRequest(&active_request) != JM_OK) return;
    /* 仅取到新请求时，才需要为它重新读取最新停机代次。 */
    bsp_pwm_safety_state_t safety;
    (void)BSP_PWM_GetSafetyState(&safety);
    request_active = true;
    if (expired(now, active_request.expires_us)) { finish_request(JM_TIMEOUT); return; }
    if (active_request.expected_stop_epoch != safety.stop_epoch) {
        finish_request(JM_STALE); return;
    }
    switch (active_request.kind) {
    case CONTROL_REQUEST_DISARM:
        MotorPower_Trip(MOTOR_FAULT_NONE);
        state = CurrentSense_IsCalibrated() ? MOTOR_STATE_READY : MOTOR_STATE_UNCALIBRATED;
        MotorControl_Reset();
        finish_request(JM_OK);
        break;
    case CONTROL_REQUEST_CLEAR_FAULT:
        if (safety.armed || state == MOTOR_STATE_ARMING) { finish_request(JM_BUSY); break; }
        if (MotorPower_ClearFault(active_request.expected_stop_epoch) != JM_OK) {
            finish_request(JM_STALE); break;
        }
        state = CurrentSense_IsCalibrated() ? MOTOR_STATE_READY : MOTOR_STATE_UNCALIBRATED;
        finish_request(JM_OK);
        break;
    case CONTROL_REQUEST_CALIBRATE_CURRENT:
        if (safety.armed || state == MOTOR_STATE_ARMING || safety.faults != 0U) {
            finish_request(JM_NOT_READY); break;
        }
        if (CurrentSense_BeginCalibration() != JM_OK) { finish_request(JM_NOT_READY); break; }
        state = MOTOR_STATE_CALIBRATING;
        break;
    case CONTROL_REQUEST_SET_MODE:
        if (safety.armed || state == MOTOR_STATE_ARMING || state == MOTOR_STATE_CALIBRATING) {
            finish_request(JM_BUSY); break;
        }
        if (active_request.requested_mode > MOTOR_MODE_POSITION ||
            MotorControl_SetMode(active_request.requested_mode) != JM_OK) {
            finish_request(JM_INVALID_ARGUMENT); break;
        }
        mode = active_request.requested_mode;
        finish_request(JM_OK);
        break;
    case CONTROL_REQUEST_ARM:
        if (state != MOTOR_STATE_READY || safety.latched_stop || safety.faults != 0U ||
            !g_motor_config.motor.electrical_zero_valid || angle_status != JM_OK || !encoder_valid(angle, now) ||
            !CurrentSense_IsCalibrated() || !target_ready ||
            !target_valid(target, now, safety.stop_epoch)) {
            finish_request(JM_NOT_READY); break;
        }
        {
            jm_status_t staged = MotorPower_CommitDuty(&neutral_duty, frame->target_update_seq);
            if (staged != JM_OK) {
                if (synchronize_latest_stop()) break;
                if (staged == JM_DEADLINE_MISSED || staged == JM_STALE) trip(MOTOR_FAULT_DEADLINE);
                else finish_request(staged);
                break;
            }
            jm_status_t status = MotorPower_Arm(active_request.expected_stop_epoch);
            if (status != JM_OK) {
                if (!synchronize_latest_stop()) finish_request(status);
                break;
            }
        }
        MotorControl_Reset();
        state = MOTOR_STATE_ARMING;
        arming_cycles = 0U;
        break;
    default:
        finish_request(JM_INVALID_ARGUMENT);
        break;
    }
}

void Tasks_ControlFastCallback(const bsp_adc_frame_t *frame, void *context)
{
    (void)context;
    uint32_t entered_us = BSP_TimeNowUs();
    if (frame == NULL) { trip(MOTOR_FAULT_ADC_FRAME); return; }
    last_activity = entered_us;
    bsp_pwm_safety_state_t safety;
    (void)BSP_PWM_GetSafetyState(&safety);
    (void)synchronize_stop(&safety);
    if (safety.faults != 0U) state = MOTOR_STATE_FAULT;
    if (frame->error_flags || frame->completed_mask != MOTOR_PHASE_ALL_MASK) {
        rejected_frames++;
        trip(MOTOR_FAULT_ADC_FRAME);
        return;
    }
    float dt;
    if (have_frame) {
        uint32_t elapsed = frame->stamp.time_us - last_frame_time;
        if (elapsed < 48U || elapsed > 52U) {
            trip(MOTOR_FAULT_ADC_FRAME);
            have_frame = false;
            return;
        }
        dt = (float)elapsed * 1.0e-6f;
    } else {
        dt = 1.0f / (float)g_motor_config.fast_loop_hz;
    }
    have_frame = true;
    last_frame_time = frame->stamp.time_us;
    /* 直接填入算法输入，省去每帧清零后再复制采样数据的开销。 */
    motor_control_input_t input;
    motor_setpoint_t target;
    bool request_pending;
    bool target_ready = ControlExchange_ReadFastInputs(&input.encoder, &target, &request_pending);
    /* 运行时 Step 自己跟踪编码器，其余状态仍需保持多圈位置连续。 */
    jm_status_t angle_status = JM_OK;
    if (state != MOTOR_STATE_RUNNING || request_pending) {
        angle_status = MotorControl_ObserveEncoder(&input.encoder, entered_us,
                                                  &observed_position, &observed_velocity);
    }
    if (request_active && expired(entered_us, active_request.expires_us)) {
        if (state == MOTOR_STATE_ARMING) MotorPower_Trip(MOTOR_FAULT_NONE);
        if (state == MOTOR_STATE_CALIBRATING) CurrentSense_InvalidateCalibration();
        state = CurrentSense_IsCalibrated() ? MOTOR_STATE_READY : MOTOR_STATE_UNCALIBRATED;
        finish_request(JM_TIMEOUT);
    }
    if (request_pending)
        begin_request(frame, &input.encoder, &target, target_ready, entered_us, angle_status);
    if (state == MOTOR_STATE_CALIBRATING) {
        jm_status_t status = CurrentSense_PushCalibration(frame);
        if (status == JM_OK) { state = MOTOR_STATE_READY; finish_request(JM_OK); }
        else if (status != JM_NOT_READY) { trip(MOTOR_FAULT_CURRENT); }
    }
    jm_status_t current_status = CurrentSense_Convert(frame, &input.current);
    motor_control_output_t output;
    bool stepped = false;
    /* 运行时由 Step 校验目标范围、编码器和相电流，这里补充入口时效与停机代次。 */
    if (state == MOTOR_STATE_RUNNING || state == MOTOR_STATE_ARMING) {
        bool arming = state == MOTOR_STATE_ARMING;
        bool valid = target_ready && (arming ? target_valid(&target, entered_us, observed_epoch)
                                            : target_matches_session(&target, entered_us, observed_epoch));
        if (!valid) {
            trip(MOTOR_FAULT_COMM_TIMEOUT);
        } else if (angle_status != JM_OK ||
                   entered_us - input.encoder.stamp.time_us > g_motor_config.limits.encoder_max_age_us) {
            trip(MOTOR_FAULT_ENCODER);
        }
    }
    if (state == MOTOR_STATE_ARMING) {
        (void)BSP_PWM_GetSafetyState(&safety);
        if (safety.armed && current_status == JM_OK && input.current.valid_mask == MOTOR_PHASE_ALL_MASK) {
            state = MOTOR_STATE_RUNNING;
        } else if (++arming_cycles > g_motor_config.arming_max_cycles) {
            trip(MOTOR_FAULT_DRIVER);
        } else if (MotorPower_CommitDuty(&neutral_duty, frame->target_update_seq) != JM_OK) {
            if (!synchronize_latest_stop()) trip(MOTOR_FAULT_DEADLINE);
        }
    }
    if (state == MOTOR_STATE_RUNNING) {
        if (current_status != JM_OK) {
            trip(MOTOR_FAULT_ADC_FRAME);
        } else {
            input.stamp = frame->stamp;
            input.dt_s = dt;
            input.bus = (bus_voltage_t){.volts = g_motor_config.motor.nominal_bus_voltage_v,
                                       .source = VOLTAGE_CONFIGURED_NOMINAL, .valid = true};
            stepped = true;
            jm_status_t status = MotorControl_Step(&input, &target, &output);
            if (status != JM_OK || !output.valid || output.faults) {
                trip(output.faults ? output.faults : MOTOR_FAULT_NUMERIC);
            } else if (MotorPower_CommitDuty(&output.duty, frame->target_update_seq) != JM_OK) {
                if (!synchronize_latest_stop()) {
                    deadline_misses++;
                    trip(MOTOR_FAULT_DEADLINE);
                }
            } else {
                observed_position = output.position;
                observed_velocity = output.velocity_rad_s;
                applied_sequence = target.sequence;
                if (request_active && active_request.kind == CONTROL_REQUEST_ARM) finish_request(JM_OK);
            }
        }
    }
    if (++publication_divider >= g_motor_config.telemetry_divider) {
        publication_divider = 0U;
        (void)BSP_PWM_GetSafetyState(&safety);
        /* 逐项填充快照，避免编译器先把整块内存逐字节清零。 */
        motor_snapshot_t value;
        value.stamp = frame->stamp;
        value.state = state;
        value.mode = mode;
        value.faults = safety.faults;
        value.stop_epoch = safety.stop_epoch;
        value.applied_setpoint_sequence = applied_sequence;
        value.current_a = input.current.amperes;
        value.duty = stepped ? output.duty : neutral_duty;
        value.position = observed_position;
        value.velocity_rad_s = observed_velocity;
        value.id_a = stepped ? output.id_a : 0.0f;
        value.iq_a = stepped ? output.iq_a : 0.0f;
        value.id_target_a = stepped ? output.id_target_a : 0.0f;
        value.iq_target_a = stepped ? output.iq_target_a : 0.0f;
        value.bus = (bus_voltage_t){.volts = g_motor_config.motor.nominal_bus_voltage_v,
                                    .source = VOLTAGE_CONFIGURED_NOMINAL, .valid = true};
        value.encoder_age_us = entered_us - input.encoder.stamp.time_us;
        value.fast_loop_elapsed_us = BSP_TimeNowUs() - entered_us;
        value.adc_rejected_frames = rejected_frames;
        value.deadline_misses = deadline_misses;
        ControlExchange_PublishSnapshot(&value);
    }
    if (BSP_ControlWatchdog_Refresh() != JM_OK) trip(MOTOR_FAULT_DEADLINE);
}

#include "tasks_private.h"
#include "control_exchange.h"
#include "current_sense.h"
#include "motor_power.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); exit(1); \
} } while (0)

#ifndef TEST_ZERO_VALID
#define TEST_ZERO_VALID 0
#endif

/* 两个可执行测试分别覆盖默认零位无效和已对零的模拟配置，不修改固件配置。 */
const motor_control_config_t g_motor_config = {
    .fast_loop_hz = 20000U, .velocity_divider = 20U, .position_divider = 100U,
    .telemetry_divider = 20U, .arming_max_cycles = 4U, .duty_min = 0.15f, .duty_max = 0.85f,
    .motor = {.pole_pairs = 7U, .phase_resistance_ohm = 2.55f,
        .phase_inductance_h = 0.0009f, .nominal_bus_voltage_v = 12.0f,
        .encoder_direction = 1, .electrical_zero_valid = TEST_ZERO_VALID != 0},
    .limits = {.max_phase_current_a = 0.5f, .max_iq_a = 0.3f,
        .max_velocity_rad_s = 30.0f, .max_acceleration_rad_s2 = 20.0f,
        .encoder_max_age_us = 3000U, .command_timeout_us = 100000U, .host_timeout_us = 300000U},
    .id_pid = {.kp = 0.45f, .ki = 1275.0f, .integral_min = -6.0f,
        .integral_max = 6.0f, .output_min = -6.0f, .output_max = 6.0f},
    .iq_pid = {.kp = 0.45f, .ki = 1275.0f, .integral_min = -6.0f,
        .integral_max = 6.0f, .output_min = -6.0f, .output_max = 6.0f},
    .velocity_pid = {.kp = 0.02f, .ki = 0.1f, .integral_min = -0.3f,
        .integral_max = 0.3f, .output_min = -0.3f, .output_max = 0.3f},
    .position_pid = {.kp = 3.0f, .integral_min = -30.0f,
        .integral_max = 30.0f, .output_min = -30.0f, .output_max = 30.0f}
};

/* 仅替代硬件寄存器和时钟。快速状态机、交换区、算法、电流转换和功率设备使用真代码。 */
static uint32_t now_us, frame_sequence, request_sequence, target_sequence;
static uint32_t critical_depth, arm_calls, stage_calls, arm_updates;
static bsp_pwm_safety_state_t safety;
static phase_abc_t staged_duty;
static bool staged, stop_during_arm, stop_during_stage;
static jm_status_t stage_result;
static uint32_t phase_a_raw;

bsp_irq_key_t BSP_CriticalEnter(void)
{
    return critical_depth++;
}

void BSP_CriticalExit(bsp_irq_key_t key)
{
    CHECK(critical_depth == key + 1U);
    critical_depth = key;
}

uint32_t BSP_TimeNowUs(void) { return now_us; }
jm_status_t BSP_ControlWatchdog_Refresh(void) { return JM_OK; }

jm_status_t BSP_ADC_GetScale(bsp_adc_scale_t *scale)
{
    CHECK(scale != NULL);
    *scale = (bsp_adc_scale_t){4096U, 3.3f};
    return JM_OK;
}

jm_status_t BSP_PWM_GetConfig(bsp_pwm_config_t *config)
{
    CHECK(config != NULL);
    *config = (bsp_pwm_config_t){.carrier_hz = 20000U, .duty_min = 0.15f, .duty_max = 0.85f};
    return JM_OK;
}

jm_status_t BSP_PWM_GetSafetyState(bsp_pwm_safety_state_t *value)
{
    CHECK(value != NULL);
    *value = safety;
    return JM_OK;
}

jm_status_t BSP_PWM_Disarm(void)
{
    safety.armed = false;
    arm_updates = 0U;
    staged = false;
    return JM_OK;
}

void BSP_PWM_Trip(motor_faults_t faults)
{
    (void)BSP_PWM_Disarm();
    safety.latched_stop = true;
    safety.faults |= faults;
    ++safety.stop_epoch;
    safety.last_stop_us = now_us;
}

jm_status_t BSP_PWM_ClearFault(uint32_t epoch)
{
    if (epoch != safety.stop_epoch) return JM_STALE;
    if (safety.armed || arm_updates != 0U) return JM_BUSY;
    safety.latched_stop = false;
    safety.faults = 0U;
    return JM_OK;
}

jm_status_t BSP_PWM_StageDuty(const phase_abc_t *duty, uint32_t target)
{
    CHECK(duty != NULL);
    CHECK(isfinite(duty->a) && duty->a >= 0.15f && duty->a <= 0.85f);
    CHECK(isfinite(duty->b) && duty->b >= 0.15f && duty->b <= 0.85f);
    CHECK(isfinite(duty->c) && duty->c >= 0.15f && duty->c <= 0.85f);
    CHECK(target == frame_sequence + 1U);
    ++stage_calls;
    if (stop_during_stage) {
        stop_during_stage = false;
        BSP_PWM_Trip(MOTOR_FAULT_NONE);
    }
    if (stage_result != JM_OK) return stage_result;
    if (safety.latched_stop || safety.faults != 0U) return JM_FAULT;
    staged_duty = *duty;
    staged = true;
    return JM_OK;
}

jm_status_t BSP_PWM_Arm(uint32_t epoch)
{
    ++arm_calls;
    if (stop_during_arm) BSP_PWM_Trip(MOTOR_FAULT_NONE);
    if (epoch != safety.stop_epoch) return JM_STALE;
    if (safety.latched_stop || safety.faults != 0U) return JM_NOT_READY;
    CHECK(staged && stage_calls != 0U);
    CHECK(staged_duty.a == 0.5f && staged_duty.b == 0.5f && staged_duty.c == 0.5f);
    /* 模拟三个更新边界后才产生可用于闭环的完整采样窗口。 */
    arm_updates = 3U;
    return JM_OK;
}

static void tick(bool publish_encoder)
{
    now_us += 50U;
    ++frame_sequence;
    if (arm_updates != 0U && --arm_updates == 0U) safety.armed = true;
    if (publish_encoder) {
        const encoder_sample_t encoder = {.stamp = {frame_sequence, now_us},
            .mechanical_angle_rad = 0.0f, .valid = true};
        ControlExchange_PublishEncoder(&encoder);
    }
    const bsp_adc_frame_t frame = {.stamp = {frame_sequence, now_us},
        .raw = {phase_a_raw, 2048U, 2048U}, .completed_mask = MOTOR_PHASE_ALL_MASK,
        .window_valid_mask = safety.armed ? MOTOR_PHASE_ALL_MASK : 0U,
        .target_update_seq = frame_sequence + 1U, .commit_deadline_us = now_us + 20U};
    Tasks_ControlFastCallback(&frame, NULL);
}

static void initialize(void)
{
    now_us = 1000U;
    frame_sequence = request_sequence = target_sequence = 0U;
    arm_calls = stage_calls = arm_updates = critical_depth = 0U;
    phase_a_raw = 2048U;
    staged = stop_during_arm = stop_during_stage = false;
    stage_result = JM_OK;
    safety = (bsp_pwm_safety_state_t){.latched_stop = true, .stop_epoch = 1U};
    ControlExchange_Init();
    CHECK(MotorPower_Init() == JM_OK);
    CHECK(ControlFast_Init() == JM_OK);
    CHECK(!safety.armed && safety.latched_stop && !CurrentSense_IsCalibrated());
    tick(true);
}

static void submit(control_request_kind_t kind, uint32_t epoch, uint32_t expiry)
{
    const control_request_t request = {.request_id = ++request_sequence,
        .expected_stop_epoch = epoch, .expires_us = expiry,
        .kind = kind, .requested_mode = MOTOR_MODE_CURRENT};
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
}

static control_request_result_t result_after(unsigned maximum_ticks)
{
    control_request_result_t result;
    for (unsigned i = 0U; i < maximum_ticks; ++i) {
        tick(true);
        if (ControlExchange_TryTakeResult(&result) == JM_OK) {
            CHECK(result.request_id == request_sequence);
            return result;
        }
    }
    CHECK(false);
    return (control_request_result_t){0};
}

static control_request_result_t request(control_request_kind_t kind)
{
    submit(kind, safety.stop_epoch, now_us + 100000U);
    return result_after(APP_CURRENT_OFFSET_SAMPLES + 2U);
}

static void publish_target(void)
{
    const motor_setpoint_t target = {.sequence = ++target_sequence, .received_us = now_us,
        .published_us = now_us, .expected_stop_epoch = safety.stop_epoch,
        .mode = MOTOR_MODE_CURRENT, .iq_a = 0.1f};
    CHECK(ControlExchange_PublishSetpoint(&target) == JM_OK);
}

static void prepare_ready(void)
{
    initialize();
    CHECK(request(CONTROL_REQUEST_CLEAR_FAULT).result == JM_OK);
    CHECK(!safety.armed && !safety.latched_stop);
    control_request_result_t calibrated = request(CONTROL_REQUEST_CALIBRATE_CURRENT);
    CHECK(calibrated.result == JM_OK && calibrated.state == MOTOR_STATE_READY);
    CHECK(CurrentSense_IsCalibrated() && arm_calls == 0U);
    CHECK(request(CONTROL_REQUEST_SET_MODE).result == JM_OK);
    publish_target();
}

static void test_start_and_stop(void)
{
    prepare_ready();
    control_request_result_t armed = request(CONTROL_REQUEST_ARM);
    if (!TEST_ZERO_VALID) {
        CHECK(armed.result == JM_NOT_READY && !safety.armed && arm_calls == 0U && stage_calls == 0U);
        return;
    }
    CHECK(armed.result == JM_OK && armed.state == MOTOR_STATE_RUNNING && safety.armed);
    CHECK(arm_calls == 1U && stage_calls >= 4U);
    const uint32_t old_epoch = safety.stop_epoch;
    Tasks_RequestStop(MOTOR_FAULT_NONE);
    CHECK(!safety.armed && safety.latched_stop && safety.stop_epoch == old_epoch + 1U);
    submit(CONTROL_REQUEST_CLEAR_FAULT, old_epoch, now_us + 10000U);
    CHECK(result_after(1U).result == JM_STALE);
    CHECK(safety.latched_stop);
    CHECK(request(CONTROL_REQUEST_CLEAR_FAULT).result == JM_OK);
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_NOT_READY);
    CHECK(!safety.armed && arm_calls == 1U);
    publish_target();
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_OK);
    ControlFast_Watchdog(NULL);
    CHECK(!safety.armed && safety.latched_stop && (safety.faults & MOTOR_FAULT_DEADLINE) != 0U);
    const uint32_t fault_epoch = safety.stop_epoch;
    ControlFast_Watchdog(NULL);
    CHECK(safety.stop_epoch == fault_epoch);
}

static void test_request_timeouts(void)
{
    initialize();
    submit(CONTROL_REQUEST_CLEAR_FAULT, safety.stop_epoch, now_us);
    CHECK(result_after(1U).result == JM_TIMEOUT && safety.latched_stop);
    CHECK(request(CONTROL_REQUEST_CLEAR_FAULT).result == JM_OK);
    submit(CONTROL_REQUEST_CALIBRATE_CURRENT, safety.stop_epoch, now_us + 100U);
    control_request_result_t result = result_after(3U);
    CHECK(result.result == JM_TIMEOUT && result.state == MOTOR_STATE_UNCALIBRATED);
    CHECK(!CurrentSense_IsCalibrated() && !safety.armed);
}

static void test_lost_angle_prevents_arm(void)
{
    prepare_ready();
    for (unsigned i = 0U; i < 80U; ++i) tick(false);
    publish_target();
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_NOT_READY);
    CHECK(arm_calls == 0U && !safety.armed && stage_calls == 0U);
}

static void test_stop_during_arm_and_commit_failure(void)
{
    if (!TEST_ZERO_VALID) return;
    prepare_ready();
    stop_during_arm = true;
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_STALE);
    CHECK(!safety.armed && safety.latched_stop && arm_updates == 0U);
    prepare_ready();
    stage_result = JM_DEADLINE_MISSED;
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_FAULT);
    CHECK(!safety.armed && arm_calls == 0U && (safety.faults & MOTOR_FAULT_DEADLINE) != 0U);
    prepare_ready();
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_OK);
    phase_a_raw = 2400U;
    tick(true);
    CHECK(!safety.armed && (safety.faults & MOTOR_FAULT_CURRENT) != 0U);
}

static void test_stop_at_commit_boundary(void)
{
    if (!TEST_ZERO_VALID) return;
    prepare_ready();
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_OK);
    const uint32_t previous_epoch = safety.stop_epoch;
    stop_during_stage = true;
    tick(true);
    CHECK(!safety.armed && safety.latched_stop && safety.faults == MOTOR_FAULT_NONE);
    CHECK(safety.stop_epoch == previous_epoch + 1U);
    CHECK(request(CONTROL_REQUEST_CLEAR_FAULT).result == JM_OK);
    publish_target();
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_OK);

    /* 同一停止代次内的真正提交截止失败仍必须形成故障。 */
    stage_result = JM_DEADLINE_MISSED;
    tick(true);
    CHECK(!safety.armed && (safety.faults & MOTOR_FAULT_DEADLINE) != 0U);

    prepare_ready();
    stop_during_stage = true;
    CHECK(request(CONTROL_REQUEST_ARM).result == JM_STALE);
    CHECK(arm_calls == 0U && !safety.armed && safety.faults == MOTOR_FAULT_NONE);

    prepare_ready();
    submit(CONTROL_REQUEST_ARM, safety.stop_epoch, now_us + 10000U);
    tick(true);
    CHECK(arm_updates == 3U && arm_calls == 1U);
    stop_during_stage = true;
    CHECK(result_after(1U).result == JM_STALE);
    CHECK(!safety.armed && safety.faults == MOTOR_FAULT_NONE && arm_updates == 0U);
}

static void test_fast_loop_timing(void)
{
    initialize();
    CHECK(g_fast_loop_timing.sample_count == 0U && g_fast_loop_timing.average_us == 0U);
    /* 窗口平均值四舍五入；全局峰值和超周期次数跨窗口保留。 */
    Tasks_RecordFastLoopTime(49U);
    Tasks_RecordFastLoopTime(50U);
    Tasks_RecordFastLoopTime(51U);
    CHECK(g_fast_loop_timing.overrun_count == 2U && g_fast_loop_timing.max_us == 51U);
    for (unsigned i = 3U; i < 1023U; ++i) Tasks_RecordFastLoopTime(10U);
    CHECK(g_fast_loop_timing.average_us == 0U);
    Tasks_RecordFastLoopTime(10U);
    CHECK(g_fast_loop_timing.sample_count == 1024U && g_fast_loop_timing.average_us == 10U);
    for (unsigned i = 0U; i < 1024U; ++i) Tasks_RecordFastLoopTime(21U + (i & 1U));
    CHECK(g_fast_loop_timing.average_us == 22U && g_fast_loop_timing.last_us == 22U);
    CHECK(g_fast_loop_timing.max_us == 51U && g_fast_loop_timing.overrun_count == 2U);

    /* 极端长样本不能使求和溢出；累计计数饱和后，窗口仍正常更新。 */
    for (unsigned i = 0U; i < 1024U; ++i) Tasks_RecordFastLoopTime(UINT32_MAX);
    CHECK(g_fast_loop_timing.average_us == UINT32_MAX && g_fast_loop_timing.max_us == UINT32_MAX);
    g_fast_loop_timing.sample_count = UINT32_MAX;
    g_fast_loop_timing.overrun_count = UINT32_MAX;
    for (unsigned i = 0U; i < 1024U; ++i) Tasks_RecordFastLoopTime(60U);
    CHECK(g_fast_loop_timing.sample_count == UINT32_MAX && g_fast_loop_timing.overrun_count == UINT32_MAX);
    CHECK(g_fast_loop_timing.average_us == 60U);
    initialize();
    CHECK(g_fast_loop_timing.last_us == 0U && g_fast_loop_timing.average_us == 0U &&
          g_fast_loop_timing.max_us == 0U && g_fast_loop_timing.overrun_count == 0U &&
          g_fast_loop_timing.sample_count == 0U);
}

int main(void)
{
    test_fast_loop_timing();
    test_start_and_stop();
    test_request_timeouts();
    test_lost_angle_prevents_arm();
    test_stop_during_arm_and_commit_failure();
    test_stop_at_commit_boundary();
    CHECK(critical_depth == 0U);
    puts(TEST_ZERO_VALID ? "control-fast simulated commissioned tests passed"
                        : "control-fast default uncommissioned tests passed");
    return 0;
}

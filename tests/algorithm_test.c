#include "bsp_cordic.h"
#include "bsp_crc.h"
#include "bsp_fmac.h"
#include "current_sense.h"
#include "motor_control.h"
#include "pid.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define TWO_PI_F 6.28318530717958647692f
#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); exit(1); \
} } while (0)

static void check_close(float actual, float expected, float tolerance)
{
    CHECK(isfinite(actual));
    CHECK(fabsf(actual - expected) <= tolerance);
}

static motor_control_config_t test_configuration(void)
{
    const pid_parameters_t current = {.kp = 0.45f, .ki = 1275.0f,
        .integral_min = -6.0f, .integral_max = 6.0f, .output_min = -6.0f, .output_max = 6.0f};
    motor_control_config_t result = {
        .fast_loop_hz = 20000U, .velocity_divider = 20U,
        .position_divider = 100U, .telemetry_divider = 20U, .arming_max_cycles = 4U,
        .duty_min = 0.15f, .duty_max = 0.85f,
        .motor = {.pole_pairs = 7U, .phase_resistance_ohm = 2.55f,
            .phase_inductance_h = 0.0009f, .flux_linkage_wb = 0.0035f,
            .nominal_bus_voltage_v = 12.0f, .encoder_direction = 1,
            .electrical_zero_rad = 0.0f, .electrical_zero_valid = true},
        .limits = {.max_phase_current_a = 0.5f, .max_iq_a = 0.3f,
            .max_velocity_rad_s = 30.0f, .max_acceleration_rad_s2 = 20.0f,
            .encoder_max_age_us = 3000U, .command_timeout_us = 100000U,
            .host_timeout_us = 300000U},
        .velocity_pid = {.kp = 0.02f, .ki = 0.1f, .integral_min = -0.3f,
            .integral_max = 0.3f, .output_min = -0.3f, .output_max = 0.3f},
        .position_pid = {.kp = 3.0f, .integral_min = -30.0f, .integral_max = 30.0f,
            .output_min = -30.0f, .output_max = 30.0f}
    };
    result.id_pid = current;
    result.iq_pid = current;
    return result;
}

static void test_crc(void)
{
    static const uint8_t input[] = "123456789";
    const bsp_crc_spec_t vectors[] = {
        {32U, UINT32_C(0x04c11db7), UINT32_MAX, true, true, UINT32_MAX},
        {16U, UINT32_C(0x1021), UINT32_C(0xffff), false, false, 0U},
        {16U, UINT32_C(0x8005), UINT32_C(0xffff), true, true, 0U},
        {8U, UINT32_C(0x07), 0U, false, false, 0U}
    };
    const uint32_t expected[] = {UINT32_C(0xcbf43926), UINT32_C(0x29b1),
                                 UINT32_C(0x4b37), UINT32_C(0xf4)};
    CHECK(BSP_CRC_Init() == JM_OK);
    for (unsigned int i = 0; i < 4U; ++i) {
        uint32_t actual = 0U;
        CHECK(BSP_CRC_Calculate(&vectors[i], input, sizeof(input) - 1U, &actual) == JM_OK);
        CHECK(actual == expected[i]);
    }
    uint32_t empty;
    CHECK(BSP_CRC_Calculate(&vectors[0], NULL, 0U, &empty) == JM_OK && empty == 0U);
    bsp_crc_spec_t invalid = vectors[0];
    invalid.width = 7U;
    CHECK(BSP_CRC_Calculate(&invalid, input, 9U, &empty) == JM_UNSUPPORTED);
}

static void test_fir(void)
{
    const int16_t taps[] = {8192, 16384};
    int16_t output;
    CHECK(BSP_FMAC_FirQ15_Init(taps, 2U) == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(10000, &output) == JM_OK && output == 2500);
    CHECK(BSP_FMAC_FirQ15_Process(0, &output) == JM_OK && output == 5000);
    CHECK(BSP_FMAC_FirQ15_Process(0, &output) == JM_OK && output == 0);
    const int16_t half = 16384;
    CHECK(BSP_FMAC_FirQ15_Init(&half, 1U) == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(1, &output) == JM_OK && output == 1);
    CHECK(BSP_FMAC_FirQ15_Process(-1, &output) == JM_OK && output == -1);
    const int16_t saturating[] = {32767, 32767};
    CHECK(BSP_FMAC_FirQ15_Init(saturating, 2U) == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(32767, &output) == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(32767, &output) == JM_OK && output == 32767);
    CHECK(BSP_FMAC_FirQ15_Reset() == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(-32768, &output) == JM_OK);
    CHECK(BSP_FMAC_FirQ15_Process(-32768, &output) == JM_OK && output == -32768);
}

static void test_pid(void)
{
    const pid_parameters_t p = {.kp = 1.0f, .ki = 1.0f,
        .integral_min = -1.0f, .integral_max = 1.0f, .output_min = -1.0f, .output_max = 1.0f};
    pid_state_t state;
    PID_Reset(&state);
    float output;
    for (unsigned int i = 0U; i < 100U; ++i) {
        CHECK(PID_Step(&state, &p, 10.0f, 0.0f, 0.01f, &output) == JM_OK);
        check_close(output, 1.0f, 1.0e-6f);
    }
    check_close(state.integrator, 0.0f, 1.0e-6f);
    CHECK(PID_Step(&state, &p, 0.0f, 0.0f, 0.01f, &output) == JM_OK);
    check_close(output, 0.0f, 1.0e-6f);
    CHECK(PID_Step(&state, &p, 0.1f, 0.0f, 0.1f, &output) == JM_OK);
    check_close(output, 0.11f, 1.0e-6f);
    CHECK(PID_TrackAppliedOutput(&state, &p, 0.11f, 0.0f, 10.0f, 0.1f) == JM_OK);
    check_close(state.integrator, -0.1f, 1.0e-6f);

    /* 候选输出超过下限时冻结积分，最终输出按旧积分重算。 */
    CHECK(PID_Step(&state, &p, -0.8f, 0.0f, 0.5f, &output) == JM_OK);
    check_close(state.integrator, -0.1f, 1.0e-6f);
    check_close(output, -0.9f, 1.0e-6f);

    /* 候选积分刚好抵消，冻结积分后重算却溢出，也必须保持原状态。 */
    pid_parameters_t extreme = {.kp = 0.0f, .ki = FLT_MAX, .kd = FLT_MAX * 0.5f,
        .integral_min = -FLT_MAX, .integral_max = FLT_MAX,
        .output_min = -FLT_MAX, .output_max = -FLT_MAX * 0.75f};
    pid_state_t old = {.integrator = -FLT_MAX, .initialized = true};
    CHECK(PID_Step(&old, &extreme, 2.0f, 1.0f, 1.0f, &output) == JM_INVALID_ARGUMENT);
    CHECK(old.integrator == -FLT_MAX && old.previous_measurement == 0.0f);
    CHECK(PID_TrackAppliedOutput(&state, &p, -0.9f, 0.0f, 10.0f, 0.5f) == JM_OK);
    check_close(state.integrator, 0.8f, 1.0e-6f);

    /* 非法配置和运算溢出都不能改写上一次的有效状态。 */
    pid_parameters_t invalid = p;
    invalid.kd = NAN;
    CHECK(PID_Step(&state, &invalid, 0.0f, 0.0f, 0.01f, &output) == JM_INVALID_ARGUMENT);
    CHECK(PID_TrackAppliedOutput(&state, &invalid, 0.0f, 0.0f, 1.0f, 0.1f) == JM_INVALID_ARGUMENT);
    CHECK(PID_Step(&state, &p, FLT_MAX, -FLT_MAX, 0.01f, &output) == JM_INVALID_ARGUMENT);
    CHECK(PID_TrackAppliedOutput(&state, &p, -FLT_MAX, FLT_MAX, 1.0f, 0.1f) == JM_INVALID_ARGUMENT);
    CHECK(PID_Step(&state, &p, NAN, 0.0f, 0.01f, &output) == JM_INVALID_ARGUMENT);
    CHECK(PID_Step(&state, &p, 0.0f, 0.0f, 0.0f, &output) == JM_INVALID_ARGUMENT);
    check_close(state.integrator, 0.8f, 1.0e-6f);
    check_close(state.previous_measurement, 0.0f, 1.0e-6f);
    check_close(output, -0.9f, 1.0e-6f);
}

static void test_transforms_and_svpwm(void)
{
    phase_abc_t abc = {1.0f, -0.5f, -0.5f};
    alpha_beta_t ab, inverse, applied;
    MotorMath_Clarke(&abc, &ab);
    check_close(ab.alpha, 1.0f, 1.0e-6f);
    check_close(ab.beta, 0.0f, 1.0e-6f);
    dq_t dq;
    MotorMath_Park(&ab, 1.0f, 0.0f, &dq);
    check_close(dq.d, 0.0f, 1.0e-6f);
    check_close(dq.q, -1.0f, 1.0e-6f);
    MotorMath_InversePark(&dq, 1.0f, 0.0f, &inverse);
    check_close(inverse.alpha, ab.alpha, 1.0e-6f);
    phase_abc_t duty;
    CHECK(MotorMath_Svpwm(&ab, 12.0f, 0.15f, 0.85f, &duty, &applied) == JM_OK);
    check_close(duty.a, 0.5625f, 1.0e-6f);
    check_close(duty.b, 0.4375f, 1.0e-6f);
    check_close(duty.c, 0.4375f, 1.0e-6f);
    check_close(applied.alpha, 1.0f, 1.0e-6f);
    ab = (alpha_beta_t){100.0f, 50.0f};
    CHECK(MotorMath_Svpwm(&ab, 12.0f, 0.15f, 0.85f, &duty, &applied) == JM_OK);
    CHECK(duty.a >= 0.15f && duty.a <= 0.85f && duty.b >= 0.15f && duty.b <= 0.85f
          && duty.c >= 0.15f && duty.c <= 0.85f);
    check_close(applied.alpha / applied.beta, 2.0f, 3.0e-6f);
    ab = (alpha_beta_t){-6.0f, 0.0f};
    CHECK(MotorMath_Svpwm(&ab, 12.0f, 0.2f, 0.8f, &duty, &applied) == JM_OK);
    check_close(duty.a, 0.2f, 1.0e-6f);
    check_close(duty.b, 0.8f, 1.0e-6f);
    check_close(duty.c, 0.8f, 1.0e-6f);
    check_close(applied.alpha, -4.8f, 1.0e-6f);
    ab.alpha = FLT_MAX;
    CHECK(MotorMath_Svpwm(&ab, 12.0f, 0.15f, 0.85f, &duty, &applied) == JM_INVALID_ARGUMENT);
    ab.alpha = NAN;
    CHECK(MotorMath_Svpwm(&ab, 12.0f, 0.15f, 0.85f, &duty, &applied) == JM_INVALID_ARGUMENT);
    CHECK(BSP_CORDIC_Init() == JM_OK);
    for (int i = -100; i <= 100; ++i) {
        const float angle = (float)i * (PI_F / 100.0f);
        float sine, cosine;
        CHECK(BSP_CORDIC_SinCosRad(angle, &sine, &cosine) == JM_OK);
        check_close(sine, sinf(angle), BSP_CORDIC_MAX_ABS_ERROR);
        check_close(cosine, cosf(angle), BSP_CORDIC_MAX_ABS_ERROR);
    }
}

static void test_current_sense(void)
{
    const current_sense_config_t config = {
        .adc_reference_v = 3.3f, .adc_full_scale_count = 4096U,
        .shunt_ohm = {0.01f, 0.01f, 0.01f}, .amplifier_gain = {30.0f, 30.0f, 30.0f},
        .current_sign = {1, -1, 1}, .offset_sample_count = 4U,
        .max_offset_stddev_counts = 2.0f, .offset_min_counts = 1900.0f, .offset_max_counts = 2200.0f
    };
    CHECK(CurrentSense_Init(&config) == JM_OK);
    CHECK(CurrentSense_BeginCalibration() == JM_OK);
    bsp_adc_frame_t frame = {.raw = {2048U, 2050U, 2046U}, .completed_mask = MOTOR_PHASE_ALL_MASK};
    for (uint32_t i = 0U; i < 4U; ++i) {
        frame.stamp.sequence = i;
        CHECK(CurrentSense_PushCalibration(&frame) == (i == 3U ? JM_OK : JM_NOT_READY));
    }
    CHECK(CurrentSense_IsCalibrated());
    frame.raw[0] += 100U;
    frame.raw[1] += 100U;
    frame.raw[2] -= 100U;
    frame.window_valid_mask = MOTOR_PHASE_ALL_MASK;
    current_sample_t sample;
    CHECK(CurrentSense_Convert(&frame, &sample) == JM_OK);
    const float expected = 100.0f * 3.3f / 4096.0f / 0.3f;
    check_close(sample.amperes.a, expected, 1.0e-6f);
    check_close(sample.amperes.b, -expected, 1.0e-6f);
    check_close(sample.amperes.c, -expected, 1.0e-6f);
    frame.window_valid_mask = 0U;
    CHECK(CurrentSense_Convert(&frame, &sample) == JM_NOT_READY && sample.valid_mask == 0U);
    CHECK(CurrentSense_BeginCalibration() == JM_OK);
    CHECK(CurrentSense_PushCalibration(&frame) == JM_NOT_READY);
    CHECK(CurrentSense_PushCalibration(&frame) == JM_STALE);
    CHECK(!CurrentSense_IsCalibrated());
}

static motor_control_input_t test_input(uint32_t sequence, uint32_t time_us)
{
    const sample_stamp_t stamp = {sequence, time_us};
    motor_control_input_t input = {.stamp = stamp,
        .current = {.stamp = stamp, .valid_mask = MOTOR_PHASE_ALL_MASK, .calibrated = true},
        .encoder = {.stamp = stamp, .mechanical_angle_rad = 0.0f, .valid = true},
        .bus = {.volts = 12.0f, .source = VOLTAGE_CONFIGURED_NOMINAL, .valid = true},
        .dt_s = 1.0f / 20000.0f};
    return input;
}

static void test_motor_controller(void)
{
    motor_control_config_t config = test_configuration();
    const motor_math_ops_t math = {.sincos_rad = BSP_CORDIC_SinCosRad};
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_CURRENT) == JM_OK);
    motor_control_input_t input = test_input(1U, 1000U);
    motor_setpoint_t command = {.mode = MOTOR_MODE_CURRENT, .iq_a = 0.1f, .received_us = 1000U};
    motor_control_output_t output;
    CHECK(MotorControl_Step(&input, &command, &output) == JM_OK && output.valid);
    CHECK(output.duty.b > output.duty.c);
    check_close(output.iq_target_a, 0.1f, 1.0e-6f);
    input = test_input(2U, 1050U);
    input.current.amperes.a = 1.0f;
    CHECK(MotorControl_Step(&input, &command, &output) == JM_FAULT);
    CHECK(!output.valid && output.faults == MOTOR_FAULT_CURRENT);

    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    motor_position_t position;
    float velocity;
    encoder_sample_t encoder = {.stamp = {1U, 1000U}, .mechanical_angle_rad = TWO_PI_F - 0.001f, .valid = true};
    CHECK(MotorControl_ObserveEncoder(&encoder, 1000U, &position, &velocity) == JM_OK);
    encoder.stamp = (sample_stamp_t){2U, 2000U};
    encoder.mechanical_angle_rad = 0.001f;
    CHECK(MotorControl_ObserveEncoder(&encoder, 2000U, &position, &velocity) == JM_OK);
    CHECK(position.turns == 1);
    MotorControl_Reset();
    CHECK(MotorControl_ObserveEncoder(&encoder, 2050U, &position, &velocity) == JM_OK);
    CHECK(position.turns == 1);
    CHECK(MotorControl_ObserveEncoder(&encoder, 6000U, &position, &velocity) == JM_STALE);

    config.motor.electrical_zero_valid = false;
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_CURRENT) == JM_OK);
    input = test_input(1U, 1000U);
    CHECK(MotorControl_Step(&input, &command, &output) == JM_NOT_READY);
    CHECK(!output.valid && output.faults == MOTOR_FAULT_CONFIGURATION);

    config.motor.electrical_zero_valid = true;
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_CURRENT) == JM_OK);
    input = test_input(1U, 1000000U);
    CHECK(MotorControl_Step(&input, &command, &output) == JM_INVALID_ARGUMENT);
    CHECK(!output.valid && output.faults == MOTOR_FAULT_COMM_TIMEOUT);

    /* 静止反馈下验证速度环分频保持与加速度限制，不把仿真当作实机调参。 */
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_VELOCITY) == JM_OK);
    command = (motor_setpoint_t){.mode = MOTOR_MODE_VELOCITY,
        .velocity_rad_s = 10.0f, .received_us = 1000U};
    float first_iq = 0.0f;
    for (uint32_t i = 0U; i <= 20U; ++i) {
        input = test_input(i + 1U, 1000U + i * 50U);
        CHECK(MotorControl_Step(&input, &command, &output) == JM_OK);
        if (i == 0U) {
            first_iq = output.iq_target_a;
            check_close(first_iq, 0.0000201f, 1.0e-9f);
        } else if (i < 20U) {
            check_close(output.iq_target_a, first_iq, 1.0e-9f);
        } else {
            CHECK(output.iq_target_a > first_iq && output.iq_target_a < 0.001f);
        }
    }
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_POSITION) == JM_OK);
    command = (motor_setpoint_t){.mode = MOTOR_MODE_POSITION,
        .position = {-1, TWO_PI_F - 1.0f}, .received_us = 1000U};
    input = test_input(1U, 1000U);
    CHECK(MotorControl_Step(&input, &command, &output) == JM_OK);
    CHECK(output.iq_target_a < 0.0f && output.duty.b < output.duty.c);

    /* 打开位置积分后必须走完整的 PI 分支。纯积分也能推动速度目标变化。 */
    config.position_pid.kp = 0.0f;
    config.position_pid.ki = 1.0f;
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_POSITION) == JM_OK);
    CHECK(MotorControl_Step(&input, &command, &output) == JM_OK && output.iq_target_a < 0.0f);

    /* 归一化覆盖正负角、整数圈和超过八圈的回退路径。 */
    command = (motor_setpoint_t){.mode = MOTOR_MODE_CURRENT, .received_us = 1000U};
    for (int i = -40; i <= 40; ++i) {
        float angle = (float)i * (TWO_PI_F / 4.0f);
        config.motor.electrical_zero_rad = -angle;
        CHECK(MotorControl_Init(&config, &math) == JM_OK);
        CHECK(MotorControl_SetMode(MOTOR_MODE_CURRENT) == JM_OK);
        CHECK(MotorControl_Step(&input, &command, &output) == JM_OK);
        float expected = fmodf(angle, TWO_PI_F);
        if (expected < 0.0f) expected += TWO_PI_F;
        check_close(output.electrical_angle_rad, expected >= TWO_PI_F ? 0.0f : expected, 1.0e-6f);
    }
    command.feedforward_iq_a = NAN;
    input = test_input(2U, 1050U);
    CHECK(MotorControl_Step(&input, &command, &output) == JM_INVALID_ARGUMENT);
    CHECK(!output.valid && output.faults == MOTOR_FAULT_COMM_TIMEOUT && output.duty.a == 0.0f);
    config = test_configuration();

    /* 反转编码器方向同时影响位置和速度，电角度使用七极对映射。 */
    config.motor.encoder_direction = -1;
    CHECK(MotorControl_Init(&config, &math) == JM_OK);
    CHECK(MotorControl_SetMode(MOTOR_MODE_CURRENT) == JM_OK);
    command = (motor_setpoint_t){.mode = MOTOR_MODE_CURRENT, .received_us = 1000U};
    input = test_input(1U, 1000U);
    input.encoder.mechanical_angle_rad = 0.2f;
    CHECK(MotorControl_Step(&input, &command, &output) == JM_OK);
    check_close(output.electrical_angle_rad, TWO_PI_F - 1.4f, 4.0e-6f);
    input = test_input(2U, 1050U);
    input.encoder.mechanical_angle_rad = 0.201f;
    CHECK(MotorControl_Step(&input, &command, &output) == JM_OK);
    CHECK(output.velocity_rad_s < 0.0f);
}

int main(void)
{
    test_crc();
    test_fir();
    test_pid();
    test_transforms_and_svpwm();
    test_current_sense();
    test_motor_controller();
    puts("algorithm/current-sense/CRC/FIR tests passed");
    return 0;
}

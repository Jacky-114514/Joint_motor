#include "motor_control.h"
#include "motor_transforms.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define PI_F 3.14159265358979323846f
#define TWO_PI_F 6.28318530717958647692f
#define SPEED_FILTER_TAU_S 0.0016f

typedef struct {
    pid_state_t id, iq, velocity, position_pid;
    motor_position_t position;
    encoder_sample_t last_encoder;
    uint32_t last_control_sequence;
    uint16_t velocity_ticks, position_ticks;
    float velocity_rad_s;
    float velocity_goal;
    float velocity_reference;
    float iq_reference;
    bool encoder_seen;
    bool control_seen;
} controller_state_t;

static motor_control_config_t configuration;
static motor_math_ops_t operations;
static controller_state_t state;
static motor_mode_t active_mode = MOTOR_MODE_DISABLED;
static bool initialized;

static pid_parameters_t position_pi;
static bool position_p_only;
static float phase_limit_squared, iq_limit_squared;

static float wrap_positive(float radians)
{
    /* 七对极电机一机械圈对应七个电周期。按 4、2、1 圈依次扣除，避免逐圈循环。
     * 二的幂次缩放是精确的，减法两侧最多相差一倍。超出范围仍走通用取余。 */
    float value = fabsf(radians);
    if (value >= 8.0f * TWO_PI_F) {
        value = fmodf(value, TWO_PI_F);
    } else {
        if (value >= 4.0f * TWO_PI_F) value -= 4.0f * TWO_PI_F;
        if (value >= 2.0f * TWO_PI_F) value -= 2.0f * TWO_PI_F;
        if (value >= TWO_PI_F) value -= TWO_PI_F;
    }
    if (radians >= 0.0f) return value;
    value = TWO_PI_F - value;
    return value >= TWO_PI_F ? 0.0f : value;
}

static bool configuration_valid(const motor_control_config_t *c)
{
    if (c == NULL || c->fast_loop_hz == 0U || c->fast_loop_hz > 100000U
        || c->velocity_divider == 0U || c->position_divider == 0U
        || c->telemetry_divider == 0U || c->arming_max_cycles == 0U
        || !isfinite(c->duty_min) || !isfinite(c->duty_max)
        || c->duty_min < 0.0f || c->duty_max > 1.0f || c->duty_min >= c->duty_max
        || c->motor.pole_pairs == 0U
        || (c->motor.encoder_direction != 1 && c->motor.encoder_direction != -1)
        || !isfinite(c->motor.electrical_zero_rad)
        || !isfinite(c->motor.phase_resistance_ohm) || c->motor.phase_resistance_ohm <= 0.0f
        || !isfinite(c->motor.phase_inductance_h) || c->motor.phase_inductance_h <= 0.0f
        || !isfinite(c->motor.flux_linkage_wb) || c->motor.flux_linkage_wb < 0.0f
        || !isfinite(c->motor.nominal_bus_voltage_v) || c->motor.nominal_bus_voltage_v <= 0.0f
        || !isfinite(c->limits.max_phase_current_a) || c->limits.max_phase_current_a <= 0.0f
        || !isfinite(c->limits.max_iq_a) || c->limits.max_iq_a <= 0.0f
        || c->limits.max_iq_a > c->limits.max_phase_current_a
        || !isfinite(c->limits.max_velocity_rad_s) || c->limits.max_velocity_rad_s <= 0.0f
        || !isfinite(c->limits.max_acceleration_rad_s2) || c->limits.max_acceleration_rad_s2 <= 0.0f
        || c->limits.encoder_max_age_us == 0U || c->limits.encoder_max_age_us >= UINT32_C(0x80000000)
        || c->limits.command_timeout_us == 0U || c->limits.command_timeout_us >= UINT32_C(0x80000000)
        || c->limits.host_timeout_us == 0U || c->limits.host_timeout_us >= UINT32_C(0x80000000)) {
        return false;
    }
    /* 最大合法漏采时间内，单圈编码器仍必须能无歧义解包。 */
    if (c->limits.max_velocity_rad_s * (float)c->limits.encoder_max_age_us * 1.0e-6f >= PI_F
        || !isfinite(c->limits.max_phase_current_a * c->limits.max_phase_current_a)
        || !isfinite(c->limits.max_acceleration_rad_s2 / (float)c->fast_loop_hz)) {
        return false;
    }
    return PID_ParametersValid(&c->id_pid) && PID_ParametersValid(&c->iq_pid)
        && PID_ParametersValid(&c->velocity_pid) && PID_ParametersValid(&c->position_pid);
}

jm_status_t MotorControl_Init(const motor_control_config_t *config,
                             const motor_math_ops_t *math)
{
    initialized = false;
    active_mode = MOTOR_MODE_DISABLED;
    memset(&state, 0, sizeof(state));
    if (!configuration_valid(config) || math == NULL || math->sincos_rad == NULL) {
        return JM_INVALID_ARGUMENT;
    }
    configuration = *config;
    /* 位置环的微分项用实测速度单独计算，PI 参数只需准备一次。 */
    position_pi = config->position_pid;
    position_pi.kd = 0.0f;
    /* 纯比例且输出不会再被速度上限裁剪时，积分和回算始终为零。 */
    position_p_only = position_pi.ki == 0.0f && config->position_pid.kd == 0.0f
        && position_pi.integral_min <= 0.0f && position_pi.integral_max >= 0.0f
        && position_pi.output_min >= -config->limits.max_velocity_rad_s
        && position_pi.output_max <= config->limits.max_velocity_rad_s;
    phase_limit_squared = config->limits.max_phase_current_a * config->limits.max_phase_current_a;
    iq_limit_squared = config->limits.max_iq_a * config->limits.max_iq_a;
    operations = *math;
    initialized = true;
    return JM_OK;
}

void MotorControl_Reset(void)
{
    /* 停机及切模式不能丢失多圈位置；只清控制状态，不清编码器跟踪。 */
    const motor_position_t position = state.position;
    const encoder_sample_t encoder = state.last_encoder;
    const float velocity = state.velocity_rad_s;
    const bool encoder_seen = state.encoder_seen;
    memset(&state, 0, sizeof(state));
    state.position = position;
    state.last_encoder = encoder;
    state.velocity_rad_s = velocity;
    state.velocity_reference = velocity;
    state.encoder_seen = encoder_seen;
}

jm_status_t MotorControl_SetMode(motor_mode_t mode)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    if ((uint32_t)mode > (uint32_t)MOTOR_MODE_POSITION) {
        return JM_INVALID_ARGUMENT;
    }
    if (active_mode != mode) {
        MotorControl_Reset();
        active_mode = mode;
    }
    return JM_OK;
}

static jm_status_t reject(motor_control_output_t *output, motor_faults_t fault,
                          jm_status_t status)
{
    /* 失败时清掉控制量，仅保留本次已得到的位置和速度。 */
    *output = (motor_control_output_t){.position = output->position,
                                       .velocity_rad_s = output->velocity_rad_s, .faults = fault};
    return status;
}

static jm_status_t update_encoder(const encoder_sample_t *encoder, uint32_t now_us)
{
    const uint32_t age = now_us - encoder->stamp.time_us;
    if (!encoder->valid || !(encoder->mechanical_angle_rad >= 0.0f
                            && encoder->mechanical_angle_rad < TWO_PI_F)
        || age > configuration.limits.encoder_max_age_us
        || encoder->acquisition_us > configuration.limits.encoder_max_age_us) {
        return JM_STALE;
    }
    /* 观察和控制可能读到同一帧。先校验时效和内容，再复用已跟踪的位置。 */
    if (state.encoder_seen && encoder->stamp.sequence == state.last_encoder.stamp.sequence) {
        return encoder->stamp.time_us == state.last_encoder.stamp.time_us
            && encoder->mechanical_angle_rad == state.last_encoder.mechanical_angle_rad
            ? JM_OK : JM_STALE;
    }
    float directed_angle = encoder->mechanical_angle_rad;
    if (configuration.motor.encoder_direction < 0) {
        directed_angle = TWO_PI_F - directed_angle;
        if (directed_angle >= TWO_PI_F) directed_angle = 0.0f;
    }
    if (!state.encoder_seen) {
        state.position = (motor_position_t){0, directed_angle};
        state.last_encoder = *encoder;
        state.encoder_seen = true;
        return JM_OK;
    }
    const uint32_t sequence_delta = encoder->stamp.sequence - state.last_encoder.stamp.sequence;
    const uint32_t elapsed_us = encoder->stamp.time_us - state.last_encoder.stamp.time_us;
    if (sequence_delta >= UINT32_C(0x80000000) || elapsed_us == 0U
        || elapsed_us > configuration.limits.encoder_max_age_us) {
        return JM_STALE;
    }
    const float elapsed_s = (float)elapsed_us * 1.0e-6f;
    float delta = directed_angle - state.position.angle_rad;
    int32_t turn_change = 0;
    if (delta > PI_F) {
        delta -= TWO_PI_F;
        turn_change = -1;
    } else if (delta < -PI_F) {
        delta += TWO_PI_F;
        turn_change = 1;
    }
    /* 为量化噪声留出约数个编码器计数的余量，但拒绝明显跳变和超速。 */
    if (fabsf(delta) > configuration.limits.max_velocity_rad_s * elapsed_s * 1.25f + 0.003f
        || (turn_change > 0 && state.position.turns == INT32_MAX)
        || (turn_change < 0 && state.position.turns == INT32_MIN)) {
        return JM_FAULT;
    }
    const float measured_velocity = delta / elapsed_s;
    const float filter_gain = elapsed_s / (SPEED_FILTER_TAU_S + elapsed_s);
    state.velocity_rad_s += filter_gain * (measured_velocity - state.velocity_rad_s);
    state.position.turns += turn_change;
    state.position.angle_rad = directed_angle;
    state.last_encoder = *encoder;
    return JM_OK;
}

static bool setpoint_valid(const motor_setpoint_t *setpoint, uint32_t now_us)
{
    return setpoint != NULL && setpoint->mode == active_mode
        /* 上限已校验为有限数，正向范围判断也会拒绝 NaN 和无穷大。 */
        && fabsf(setpoint->id_a) <= configuration.limits.max_phase_current_a
        && fabsf(setpoint->iq_a) <= configuration.limits.max_iq_a
        && fabsf(setpoint->feedforward_iq_a) <= configuration.limits.max_iq_a
        && fabsf(setpoint->velocity_rad_s) <= configuration.limits.max_velocity_rad_s
        && setpoint->position.angle_rad >= 0.0f && setpoint->position.angle_rad < TWO_PI_F
        && now_us - setpoint->received_us <= configuration.limits.command_timeout_us;
}

jm_status_t MotorControl_ObserveEncoder(const encoder_sample_t *sample,
                                        uint32_t now_us,
                                        motor_position_t *position,
                                        float *velocity_rad_s)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    if (sample == NULL || position == NULL || velocity_rad_s == NULL) {
        return JM_INVALID_ARGUMENT;
    }
    const jm_status_t status = update_encoder(sample, now_us);
    if (status == JM_OK) {
        *position = state.position;
        *velocity_rad_s = state.velocity_rad_s;
    }
    return status;
}

jm_status_t MotorControl_Step(const motor_control_input_t *input,
                             const motor_setpoint_t *setpoint,
                             motor_control_output_t *output)
{
    if (output == NULL) {
        return JM_INVALID_ARGUMENT;
    }
    output->position = (motor_position_t){0};
    output->velocity_rad_s = 0.0f;
    if (!initialized) {
        return reject(output, MOTOR_FAULT_CONFIGURATION, JM_NOT_READY);
    }
    if (input == NULL || !(fabsf(input->dt_s * (float)configuration.fast_loop_hz - 1.0f) <= 0.1f)) {
        return reject(output, MOTOR_FAULT_CONFIGURATION, JM_INVALID_ARGUMENT);
    }
    if (state.control_seen && input->stamp.sequence != state.last_control_sequence + 1U) {
        return reject(output, MOTOR_FAULT_ADC_FRAME, JM_STALE);
    }
    state.last_control_sequence = input->stamp.sequence;
    state.control_seen = true;
    if (update_encoder(&input->encoder, input->stamp.time_us) != JM_OK) {
        return reject(output, MOTOR_FAULT_ENCODER, JM_STALE);
    }
    output->position = state.position;
    output->velocity_rad_s = state.velocity_rad_s;
    if (active_mode == MOTOR_MODE_DISABLED) {
        const float neutral = 0.5f * (configuration.duty_min + configuration.duty_max);
        *output = (motor_control_output_t){.duty = {neutral, neutral, neutral},
            .position = state.position, .velocity_rad_s = state.velocity_rad_s, .valid = true};
        return JM_OK;
    }
    if (!configuration.motor.electrical_zero_valid) {
        return reject(output, MOTOR_FAULT_CONFIGURATION, JM_NOT_READY);
    }
    if (!setpoint_valid(setpoint, input->stamp.time_us)) {
        return reject(output, MOTOR_FAULT_COMM_TIMEOUT, JM_INVALID_ARGUMENT);
    }
    if (!input->current.calibrated || input->current.valid_mask != MOTOR_PHASE_ALL_MASK
        || input->current.stamp.sequence != input->stamp.sequence
        || input->current.stamp.time_us != input->stamp.time_us) {
        return reject(output, MOTOR_FAULT_ADC_FRAME, JM_NOT_READY);
    }
    const phase_abc_t current = input->current.amperes;
    const float current_limit = configuration.limits.max_phase_current_a;
    if (!(fabsf(current.a) <= current_limit && fabsf(current.b) <= current_limit
          && fabsf(current.c) <= current_limit)) {
        if (!isfinite(current.a) || !isfinite(current.b) || !isfinite(current.c)) {
            return reject(output, MOTOR_FAULT_NUMERIC, JM_INVALID_ARGUMENT);
        }
        return reject(output, MOTOR_FAULT_CURRENT, JM_FAULT);
    }
    if (!input->bus.valid || !isfinite(input->bus.volts) || input->bus.volts <= 0.0f
        || (input->bus.source != VOLTAGE_CONFIGURED_NOMINAL && input->bus.source != VOLTAGE_MEASURED)) {
        return reject(output, MOTOR_FAULT_CONFIGURATION, JM_NOT_READY);
    }
    const float prediction_s = (float)(input->stamp.time_us - input->encoder.stamp.time_us) * 1.0e-6f;
    const float prediction_velocity = FastClamp(state.velocity_rad_s,
        -configuration.limits.max_velocity_rad_s, configuration.limits.max_velocity_rad_s);
    const float mechanical_angle = state.position.angle_rad + prediction_velocity * prediction_s;
    const float electrical_angle = wrap_positive((float)configuration.motor.pole_pairs
        * mechanical_angle - configuration.motor.electrical_zero_rad);
    const float cordic_angle = electrical_angle > PI_F ? electrical_angle - TWO_PI_F : electrical_angle;
    float sine, cosine;
    if (operations.sincos_rad(cordic_angle, &sine, &cosine) != JM_OK
        || !isfinite(sine) || !isfinite(cosine)) {
        return reject(output, MOTOR_FAULT_NUMERIC, JM_IO_ERROR);
    }
    alpha_beta_t current_ab;
    dq_t current_dq;
    FastClarke(&current, &current_ab);
    FastPark(&current_ab, sine, cosine, &current_dq);
    const float velocity_dt = input->dt_s * (float)configuration.velocity_divider;
    const float position_dt = input->dt_s * (float)configuration.position_divider;
    const bool position_due = state.position_ticks == 0U;
    const bool velocity_due = state.velocity_ticks == 0U;
    state.position_ticks = state.position_ticks + 1U >= configuration.position_divider
        ? 0U : (uint16_t)(state.position_ticks + 1U);
    state.velocity_ticks = state.velocity_ticks + 1U >= configuration.velocity_divider
        ? 0U : (uint16_t)(state.velocity_ticks + 1U);
    if (active_mode == MOTOR_MODE_POSITION && position_due) {
        /* 先按无符号数求圈差的绝对值，避免有符号溢出及 64 位浮点转换。 */
        const int32_t goal = setpoint->position.turns, actual = state.position.turns;
        const float turns = goal >= actual ? (float)((uint32_t)goal - (uint32_t)actual)
                                           : -(float)((uint32_t)actual - (uint32_t)goal);
        const float error = turns * TWO_PI_F + setpoint->position.angle_rad - state.position.angle_rad;
        if (position_p_only) {
            const float requested = position_pi.kp * error;
            if (!isfinite(requested)) return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
            state.velocity_goal = FastClamp(requested, position_pi.output_min, position_pi.output_max);
        } else {
            float raw;
            if (PID_StepConfigured(&state.position_pid, &position_pi, error, 0.0f, position_dt, &raw) != JM_OK) {
                return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
            }
            const float requested = raw - configuration.position_pid.kd * state.velocity_rad_s;
            if (!isfinite(requested)) {
                return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
            }
            state.velocity_goal = FastClamp(requested, -configuration.limits.max_velocity_rad_s,
                                              configuration.limits.max_velocity_rad_s);
            if (requested != state.velocity_goal &&
                PID_TrackConfigured(&state.position_pid, &position_pi, requested,
                                      state.velocity_goal, 1.0f / position_dt, position_dt) != JM_OK) {
                return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
            }
        }
    } else if (active_mode == MOTOR_MODE_VELOCITY) {
        state.velocity_goal = setpoint->velocity_rad_s;
    }
    const float max_velocity_step = configuration.limits.max_acceleration_rad_s2 * input->dt_s;
    state.velocity_reference += FastClamp(state.velocity_goal - state.velocity_reference,
                                            -max_velocity_step, max_velocity_step);
    /* 只有电流圆比 iq 自身限幅更严格时才需要开方。 */
    const float remaining_current = phase_limit_squared - setpoint->id_a * setpoint->id_a;
    const float iq_limit = remaining_current >= iq_limit_squared && iq_limit_squared > 0.0f
        ? configuration.limits.max_iq_a
        : FastMin(configuration.limits.max_iq_a, sqrtf(FastMax(0.0f, remaining_current)));
    if (active_mode == MOTOR_MODE_CURRENT) {
        state.iq_reference = FastClamp(setpoint->iq_a, -iq_limit, iq_limit);
    } else if (velocity_due) {
        float raw;
        if (PID_StepConfigured(&state.velocity, &configuration.velocity_pid, state.velocity_reference,
                               state.velocity_rad_s, velocity_dt, &raw) != JM_OK) {
            return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
        }
        const float requested = raw + setpoint->feedforward_iq_a;
        if (!isfinite(requested)) {
            return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
        }
        state.iq_reference = FastClamp(requested, -iq_limit, iq_limit);
        if (requested != state.iq_reference &&
            PID_TrackConfigured(&state.velocity, &configuration.velocity_pid, requested,
                                  state.iq_reference, 1.0f / velocity_dt, velocity_dt) != JM_OK) {
            return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
        }
    } else {
        /* 速度环未更新时，id 仍可能变化，要按新的电流矢量上限约束 iq。 */
        state.iq_reference = FastClamp(state.iq_reference, -iq_limit, iq_limit);
    }
    dq_t voltage;
    if (PID_StepConfigured(&state.id, &configuration.id_pid, setpoint->id_a,
                               current_dq.d, input->dt_s, &voltage.d) != JM_OK
        || PID_StepConfigured(&state.iq, &configuration.iq_pid, state.iq_reference,
                              current_dq.q, input->dt_s, &voltage.q) != JM_OK) {
        return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
    }
    alpha_beta_t requested_v, applied_v;
    FastInversePark(&voltage, sine, cosine, &requested_v);
    if (FastSvpwm(&requested_v, input->bus.volts, configuration.duty_min,
                  configuration.duty_max, &output->duty, &applied_v) != JM_OK) {
        return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
    }
    dq_t applied_dq;
    FastPark(&applied_v, sine, cosine, &applied_dq);
    if (PID_TrackConfigured(&state.id, &configuration.id_pid, voltage.d,
                              applied_dq.d, (float)configuration.fast_loop_hz, input->dt_s) != JM_OK
        || PID_TrackConfigured(&state.iq, &configuration.iq_pid, voltage.q,
                                  applied_dq.q, (float)configuration.fast_loop_hz, input->dt_s) != JM_OK) {
        return reject(output, MOTOR_FAULT_NUMERIC, JM_FAULT);
    }
    output->electrical_angle_rad = electrical_angle;
    output->id_a = current_dq.d;
    output->iq_a = current_dq.q;
    output->vd_v = applied_dq.d;
    output->vq_v = applied_dq.q;
    output->id_target_a = setpoint->id_a;
    output->iq_target_a = state.iq_reference;
    output->faults = MOTOR_FAULT_NONE;
    output->valid = true;
    return JM_OK;
}

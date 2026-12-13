#ifndef MOTOR_FAST_MATH_H
#define MOTOR_FAST_MATH_H

#include "pid.h"

#include <math.h>
#include <stddef.h>

/* 仅用于已排除 NaN 的值，避免每次比较或限幅都调用数学库。 */
static inline float FastMin(float a, float b)
{
    return a < b ? a : b;
}

static inline float FastMax(float a, float b)
{
    return a > b ? a : b;
}

static inline float FastClamp(float value, float minimum, float maximum)
{
    return value < minimum ? minimum : (value > maximum ? maximum : value);
}

static inline bool PID_ParametersValid(const pid_parameters_t *p)
{
    return p != NULL && isfinite(p->kp) && isfinite(p->ki) && isfinite(p->kd)
        && p->kp >= 0.0f && p->ki >= 0.0f && p->kd >= 0.0f
        && isfinite(p->integral_min) && isfinite(p->integral_max)
        && isfinite(p->output_min) && isfinite(p->output_max)
        && p->integral_min <= p->integral_max && p->output_min < p->output_max;
}

/* 调用者已检查参数和时间步长。每拍检查运算结果，异常值不能写回状态。 */
#if defined(__GNUC__) && defined(__OPTIMIZE__)
__attribute__((always_inline))
#endif
static inline jm_status_t PID_StepConfigured(pid_state_t *state, const pid_parameters_t *p,
                                            float reference, float measurement,
                                            float dt_s, float *output)
{
    const float error = reference - measurement;
    float proportional_derivative = p->kp * error;
    if (p->kd != 0.0f && state->initialized) {
        const float derivative = -(measurement - state->previous_measurement) / dt_s;
        proportional_derivative += p->kd * derivative;
    }
    const float increment = p->ki * error * dt_s;
    const float accumulated = state->integrator + increment;
    /* 积分限幅前检查累加值，误差、增量或旧积分异常都会传到这里。
     * 比例与微分的异常由下方未限幅的 command 检出。 */
    if (!isfinite(accumulated)) {
        return JM_INVALID_ARGUMENT;
    }
    float integral = FastClamp(accumulated, p->integral_min, p->integral_max);
    float command = proportional_derivative + integral;
    /* 输出在范围内时，比较也已经排除了 NaN 和无穷大，无需再限幅。 */
    if (!(command >= p->output_min && command <= p->output_max)) {
        if (!isfinite(command)) return JM_INVALID_ARGUMENT;
        /* 本次积分会加重饱和时，冻结积分后重算。 */
        if ((command > p->output_max && increment > 0.0f)
            || (command < p->output_min && increment < 0.0f)) {
            integral = FastClamp(state->integrator, p->integral_min, p->integral_max);
            command = proportional_derivative + integral;
            if (!isfinite(command)) return JM_INVALID_ARGUMENT;
        }
        command = FastClamp(command, p->output_min, p->output_max);
    }
    state->integrator = integral;
    *output = command;
    state->previous_measurement = measurement;
    state->initialized = true;
    return JM_OK;
}

static inline jm_status_t PID_TrackConfigured(pid_state_t *state, const pid_parameters_t *p,
                                              float requested, float applied,
                                              float tracking_gain_per_s, float dt_s)
{
    /* 限制单次回算比例，避免离散步长使积分回算本身不稳定。 */
    const float fraction = FastMin(1.0f, tracking_gain_per_s * dt_s);
    const float corrected = state->integrator + fraction * (applied - requested);
    if (!isfinite(corrected)) {
        return JM_INVALID_ARGUMENT;
    }
    state->integrator = FastClamp(corrected, p->integral_min, p->integral_max);
    return JM_OK;
}

#endif

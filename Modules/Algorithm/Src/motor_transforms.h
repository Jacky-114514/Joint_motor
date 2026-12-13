#ifndef MOTOR_TRANSFORMS_H
#define MOTOR_TRANSFORMS_H

#include "motor_math.h"
#include "motor_fast_math.h"

/* 公共接口与控制器共用同一份公式。调用处已校验指针、母线电压和占空比范围。 */
#define INV_SQRT3_F 0.5773502691896258f
#define SQRT3_BY2_F 0.8660254037844386f

static inline void FastClarke(const phase_abc_t *abc, alpha_beta_t *ab)
{
    ab->alpha = (2.0f * abc->a - abc->b - abc->c) * (1.0f / 3.0f);
    ab->beta = (abc->b - abc->c) * INV_SQRT3_F;
}

static inline void FastPark(const alpha_beta_t *ab, float sine, float cosine, dq_t *dq)
{
    dq->d = ab->alpha * cosine + ab->beta * sine;
    dq->q = -ab->alpha * sine + ab->beta * cosine;
}

static inline void FastInversePark(const dq_t *dq, float sine, float cosine, alpha_beta_t *ab)
{
    ab->alpha = dq->d * cosine - dq->q * sine;
    ab->beta = dq->d * sine + dq->q * cosine;
}

static inline jm_status_t FastSvpwm(const alpha_beta_t *requested_v, float bus_v,
                           float duty_min, float duty_max,
                           phase_abc_t *duty, alpha_beta_t *applied_v)
{
    if (!isfinite(requested_v->alpha) || !isfinite(requested_v->beta)) {
        return JM_INVALID_ARGUMENT;
    }
    phase_abc_t phase = {
        requested_v->alpha,
        -0.5f * requested_v->alpha + SQRT3_BY2_F * requested_v->beta,
        -0.5f * requested_v->alpha - SQRT3_BY2_F * requested_v->beta
    };
    if (!isfinite(phase.b) || !isfinite(phase.c)) {
        return JM_INVALID_ARGUMENT;
    }
    const float v_max = FastMax(phase.a, FastMax(phase.b, phase.c));
    const float v_min = FastMin(phase.a, FastMin(phase.b, phase.c));
    const float span = v_max - v_min;
    const float available = bus_v * (duty_max - duty_min);
    if (!isfinite(span) || !isfinite(available) || available <= 0.0f) {
        return JM_INVALID_ARGUMENT;
    }
    /* 所有相共同缩放电压矢量，保留相位方向；再注入公共模分量。 */
    /* 电压归一化和限幅合并，三相共用一次除法。 */
    const float scale = span > available ? (duty_max - duty_min) / span : 1.0f / bus_v;
    const float middle = 0.5f * (duty_min + duty_max);
    const float common = 0.5f * (v_max + v_min);
    duty->a = middle + (phase.a - common) * scale;
    duty->b = middle + (phase.b - common) * scale;
    duty->c = middle + (phase.c - common) * scale;
    if (!isfinite(duty->a) || !isfinite(duty->b) || !isfinite(duty->c)) {
        return JM_INVALID_ARGUMENT;
    }
    /* 只消除浮点末位误差，不用逐相限幅代替上面的共同矢量缩放。 */
    duty->a = FastClamp(duty->a, duty_min, duty_max);
    duty->b = FastClamp(duty->b, duty_min, duty_max);
    duty->c = FastClamp(duty->c, duty_min, duty_max);
    /* 先去公共模再乘母线电压，避免无意义的公共模中间量溢出。 */
    applied_v->alpha = ((2.0f * duty->a - duty->b - duty->c) * (1.0f / 3.0f)) * bus_v;
    applied_v->beta = ((duty->b - duty->c) * INV_SQRT3_F) * bus_v;
    if (!isfinite(applied_v->alpha) || !isfinite(applied_v->beta)) {
        return JM_INVALID_ARGUMENT;
    }
    return JM_OK;
}

#endif

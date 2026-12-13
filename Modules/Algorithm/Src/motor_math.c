#include "motor_math.h"
#include "motor_transforms.h"

#include <math.h>
#include <stddef.h>

void MotorMath_Clarke(const phase_abc_t *abc, alpha_beta_t *ab)
{
    if (abc == NULL || ab == NULL) {
        return;
    }
    FastClarke(abc, ab);
}

void MotorMath_Park(const alpha_beta_t *ab, float sine, float cosine, dq_t *dq)
{
    if (ab == NULL || dq == NULL) {
        return;
    }
    FastPark(ab, sine, cosine, dq);
}

void MotorMath_InversePark(const dq_t *dq, float sine, float cosine, alpha_beta_t *ab)
{
    if (dq == NULL || ab == NULL) {
        return;
    }
    FastInversePark(dq, sine, cosine, ab);
}

jm_status_t MotorMath_Svpwm(const alpha_beta_t *requested_v, float bus_v,
                           float duty_min, float duty_max,
                           phase_abc_t *duty, alpha_beta_t *applied_v)
{
    if (requested_v == NULL || duty == NULL || applied_v == NULL
        || !isfinite(bus_v) || bus_v <= 0.0f
        || !isfinite(duty_min) || !isfinite(duty_max)
        || duty_min < 0.0f || duty_max > 1.0f || duty_min >= duty_max) {
        return JM_INVALID_ARGUMENT;
    }
    return FastSvpwm(requested_v, bus_v, duty_min, duty_max, duty, applied_v);
}

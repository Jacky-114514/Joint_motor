#include "pid.h"
#include "motor_fast_math.h"

void PID_Reset(pid_state_t *state)
{
    if (state != NULL) {
        *state = (pid_state_t){0};
    }
}

jm_status_t PID_Step(pid_state_t *state, const pid_parameters_t *p,
                     float reference, float measurement, float dt_s,
                     float *output)
{
    if (state == NULL || output == NULL || !PID_ParametersValid(p)
        || !isfinite(reference) || !isfinite(measurement) || !isfinite(dt_s) || dt_s <= 0.0f
        || !isfinite(state->integrator) || !isfinite(state->previous_measurement)) {
        return JM_INVALID_ARGUMENT;
    }
    return PID_StepConfigured(state, p, reference, measurement, dt_s, output);
}

jm_status_t PID_TrackAppliedOutput(pid_state_t *state, const pid_parameters_t *p,
                                  float requested, float applied,
                                  float tracking_gain_per_s, float dt_s)
{
    if (state == NULL || !PID_ParametersValid(p) || !isfinite(state->integrator)
        || !isfinite(requested) || !isfinite(applied) || !isfinite(tracking_gain_per_s)
        || tracking_gain_per_s < 0.0f || !isfinite(dt_s) || dt_s <= 0.0f) {
        return JM_INVALID_ARGUMENT;
    }
    return PID_TrackConfigured(state, p, requested, applied, tracking_gain_per_s, dt_s);
}

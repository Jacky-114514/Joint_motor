#ifndef PID_H
#define PID_H

#include <stdbool.h>
#include "motor_config.h"
#include "jm_status.h"

typedef struct {
    float integrator;
    float previous_measurement;
    bool initialized;
} pid_state_t;

void PID_Reset(pid_state_t *state);
/* 对测量值求微分，积分使用 dt_s；输入必须为有限数值，且 dt_s > 0。
 * 用于电机串级控制前，实现必须明确输出限幅下的积分抗饱和策略，
 * 并支持跟踪下游实际输出的饱和情况。 */
jm_status_t PID_Step(pid_state_t *state, const pid_parameters_t *parameters,
                     float reference, float measurement, float dt_s,
                     float *output);
/* 将执行器实际采用的输出反馈到积分项。调用者提供约定的抗饱和策略；
 * 禁止与 PID_Step 并发执行。 */
jm_status_t PID_TrackAppliedOutput(pid_state_t *state,
                                 const pid_parameters_t *parameters,
                                 float requested, float applied,
                                 float tracking_gain_per_s, float dt_s);

#endif

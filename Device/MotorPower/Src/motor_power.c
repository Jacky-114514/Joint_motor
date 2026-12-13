#include "motor_power.h"

#include <stddef.h>

static bool initialized;

jm_status_t MotorPower_Init(void)
{
    initialized = false;
    bsp_pwm_config_t config;
    jm_status_t status = BSP_PWM_GetConfig(&config);
    if (status != JM_OK) {
        BSP_PWM_Trip(MOTOR_FAULT_CONFIGURATION);
        return status;
    }
    status = BSP_PWM_Disarm();
    if (status == JM_OK) {
        initialized = true;
    }
    return status;
}

jm_status_t MotorPower_Arm(uint32_t expected_stop_epoch)
{
    return initialized ? BSP_PWM_Arm(expected_stop_epoch) : JM_NOT_READY;
}

void MotorPower_Disarm(void)
{
    if (BSP_PWM_Disarm() != JM_OK) {
        BSP_PWM_Trip(MOTOR_FAULT_DRIVER);
    }
}

jm_status_t MotorPower_CommitDuty(const phase_abc_t *duty, uint32_t target_update_seq)
{
    return initialized ? BSP_PWM_StageDuty(duty, target_update_seq) : JM_NOT_READY;
}

void MotorPower_Trip(motor_faults_t reasons)
{
    BSP_PWM_Trip(reasons);
}

jm_status_t MotorPower_ClearFault(uint32_t expected_stop_epoch)
{
    return initialized ? BSP_PWM_ClearFault(expected_stop_epoch) : JM_NOT_READY;
}

void MotorPower_GetSafetyState(bsp_pwm_safety_state_t *state)
{
    if (state != NULL && BSP_PWM_GetSafetyState(state) != JM_OK) {
        /* 无法读取后端状态时，不向上层报告可使能状态。 */
        *state = (bsp_pwm_safety_state_t){.latched_stop = true,
                                        .faults = MOTOR_FAULT_DRIVER};
    }
}

#ifndef MOTOR_POWER_H
#define MOTOR_POWER_H

#include "bsp_pwm.h"
#include "motor_types.h"

/* 以单例管理功率输出。任务可以调用 Trip；初始化后，只有快速控制入口
 * 可以调用 Arm、ClearFault、正常 Disarm 或 CommitDuty。 */
jm_status_t MotorPower_Init(void);
jm_status_t MotorPower_Arm(uint32_t expected_stop_epoch);
void MotorPower_Disarm(void);
jm_status_t MotorPower_CommitDuty(const phase_abc_t *duty,
                                uint32_t target_update_seq);
/* 始终立即禁止输出并锁存停止状态，reasons=0 时也如此。
 * 重复关断必须保持输出关闭，并保证嵌套调用安全。
 * 每次接受的调用都递增 stop_epoch；禁止等待外设或调用 RTOS。 */
void MotorPower_Trip(motor_faults_t reasons);
jm_status_t MotorPower_ClearFault(uint32_t expected_stop_epoch);
void MotorPower_GetSafetyState(bsp_pwm_safety_state_t *state);

#endif

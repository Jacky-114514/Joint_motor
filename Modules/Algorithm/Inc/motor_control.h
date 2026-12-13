#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include "motor_config.h"
#include "motor_math.h"
#include "motor_types.h"

/* 面向单电机，控制器私有状态在 .c 文件内静态分配。
 * Init 在采样开始前复制配置和数学运算接口。运行状态仅由
 * Tasks_ControlFastCallback 管理，通信任务不得修改。 */
jm_status_t MotorControl_Init(const motor_control_config_t *config,
                             const motor_math_ops_t *math);
void MotorControl_Reset(void);
jm_status_t MotorControl_SetMode(motor_mode_t mode);
/* 快速入口在输出关闭时也调用，保持本次启动的多圈位置参考。
 * 不需要电流数据，不改变 PWM；重复的编码器序号不会重复更新速度。
 * Reset 和模式切换保留位置跟踪，仅 Init 建立新的启动参考。
 * 连续丢样超过配置上限后不猜测多圈位置；恢复需重新 Init 并重新建立参考。 */
jm_status_t MotorControl_ObserveEncoder(const encoder_sample_t *sample,
                                        uint32_t now_us,
                                        motor_position_t *position,
                                        float *velocity_rad_s);
/* 每个完整 ADC 帧调用一次。包含角度跟踪、受配置年龄上限约束的预测、
 * 分频执行的位置环和速度环、电流 PI 及 SVPWM。
 * 不执行 I/O、堆分配、RTOS 调用、等待、PWM 使能或协议相关操作。
 * 输入无效或发生数值故障时返回无效输出，由调用者执行 Trip。 */
jm_status_t MotorControl_Step(const motor_control_input_t *input,
                             const motor_setpoint_t *setpoint,
                             motor_control_output_t *output);

#endif

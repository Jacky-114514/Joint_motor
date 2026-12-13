#ifndef MOTOR_MATH_H
#define MOTOR_MATH_H

#include "motor_types.h"

typedef struct { float alpha, beta; } alpha_beta_t;
typedef struct { float d, q; } dq_t;

typedef struct {
    /* 同步调用且执行时间有界；使用 CORDIC 后端时由快速控制入口独占。
     * 调用者传入已归一化至 [-pi, pi] 的有限角度。
     * 软件和硬件实现必须采用相同的弧度定义。 */
    jm_status_t (*sincos_rad)(float radians, float *sine, float *cosine);
} motor_math_ops_t;

/* 幅值不变 Clarke 变换，采用约定的 A/B/C 相正方向：
 * alpha=(2*a-b-c)/3, beta=(b-c)/sqrt(3).
 * Park 变换：d=alpha*cos+beta*sin; q=-alpha*sin+beta*cos。 */
void MotorMath_Clarke(const phase_abc_t *abc, alpha_beta_t *ab);
void MotorMath_Park(const alpha_beta_t *ab, float sine, float cosine, dq_t *dq);
void MotorMath_InversePark(const dq_t *dq, float sine, float cosine,
                           alpha_beta_t *ab);
/* 电压单位为伏，母线电压必须大于 0。输出高侧归一化占空比，
 * 并返回实际施加的 alpha/beta 电压，供积分抗饱和使用。
 * 通过明确的占空比边界保留低侧采样窗口，禁止静默地逐相独立裁剪。 */
jm_status_t MotorMath_Svpwm(const alpha_beta_t *requested_v, float bus_v,
                           float duty_min, float duty_max,
                           phase_abc_t *duty, alpha_beta_t *applied_v);

#endif

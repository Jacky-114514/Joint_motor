#ifndef BSP_CORDIC_H
#define BSP_CORDIC_H

#include "jm_status.h"

#define BSP_CORDIC_MAX_ABS_ERROR 1.0e-5f

/* 在使能快速控制环前由任务完成初始化。快速控制入口运行期间，
 * 其他运行时使用者不得重新配置 CORDIC。 */
jm_status_t BSP_CORDIC_Init(void);
/* 快速控制入口独占，同步执行且执行时间有界，不调用 RTOS。
 * 调用方将有限数值 angle_rad 归一化到 [-pi, pi]。输出为浮点正弦和余弦；
 * 寄存器 Q 格式和迭代次数保留在适配器内部。
 * 硬件和软件后端在允许的角度区间内，每个输出均须满足 BSP_CORDIC_MAX_ABS_ERROR。
 * 返回 JM_UNSUPPORTED 时，可在控制启动前选择软件后端；超时或出错时输出无效，
 * 禁止无限自旋等待。两个输出指针均须非空，且不能指向同一位置。 */
jm_status_t BSP_CORDIC_SinCosRad(float angle_rad, float *sine, float *cosine);

#endif

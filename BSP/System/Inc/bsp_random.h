#ifndef BSP_RANDOM_H
#define BSP_RANDOM_H

#include <stdint.h>
#include "jm_status.h"

/* 真实 MCU RNG，以 HSI48 供时钟。仅在任务上下文初始化及读取。
 * 出错不使用时间或 UID 替代随机数，会话握手必须拒绝。 */
jm_status_t BSP_Random_Init(void);
jm_status_t BSP_Random_GetWord(uint32_t *value);

#endif

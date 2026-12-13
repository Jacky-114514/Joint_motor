#ifndef MT6701QT_H
#define MT6701QT_H

#include <stdint.h>
#include "motor_types.h"

typedef struct {
    uint8_t address_7bit;
    uint32_t transaction_timeout_us;
} mt6701qt_config_t;

/* 仅由 EncoderTask 管理。内部静态 I2C 缓冲区的生命周期覆盖整个事务。
 * 不向上层暴露 HAL 类型、寄存器编码或 RTOS 原语。 */
jm_status_t MT6701QT_Init(const mt6701qt_config_t *config);
jm_status_t MT6701QT_RequestSample(uint32_t now_us);
/* 在任务上下文中处理超时、取走 I2C 完成结果并解码一个样本。
 * JM_EMPTY 表示尚无完成结果；出错时发布 valid=false，禁止给旧角度
 * 赋予新的时间戳。采集时间戳记录事务开始时刻。 */
jm_status_t MT6701QT_Poll(uint32_t now_us, encoder_sample_t *sample);
jm_status_t MT6701QT_Cancel(void);

#endif

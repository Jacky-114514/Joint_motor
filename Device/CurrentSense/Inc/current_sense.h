#ifndef CURRENT_SENSE_H
#define CURRENT_SENSE_H

#include <stdbool.h>
#include <stdint.h>
#include "bsp_adc.h"
#include "motor_types.h"

typedef struct {
    float adc_reference_v;
    uint32_t adc_full_scale_count; /* 12 位 ADC 取 4096，不是 4095 */
    float shunt_ohm[3];
    float amplifier_gain[3];
    int8_t current_sign[3]; /* 取 +1 或 -1；按约定的电机相电流正方向标定 */
    uint32_t offset_sample_count;
    float max_offset_stddev_counts;
    float offset_min_counts, offset_max_counts;
} current_sense_config_t;

jm_status_t CurrentSense_Init(const current_sense_config_t *config);
/* 仅由快速控制入口调用。Begin/Push 要求输出关闭、模拟采样链路已稳定，
 * 且不存在外部驱动产生的电流。必须取得完整的 ADC 转换结果；
 * 在无电流扰动的条件下标定零偏时，不要求存在 PWM 有效采样窗口。 */
jm_status_t CurrentSense_BeginCalibration(void);
/* 累积样本期间返回 JM_NOT_READY；最终质量检查通过后才返回 JM_OK。 */
jm_status_t CurrentSense_PushCalibration(const bsp_adc_frame_t *frame);
bool CurrentSense_IsCalibrated(void);
void CurrentSense_InvalidateCalibration(void);
/* 第一版 Convert 不进行相电流重构，并保留采样窗口有效标志。 */
jm_status_t CurrentSense_Convert(const bsp_adc_frame_t *frame,
                               current_sample_t *sample);

#endif

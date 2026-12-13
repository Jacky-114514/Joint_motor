#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>
#include "jm_status.h"
#include "motor_types.h"

typedef struct {
    sample_stamp_t stamp;        /* sequence 为触发周期序号，time 为触发时刻 */
    uint32_t raw[3];             /* 物理 A、B、C 相，已由 BSP 按此顺序重排 */
    uint8_t completed_mask;      /* 使用 MOTOR_PHASE_*_MASK，仅表示转换完成，不判定数据有效性 */
    uint8_t window_valid_mask;   /* 标记在已验证的低侧有效窗口内采样的相 */
    uint32_t target_update_seq;  /* 本次计算的占空比必须锁存生效的 PWM 更新序号 */
    uint32_t commit_deadline_us; /* 为该次更新安全暂存占空比的最晚时刻 */
    uint32_t error_flags;
} bsp_adc_frame_t;

#define BSP_ADC_ERROR_OVERRUN       (UINT32_C(1) << 0)
#define BSP_ADC_ERROR_INCOMPLETE    (UINT32_C(1) << 1)
#define BSP_ADC_ERROR_SEQUENCE      (UINT32_C(1) << 2)
#define BSP_ADC_ERROR_TRIGGER_LOST  (UINT32_C(1) << 3)
#define BSP_ADC_ERROR_HARDWARE      (UINT32_C(1) << 4)

typedef struct {
    uint32_t full_scale_count;   /* 12 位时为 4096；原始码最大值为 full_scale_count - 1 */
    float reference_voltage_v;  /* 配置或标定的 ADC 参考电压，不是母线电压 */
} bsp_adc_scale_t;

/* 在快速中断上下文中，每个被接受的触发周期恰好调用一次。
 * frame 是借用的快照，仅在本次回调期间有效。
 * 回调中禁止调用 RTOS、等待、分配内存或执行阻塞 I/O。
 * 即使所有转换均已完成，也必须明确保留模拟采样窗口无效的标记。
 * 关闭输出进行零偏标定时，可以使用已完成的原始转换结果，无需低侧 PWM 窗口有效；
 * 这是 Device 层的独立操作，不能据此把运行时电流反馈标记为有效。
 * 丢失、重复、不完整或无法确定归属的周期，不得拼接新旧原始值；
 * 应拒绝该组数据，并通过独立的错误回调报告。
 * Start 前必须完成板级时序验证，明确触发、实际采样窗口、完成标志
 * 与目标 PWM 更新之间的关系。 */
typedef void (*bsp_adc_frame_callback_t)(const bsp_adc_frame_t *frame, void *user);
typedef void (*bsp_adc_error_callback_t)(uint32_t errors,
                                       uint32_t trigger_sequence,
                                       void *user);

/* 在任务或启动上下文中调用，调用时 PWM 触发和电机输出均须关闭。
 * Init 校准并配置 ADC 适配器，不启动其时基。
 * 回调函数指针和 user 指向的存储必须保持有效，直至 Stop 确认所有回调已停止。 */
jm_status_t BSP_ADC_Init(bsp_adc_frame_callback_t on_frame,
                        bsp_adc_error_callback_t on_error, void *user);
jm_status_t BSP_ADC_GetScale(bsp_adc_scale_t *scale);
/* 启动公共 PWM 触发时基之前，先使所有 ADC 进入等待触发的状态。 */
jm_status_t BSP_ADC_Start(void);
/* 仅由启动或关闭流程的管理者调用，调用前须关闭输出并停止触发。
 * 返回时不存在仍在执行的回调，也不会再通过保留的 user 指针访问用户存储。 */
jm_status_t BSP_ADC_Stop(void);
/* 由 ADC3_IRQHandler 转发，集中收集三相；不得同时再调用 HAL_ADC_IRQHandler。 */
void BSP_ADC_IRQHandler(void);
/* ADC1_2_IRQHandler 只转发故障，不能另行发布电流帧。 */
void BSP_ADC_ErrorIRQHandler(void);

#endif

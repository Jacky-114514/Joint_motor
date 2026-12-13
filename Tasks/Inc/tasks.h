#ifndef TASKS_H
#define TASKS_H

#include "bsp_adc.h"
#include "motor_types.h"

/* 在 CubeMX 外设初始化和 osKernelInitialize 完成后、osKernelStart 之前调用。
 * 使用静态存储创建所有队列和任务，不使能功率输出。
 * 调度器启动后，由 Supervisor 按规定顺序启动采样。 */
jm_status_t Tasks_Init(void);
/* 由启动协调模块注册到 BSP_ADC；中断优先级为 3，不得调用 RTOS API。 */
void Tasks_ControlFastCallback(const bsp_adc_frame_t *frame, void *context);

/* ADC3 中断主体耗时，单位为微秒，分辨率 1us；供调试器只读观察。
 * 平均值每 1024 次中断更新一次，首个窗口完成前为 0；最大值从初始化起保留。
 * 中断内单写，不是供其他任务直接读取的一致快照。 */
typedef struct {
    uint32_t last_us;
    uint32_t average_us;
    uint32_t max_us;
    uint32_t overrun_count; /* 耗时 >= 50us 的次数，对应 20kHz 周期。 */
    uint32_t sample_count;  /* 包括错误提前返回的 IRQ；累计计数到 UINT32_MAX 后饱和。 */
} control_fast_timing_t;
extern volatile control_fast_timing_t g_fast_loop_timing;
/* 只由 ADC3 IRQ 在 BSP_ADC_IRQHandler 返回后调用，不调用 RTOS，也不改变控制状态。 */
void Tasks_RecordFastLoopTime(uint32_t elapsed_us);

/* 任务和中断使用的立即停机通道，不经过队列，也不阻塞。
 * reasons=0 表示显式的非故障停机；否则锁存故障，直至收到独立的清除请求。 */
void Tasks_RequestStop(motor_faults_t reasons);
/* 致命异常专用：直接关断输出并停机，不使用调度器或队列。 */
void Tasks_FatalError(void);

#endif

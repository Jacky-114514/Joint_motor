#ifndef BSP_SYSTEM_H
#define BSP_SYSTEM_H

#include <stdint.h>
#include "jm_status.h"

/* 仅执行平台初始化，不会使能电机输出。 */
jm_status_t BSP_System_Init(void);

/* 基于硬件的单调微秒时钟，可在任务和中断中读取。
 * 计时推进必须独立于 RTOS tick 和中断服务过程。
 * 按模 2^32 回绕，时间差比较的跨度必须小于 2^31 μs。
 * 读取操作执行时间有界、不阻塞，跨定时器回绕时也必须取得一致值。 */
uint32_t BSP_TimeNowUs(void);

/* 独立的控制心跳超时定时器，不依赖 TIM1/ADC，也不是 RTOS 定时器。
 * Start 必须在输出关闭时调用；成功完成的快速控制周期通过 Refresh 刷新计时。
 * 超时回调立即关断输出并锁存超时，不会自动重新启用监测。
 * 恢复时必须保持输出关闭，并显式调用 Start。
 * 当前端口设计使用优先级 2 的独立定时器中断，禁止调用 RTOS API。
 * 可在 timeout_us 加中断延迟的时间内发现控制中断丢失或迟到；
 * 无法保护中断被永久屏蔽或 CPU 停止运行的情况。 */
typedef void (*bsp_control_timeout_callback_t)(void *user);
jm_status_t BSP_ControlWatchdog_Start(uint32_t timeout_us,
                                     bsp_control_timeout_callback_t callback,
                                     void *user);
jm_status_t BSP_ControlWatchdog_Refresh(void);
/* 仅由启动或恢复任务调用，且物理输出必须已经关闭。 */
void BSP_ControlWatchdog_Stop(void);
/* 由 TIM7_DAC_IRQHandler 转发；仅在优先级 2 的中断上下文调用。 */
void BSP_TIM7_IRQHandler(void);

/* 保存的中断状态，调用方不得解释其内部含义。STM32 实现保存并恢复 PRIMASK，
 * 不得在退出时无条件开启中断。Enter 和 Exit 包含编译器屏障，以及共享普通 C 对象
 * 所需的平台内存顺序保障。仅用于执行时间有界的短内存操作；
 * 持有临界区时禁止等待、调用 RTOS 服务、执行 I/O 或计算 FOC。
 * 支持正确嵌套的调用，每个 key 必须且只能用于恢复一次。 */
typedef uint32_t bsp_irq_key_t;
#if defined(STM32G474xx) && !defined(JM_NATIVE_TEST)
#include "stm32g4xx.h"

static inline bsp_irq_key_t BSP_CriticalEnter(void)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    __DMB();
    __COMPILER_BARRIER();
    return key;
}

static inline void BSP_CriticalExit(bsp_irq_key_t key)
{
    __COMPILER_BARRIER();
    __DMB();
    __set_PRIMASK(key);
    __ISB();
}
#else
bsp_irq_key_t BSP_CriticalEnter(void);
void BSP_CriticalExit(bsp_irq_key_t key);
#endif

#endif

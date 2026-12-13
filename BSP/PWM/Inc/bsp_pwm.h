#ifndef BSP_PWM_H
#define BSP_PWM_H

#include <stdbool.h>
#include <stdint.h>
#include "jm_status.h"
#include "motor_types.h"

typedef struct {
    uint32_t carrier_hz;
    uint32_t dead_time_ns;
    float duty_min;
    float duty_max;
    float sample_guard_us; /* 开关切换和模拟链路建立所需的时间余量 */
} bsp_pwm_config_t;

typedef struct {
    bool armed;
    bool latched_stop;
    motor_faults_t faults;
    uint32_t stop_epoch;
    uint32_t last_stop_us;
} bsp_pwm_safety_state_t;

/* 仅由启动任务调用。将可实现的频率、死区、采样余量和占空比边界
 * 作为统一的板级时序契约进行校验，不得静默采用超出契约的量化结果。
 * 初始化后输出处于未使能状态，停止锁存有效。
 * 控制系统运行期间，不得通过再次调用 Init 清除故障。 */
jm_status_t BSP_PWM_Init(const bsp_pwm_config_t *config);
/* 返回适配器实际使用且已验证的时序和限制，供启动流程设置一致的算法占空比限制。
 * 运行期间不允许修改此配置。 */
jm_status_t BSP_PWM_GetConfig(bsp_pwm_config_t *config);
/* 启动 PWM 计数和 ADC 触发，功率输出仍保持关闭。
 * 正常情况下，即使处于 READY/FAULT 状态也保持该时基运行，
 * 使快速控制入口能够处理请求并检查停止锁存。 */
jm_status_t BSP_PWM_StartTimebase(void);
/* 仅由关闭或启动恢复流程的管理者调用，且须先关闭输出。
 * 在 ADC_Stop 前停止计数时基和触发产生；普通 STOP 不得调用此接口，
 * 因为快速控制路径必须继续运行，才能处理恢复流程。 */
jm_status_t BSP_PWM_StopTimebase(void);

/* 仅由快速控制入口调用。duty 表示物理 A/B/C 相的高侧导通比例。
 * 为指定的未来更新一次性暂存三相占空比，不允许仅提交其中一部分。
 * 拒绝 NaN/Inf、越界占空比、无效采样窗口、过期更新序号或错过截止时间的提交；
 * 不得静默限幅，也不得等待定时器。
 * BSP 必须将实际当前时间、更新状态的检查与暂存操作作为一个原子操作完成，
 * 不能仅依赖调用方先前做过的截止时间检查。
 * JM_OK 表示已接受并等待指定更新，不代表已经生效；成功返回不会清除停止锁存
 * 或使能输出。Trip 会使之前暂存的占空比失效。 */
jm_status_t BSP_PWM_StageDuty(const phase_abc_t *duty,
                             uint32_t target_update_seq);

/* 仅由快速控制入口调用，要求 latched_stop=false；首次启动或非故障 STOP 后，
 * 也必须先使用 ClearFault 解除锁存。使能输出前，必须原子检查停止代次、
 * 锁存、故障状态以及新近暂存的安全占空比。
 * 期间发生的 Trip 必须阻止使能，包括在调用方准备阶段插入的 Trip。
 * 随后的 StageDuty 或定时器更新均不得撤销这次 Trip 的关断效果。
 * 启动占空比的暂存与门极使能必须使用经过验证的安全计数边界；
 * 不允许在旧的有效 CCR 值仍被使用时直接开启输出。
 * JM_OK 表示启动过渡已接受；下一更新点开始低侧预充，
 * 第三个更新点切换中性矢量并置 armed。预充 MOE 持续至少 95us，
 * 须由 ARM 之后第三个完整有效采样帧确认运行，过渡预算应包含请求当帧。
 * 板级输出验收宏为 0 时返回 JM_NOT_READY，不开启功率输出。 */
jm_status_t BSP_PWM_Arm(uint32_t expected_stop_epoch);
/* 由控制入口正常关闭输出，不清除故障，也不重置 stop_epoch。 */
jm_status_t BSP_PWM_Disarm(void);

/* 紧急关断路径，可从任务以及受支持的故障或快速中断上下文调用。
 * 立即强制输出无效，作废待生效的暂存值，置位 latched_stop，按位或合并故障位，
 * 递增 stop_epoch，并记录 last_stop_us。
 * Trip(0) 表示 STOP，其锁存和代次行为完全相同。
 * 每次调用均使代次递增一次，即使输出已经停止。执行时间有界且不阻塞；
 * 禁止使用 RTOS 锁，也不能等待快速控制入口。 */
void BSP_PWM_Trip(motor_faults_t faults);
/* 用于致命 NMI、HardFault 或复位路径：直接强制硬件输出无效，
 * 不访问普通队列、锁或共享安全状态记录。
 * 调用后必须停机或复位，不能恢复控制运行。 */
void BSP_PWM_FatalDisable(void);

/* 仅由快速控制入口在确认应用层安全条件后调用。
 * 原子检查代次匹配且输出已关闭，再清除故障和 latched_stop。
 * 不改变代次，也不使能桥臂；不得覆盖期间发生的新 Trip。
 * 代次过期时返回 JM_STALE。 */
jm_status_t BSP_PWM_ClearFault(uint32_t expected_stop_epoch);
/* 获取一致快照，执行时间有界，可在任务和中断上下文中调用。 */
jm_status_t BSP_PWM_GetSafetyState(bsp_pwm_safety_state_t *state);

/* 供 ADC 后端取得同一次触发的时间约束，不能由业务层猜测定时器相位。 */
typedef struct {
    uint32_t trigger_us;
    uint32_t target_update_seq;
    uint32_t commit_deadline_us;
    uint8_t valid_mask;
} bsp_pwm_sample_context_t;
jm_status_t BSP_PWM_GetSampleContext(bsp_pwm_sample_context_t *context);
/* 由 TIM1_UP_TIM16_IRQHandler 转发；优先级 4，不调用 RTOS。 */
void BSP_PWM_UpdateIRQHandler(void);

#endif

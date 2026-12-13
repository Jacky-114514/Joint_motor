#ifndef BSP_I2C_H
#define BSP_I2C_H

#include <stddef.h>
#include <stdint.h>
#include "jm_status.h"

typedef struct {
    uint32_t transaction_id;
    uint8_t address_7bit;       /* 未左移的 7 位地址；仅额外允许 MT6701 的出厂地址 0x06 */
    const uint8_t *tx_data;
    size_t tx_length;
    uint8_t *rx_data;
    size_t rx_length;
    uint32_t timeout_us;       /* 非零且小于 2^31；覆盖事务的所有阶段 */
} bsp_i2c_transaction_t;

typedef enum {
    BSP_I2C_TRANSFER_COMPLETE = 0,
    BSP_I2C_TRANSFER_CANCELLED,
    BSP_I2C_TRANSFER_TIMEOUT,
    BSP_I2C_TRANSFER_BUS_ERROR
} bsp_i2c_transfer_result_t;

typedef struct {
    uint32_t transaction_id;
    bsp_i2c_transfer_result_t result;
    uint32_t started_us;
    uint32_t completed_us;
    size_t received_length;
    uint32_t error_flags;      /* 适配器诊断标志，不使用 HAL 错误类型 */
} bsp_i2c_completion_t;

/* 仅作为轻量唤醒提示；可在总线或 DMA 中断中执行，也可在管理任务中完成
 * 超时或取消处理时执行。禁止等待或重入 I2C 接口。
 * Tasks 注册不暴露调度器类型的通知适配函数。事务结果始终以轮询接口为准，
 * 因此通知被合并不会丢失完成结果。 */
typedef void (*bsp_i2c_notify_t)(void *user);

/* Init/Submit/PollCompletion/ServiceTimeout/Cancel 由同一个管理任务调用。
 * 所选平台后端负责时序、引脚以及全部中断或 DMA 配置。 */
jm_status_t BSP_I2C_Init(bsp_i2c_notify_t notify, void *user);
/* 最多允许一个正在执行或已完成但尚未取走结果的事务。
 * 返回 JM_OK 时复制事务描述，但借用收发缓冲区直至 PollCompletion 取走完成结果。
 * 管理任务不得提前修改或释放缓冲区。
 * 先写后读使用重复 START；长度为零的传输方向会被跳过。
 * 收发长度同时为零属于无效参数。拒绝事务时不保留任何指针。
 * 使用 DMA 时，所需的缓存维护和对齐适配由 BSP 负责。 */
jm_status_t BSP_I2C_Submit(const bsp_i2c_transaction_t *transaction);
/* JM_OK 表示取走唯一的完成记录，并解除对所有缓冲区的借用；
 * 传输本身的结果由 completion->result 表示。JM_EMPTY 不取走任何记录。
 * 只有硬件或 DMA 已停止访问缓冲区后，才允许发布完成记录。
 * 仅当结果为 TRANSFER_COMPLETE 且实际长度符合请求时，接收数据才是完整有效样本；
 * 不得把部分数据、错误结果或已取消事务的数据当作有效样本。 */
jm_status_t BSP_I2C_PollCompletion(bsp_i2c_completion_t *completion);
/* 由管理任务执行的非阻塞服务；除收到通知时调用外，还须按有界周期唤醒并调用，
 * 避免总线中断丢失导致无法处理超时。
 * 到期后发起中止或恢复，不得忙等总线或中断推进。 */
jm_status_t BSP_I2C_ServiceTimeout(uint32_t now_us);
/* 异步取消指定事务。JM_OK 只表示取消请求已接受，不表示缓冲区已经可以复用；
 * 仍必须通过 PollCompletion 取得最终结果。若硬件完成先于取消发生，则保留完成结果。
 * 最终完成结果被轮询接口取走后，后端不得再访问这些缓冲区。 */
jm_status_t BSP_I2C_Cancel(uint32_t transaction_id);
/* 由 Core 的 I2C1_EV / I2C1_ER 中断入口转调。 */
void BSP_I2C_EventIRQHandler(void);
void BSP_I2C_ErrorIRQHandler(void);

#endif

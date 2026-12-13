#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "jm_status.h"

#define BSP_FDCAN_MAX_DATA_LENGTH 64U

/* 传输元数据结构，不是用于线上发送的打包协议结构。不表示也不接受 RTR 远程帧。
 * 时间戳为本地适配器的接收时刻；发送方时间、主机序号和会话字段由 Protocol 负责。 */
typedef struct {
    uint32_t id;
    bool extended_id;
    bool fd;
    bool brs;
    uint8_t length; /* 实际字节数，不是 DLC 编码 */
    uint8_t data[BSP_FDCAN_MAX_DATA_LENGTH];
    uint32_t timestamp_us;
} bsp_can_frame_t;

typedef enum {
    BSP_FDCAN_FIFO0 = 0, /* 普通收包，中断搬运到任务接收队列。 */
    BSP_FDCAN_FIFO1      /* 高优先级收包，直接调用快速回调。 */
} bsp_fdcan_rx_fifo_t;

typedef struct {
    uint32_t id;
    uint32_t mask;
    bool extended_id;
    bsp_fdcan_rx_fifo_t fifo;
} bsp_fdcan_filter_t;

/* 在优先级 1 的 FIFO1 中断内同步调用；禁止阻塞、调用 RTOS 或发送 CAN。
 * 帧指针仅在回调期间有效。BSP 不解释协议，回调须自行验证业务内容。
 * 回调结束后由低优先级 IT0 延后触发普通 notify。 */
typedef void (*bsp_fdcan_priority_rx_t)(const bsp_can_frame_t *frame, void *user);

typedef struct {
    uint32_t nominal_bitrate;
    uint32_t data_bitrate;
    bool allow_fd;
    bool allow_brs;
    const bsp_fdcan_filter_t *filters;
    size_t filter_count;
    bsp_fdcan_priority_rx_t priority_rx;
    void *priority_user;
} bsp_fdcan_config_t;

typedef struct {
    uint32_t rx_ring_dropped;
    uint32_t rx_hardware_lost;
    uint32_t rejected_frames;
    uint32_t tx_errors;
    bool bus_off;
} bsp_fdcan_diagnostics_t;

/* 仅由优先级 6 的 IT0 中断提供唤醒提示，不得阻塞。可包含 FIFO1 的延后通知。
 * 任务唤醒后须通过 TryReceive 读完 FIFO0 待处理帧，
 * 并定期检查诊断信息。该回调不暴露 RTOS 类型。 */
typedef void (*bsp_fdcan_notify_t)(void *user);

/* 仅由 CommTask 管理。Init 期间复制过滤器配置，不默认放行未匹配的帧；
 * 请求的时序或过滤配置必须得到支持，否则返回错误。
 * Start 独立于初始化，使 Tasks 可以先完成所有队列的连接。 */
jm_status_t BSP_FDCAN_Init(const bsp_fdcan_config_t *config,
                          bsp_fdcan_notify_t notify, void *user);
jm_status_t BSP_FDCAN_Start(void);
/* 仅 FIFO0 数据流为中断生产者 -> 固定容量环形队列 -> CommTask 消费者。
 * JM_OK 表示已复制出完整帧；JM_EMPTY 时调用方不得使用输出值。
 * 环形队列满时丢弃新帧，保持已入队帧的顺序，并递增诊断计数。
 * 即使没有接收帧，也必须能够查询到硬件溢出和总线关闭状态。 */
jm_status_t BSP_FDCAN_TryReceive(bsp_can_frame_t *frame);
/* JM_OK 表示已复制到硬件发送缓冲区，不代表远端应用已经收到或确认。
 * 内部不设置无限容量的软件发送队列；JM_BUSY 允许应用在明确截止时间内重试。
 * 返回后调用方即可复用原存储。发送时忽略 timestamp_us。
 * 必须校验 ID：经典 CAN 长度不超过 8，FD 长度只能为 0..8/12/16/20/24/32/48/64。
 * BRS 要求使用 FD 且板级硬件支持。禁止静默截断或填充数据。 */
jm_status_t BSP_FDCAN_TrySend(const bsp_can_frame_t *frame);
jm_status_t BSP_FDCAN_GetDiagnostics(bsp_fdcan_diagnostics_t *diagnostics);
/* IT0 优先级 6，仅处理 FIFO0 和错误/延后通知；每次最多搬运 3 帧。 */
void BSP_FDCAN_IRQHandler(void);
/* IT1 优先级 1，仅处理 FIFO1；每次最多调用 3 次快速回调，不调用 RTOS。
 * 两个入口独立清除各自事件，均不使用 HAL 的共享中断分发器。 */
void BSP_FDCAN_PriorityIRQHandler(void);

#endif

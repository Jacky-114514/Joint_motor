#ifndef HOST_PROTOCOL_H
#define HOST_PROTOCOL_H

#include <stddef.h>
#include "bsp_fdcan.h"
#include "motor_types.h"

typedef enum {
    HOST_COMMAND_HEARTBEAT = 0,
    HOST_COMMAND_SETPOINT,
    HOST_COMMAND_CONTROL_REQUEST,
    HOST_COMMAND_STOP,
    HOST_COMMAND_HELLO,
    HOST_COMMAND_CONFIRM
} host_command_kind_t;

/* 解码后的内部命令，不代表线上报文格式。影响运行的消息必须显式携带
 * 已协商的会话和当前停止代次；不得在解码或出队时，给排队中的旧 CAN 帧
 * 重新填入新的停止代次。 */
typedef struct {
    uint32_t session_id;
    uint32_t host_sequence;
    uint32_t received_us; /* CAN 帧的原始接收时刻。 */
    uint32_t expected_stop_epoch;
    host_command_kind_t kind;
    union {
        motor_setpoint_t setpoint;
        control_request_t request;
        uint32_t challenge[2];
    } payload;
} host_command_t;

/* 内部任务和应答缓存使用的处理阶段，不直接作为线上字段发送。 */
typedef enum {
    HOST_REPLY_ACCEPTED = 0, /* 已入队，尚未实际执行。 */
    HOST_REPLY_APPLIED,
    HOST_REPLY_REJECTED,
    HOST_REPLY_BUSY,
    HOST_REPLY_CHALLENGE
} host_reply_stage_t;

typedef struct {
    uint32_t session_id;
    uint32_t host_sequence;
    host_reply_stage_t stage;
    jm_status_t result;
    motor_state_t state;
    motor_faults_t faults;
    uint32_t stop_epoch;
    uint32_t challenge[2];
} host_reply_t;

#define HOST_PROTOCOL_MAX_PACKET 96U
#define HOST_PROTOCOL_MAX_FRAMES 16U
#define HOST_PROTOCOL_STOP_ID(node) (0x080U + (uint32_t)(node))
#define HOST_PROTOCOL_COMMAND_ID(node) (0x100U + (uint32_t)(node))
#define HOST_PROTOCOL_REPLY_ID(node) (0x200U + (uint32_t)(node))
#define HOST_PROTOCOL_TELEMETRY_ID(node) (0x280U + (uint32_t)(node))

/* 候选 v1 技术格式见 docs/can_protocol_v1_wire.md，尚待用户确认。 */

/* 线上协议格式单独规定 ID、字节序、缩放、经典 CAN/FD、分包、重试和会话方式。
 * 公共头为 15 字节，不含版本字段或应用层 CRC；CAN 链路 CRC 由控制器处理。
 * 不得通过 memcpy 将 C 结构体直接发送到总线。
 * Feed 可以接收分包片段；返回 JM_EMPTY 表示尚未形成完整命令。 */
jm_status_t HostProtocol_Init(uint8_t node_id);
/* 无共享重组状态的纯检查，可在高优先级中断中调用，不依赖 Init。 */
bool HostProtocol_IsStopFrame(const bsp_can_frame_t *frame, uint8_t node_id);
jm_status_t HostProtocol_Feed(const bsp_can_frame_t *frame,
                              host_command_t *command);
/* REPLY(0x80) 仅含公共头，表示收到，不承诺入队或执行成功。
 * 成功握手挑战编码为 CHALLENGE(0x82)，两者共用应答 CAN ID。
 * 内部阶段及结果不发送，状态与故障详情通过周期遥测传输。 */
jm_status_t HostProtocol_EncodeReply(const host_reply_t *reply,
                                    bsp_can_frame_t *frames, size_t capacity,
                                    size_t *frame_count);
/* 当前会话由 CommTask 显式传入，Protocol 不读取设备层会话状态。 */
jm_status_t HostProtocol_EncodeTelemetry(const motor_snapshot_t *snapshot,
                                        uint32_t session_id,
                                        bsp_can_frame_t *frames, size_t capacity,
                                        size_t *frame_count);

#endif

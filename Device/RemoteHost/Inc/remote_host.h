#ifndef REMOTE_HOST_H
#define REMOTE_HOST_H

#include <stdbool.h>
#include "host_protocol.h"

typedef struct {
    bool online;
    uint32_t session_id;
    uint32_t last_valid_message_us;
    uint32_t last_host_sequence;
} remote_host_state_t;

/* 会话跟踪状态由 CommTask 独占管理。重复或乱序命令不得重复执行，
 * 重复的可靠请求复用已缓存的应答。
 * 仅接受的会话消息可以刷新在线状态；本模块不得使能电机或写入 PWM。 */
void RemoteHost_Reset(void);
/* HELLO 前由应用先停止输出；随机数失败则拒绝新会话。挑战有效期为 2 秒。 */
jm_status_t RemoteHost_CreateChallenge(uint32_t session_id, uint32_t now_us,
                                       uint32_t challenge[2]);
jm_status_t RemoteHost_Confirm(uint32_t session_id, const uint32_t challenge[2],
                              uint32_t now_us);
/* 仅在通信协议完成一次新的握手后调用。
 * 不得仅凭任意命令携带的会话字段，就将其认定为已建立的新会话。 */
jm_status_t RemoteHost_BeginSession(uint32_t session_id, uint32_t now_us);
jm_status_t RemoteHost_Accept(const host_command_t *command, uint32_t now_us);
jm_status_t RemoteHost_RememberReply(const host_reply_t *reply);
jm_status_t RemoteHost_FindReply(uint32_t session_id, uint32_t host_sequence,
                                host_reply_t *reply);
void RemoteHost_GetState(remote_host_state_t *state);
/* 本模块内部不创建 RTOS 定时器，由 CommTask 周期唤醒后调用。 */
bool RemoteHost_IsTimedOut(uint32_t now_us, uint32_t timeout_us);

#endif

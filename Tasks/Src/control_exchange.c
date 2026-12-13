#include "control_exchange.h"
#include "app_config.h"
#include "bsp_system.h"
#include <string.h>

typedef enum { REQUEST_EMPTY, REQUEST_PENDING, REQUEST_ACTIVE, REQUEST_DONE } request_state_t;
static encoder_sample_t encoder;
static motor_setpoint_t setpoint;
static motor_snapshot_t snapshot;
static bool encoder_ready, setpoint_ready, snapshot_ready;
static control_request_t request;
static control_request_result_t result;
static request_state_t request_state;
static host_command_t command_queue[APP_COMMAND_QUEUE_CAPACITY];
static host_reply_t reply_queue[APP_REPLY_QUEUE_CAPACITY];
static uint32_t command_read, command_write, command_count;
static uint32_t reply_read, reply_write, reply_count, reply_reserved;

void ControlExchange_Init(void)
{
    bsp_irq_key_t key = BSP_CriticalEnter();
    encoder_ready = setpoint_ready = snapshot_ready = false;
    request_state = REQUEST_EMPTY;
    command_read = command_write = command_count = 0U;
    reply_read = reply_write = reply_count = reply_reserved = 0U;
    BSP_CriticalExit(key);
}

void ControlExchange_PublishEncoder(const encoder_sample_t *value)
{
    if (value == NULL) return;
    bsp_irq_key_t key = BSP_CriticalEnter();
    encoder = *value;
    encoder_ready = true;
    BSP_CriticalExit(key);
}

bool ControlExchange_ReadEncoder(encoder_sample_t *value)
{
    if (value == NULL) return false;
    bsp_irq_key_t key = BSP_CriticalEnter();
    bool ready = encoder_ready;
    if (ready) *value = encoder;
    BSP_CriticalExit(key);
    return ready;
}

jm_status_t ControlExchange_PublishSetpoint(const motor_setpoint_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t advance = value->sequence - setpoint.sequence;
    if (setpoint_ready && (advance == 0U || advance >= UINT32_C(0x80000000))) {
        BSP_CriticalExit(key);
        return JM_STALE;
    }
    setpoint = *value;
    setpoint_ready = true;
    BSP_CriticalExit(key);
    return JM_OK;
}

bool ControlExchange_ReadSetpoint(motor_setpoint_t *value)
{
    if (value == NULL) return false;
    bsp_irq_key_t key = BSP_CriticalEnter();
    bool ready = setpoint_ready;
    if (ready) *value = setpoint;
    BSP_CriticalExit(key);
    return ready;
}

bool ControlExchange_ReadFastInputs(encoder_sample_t *angle, motor_setpoint_t *target,
                                    bool *request_pending)
{
    if (angle == NULL || target == NULL || request_pending == NULL) return false;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (encoder_ready) *angle = encoder;
    else *angle = (encoder_sample_t){0};
    bool ready = setpoint_ready;
    if (ready) *target = setpoint;
    *request_pending = request_state == REQUEST_PENDING;
    BSP_CriticalExit(key);
    return ready;
}

jm_status_t ControlExchange_TryRequest(const control_request_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (request_state != REQUEST_EMPTY) {
        BSP_CriticalExit(key);
        return JM_BUSY;
    }
    request = *value;
    request_state = REQUEST_PENDING;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_TryBeginRequest(control_request_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (request_state != REQUEST_PENDING) {
        BSP_CriticalExit(key);
        return JM_EMPTY;
    }
    *value = request;
    request_state = REQUEST_ACTIVE;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_CompleteRequest(const control_request_result_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (request_state != REQUEST_ACTIVE || value->request_id != request.request_id) {
        BSP_CriticalExit(key);
        return JM_STALE;
    }
    result = *value;
    request_state = REQUEST_DONE;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_TryTakeResult(control_request_result_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (request_state != REQUEST_DONE) {
        BSP_CriticalExit(key);
        return JM_EMPTY;
    }
    *value = result;
    request_state = REQUEST_EMPTY;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_AbortRequestAfterQuiesce(jm_status_t reason,
                                                   uint32_t epoch,
                                                   motor_faults_t faults)
{
    if (reason == JM_OK) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (request_state == REQUEST_PENDING || request_state == REQUEST_ACTIVE) {
        result = (control_request_result_t){request.request_id, reason,
                                           MOTOR_STATE_FAULT, faults, epoch};
        request_state = REQUEST_DONE;
    }
    BSP_CriticalExit(key);
    return JM_OK;
}

/* nano 库的大块 memcpy 逐字节复制。这里按字传送，缩短关中断时间。
 * 用固定长度 memcpy 让编译器生成字读写，同时遵守 C 的别名规则。 */
static void copy_snapshot(motor_snapshot_t *to, const motor_snapshot_t *from)
{
    _Static_assert(sizeof(*to) % sizeof(uint32_t) == 0U, "快照大小必须为整字");
    for (size_t i = 0; i < sizeof(*to); i += sizeof(uint32_t)) {
        memcpy((unsigned char *)to + i, (const unsigned char *)from + i, sizeof(uint32_t));
    }
}

void ControlExchange_PublishSnapshot(const motor_snapshot_t *value)
{
    if (value == NULL) return;
    bsp_irq_key_t key = BSP_CriticalEnter();
    copy_snapshot(&snapshot, value);
    snapshot_ready = true;
    BSP_CriticalExit(key);
}

bool ControlExchange_ReadSnapshot(motor_snapshot_t *value)
{
    if (value == NULL) return false;
    bsp_irq_key_t key = BSP_CriticalEnter();
    bool ready = snapshot_ready;
    if (ready) copy_snapshot(value, &snapshot);
    BSP_CriticalExit(key);
    return ready;
}

jm_status_t ControlExchange_TryPostCommand(const host_command_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    /* 每个已接受命令预留一个最终应答位置，可靠结果不会被遥测挤掉。 */
    if (command_count == APP_COMMAND_QUEUE_CAPACITY ||
        reply_count + reply_reserved == APP_REPLY_QUEUE_CAPACITY) {
        BSP_CriticalExit(key);
        return JM_QUEUE_FULL;
    }
    command_queue[command_write] = *value;
    command_write = (command_write + 1U) % APP_COMMAND_QUEUE_CAPACITY;
    command_count++;
    reply_reserved++;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_TryTakeCommand(host_command_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (command_count == 0U) {
        BSP_CriticalExit(key);
        return JM_EMPTY;
    }
    *value = command_queue[command_read];
    command_read = (command_read + 1U) % APP_COMMAND_QUEUE_CAPACITY;
    command_count--;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_TryPostReply(const host_reply_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (reply_reserved == 0U || reply_count == APP_REPLY_QUEUE_CAPACITY) {
        BSP_CriticalExit(key);
        return JM_QUEUE_FULL;
    }
    reply_queue[reply_write] = *value;
    reply_write = (reply_write + 1U) % APP_REPLY_QUEUE_CAPACITY;
    reply_reserved--;
    reply_count++;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t ControlExchange_TryTakeReply(host_reply_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (reply_count == 0U) {
        BSP_CriticalExit(key);
        return JM_EMPTY;
    }
    *value = reply_queue[reply_read];
    reply_read = (reply_read + 1U) % APP_REPLY_QUEUE_CAPACITY;
    reply_count--;
    BSP_CriticalExit(key);
    return JM_OK;
}

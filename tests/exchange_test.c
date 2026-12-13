#include "app_config.h"
#include "bsp_system.h"
#include "control_exchange.h"

#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); exit(1); \
} } while (0)

/* 本机替身只检查成对、嵌套和状态恢复；真实中断屏蔽时延须在目标板验证。 */
static uint32_t critical_depth, critical_entries;

bsp_irq_key_t BSP_CriticalEnter(void)
{
    bsp_irq_key_t previous = critical_depth;
    ++critical_depth;
    ++critical_entries;
    return previous;
}

void BSP_CriticalExit(bsp_irq_key_t previous)
{
    CHECK(critical_depth == previous + 1U);
    critical_depth = previous;
}

static void test_latest_mailboxes(void)
{
    ControlExchange_Init();
    encoder_sample_t angle = {0};
    motor_setpoint_t target = {0};
    motor_snapshot_t snapshot = {0};
    bool pending = true;
    angle.valid = true;
    CHECK(!ControlExchange_ReadFastInputs(&angle, &target, &pending));
    CHECK(!angle.valid && !pending);
    CHECK(!ControlExchange_ReadEncoder(&angle));
    CHECK(!ControlExchange_ReadSetpoint(&target));
    CHECK(!ControlExchange_ReadSnapshot(&snapshot));
    CHECK(ControlExchange_PublishSetpoint(NULL) == JM_INVALID_ARGUMENT);
    ControlExchange_PublishEncoder(NULL);
    ControlExchange_PublishSnapshot(NULL);
    CHECK(!ControlExchange_ReadEncoder(NULL));
    CHECK(!ControlExchange_ReadSetpoint(NULL));
    CHECK(!ControlExchange_ReadSnapshot(NULL));

    angle = (encoder_sample_t){.stamp = {42U, 1234U}, .mechanical_angle_rad = 1.0f,
        .acquisition_us = 80U, .valid = true};
    ControlExchange_PublishEncoder(&angle);
    angle.mechanical_angle_rad = 2.0f;
    CHECK(ControlExchange_ReadEncoder(&angle));
    CHECK(angle.mechanical_angle_rad == 1.0f && angle.stamp.sequence == 42U);
    angle.stamp.sequence = 43U;
    angle.mechanical_angle_rad = 2.0f;
    ControlExchange_PublishEncoder(&angle);
    CHECK(ControlExchange_ReadEncoder(&angle) && angle.stamp.sequence == 43U);
    CHECK(angle.mechanical_angle_rad == 2.0f);

    const uint32_t sequence[] = {UINT32_MAX - 1U, UINT32_MAX, 0U, 1U};
    for (unsigned int i = 0U; i < 4U; ++i) {
        target = (motor_setpoint_t){.sequence = sequence[i], .received_us = 100U,
            .published_us = 200U + i, .expected_stop_epoch = 7U, .iq_a = (float)i};
        CHECK(ControlExchange_PublishSetpoint(&target) == JM_OK);
        target.iq_a = -1.0f;
        CHECK(ControlExchange_ReadSetpoint(&target));
        CHECK(target.sequence == sequence[i] && target.iq_a == (float)i);
        CHECK(target.received_us == 100U && target.expected_stop_epoch == 7U);
    }
    CHECK(ControlExchange_PublishSetpoint(&target) == JM_STALE);
    target.sequence = UINT32_MAX;
    CHECK(ControlExchange_PublishSetpoint(&target) == JM_STALE);
    target.sequence = UINT32_C(0x80000001);
    CHECK(ControlExchange_PublishSetpoint(&target) == JM_STALE);
    CHECK(ControlExchange_ReadSetpoint(&target) && target.sequence == 1U);
    const control_request_t request = {.request_id = 7U};
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
    uint32_t before = critical_entries;
    CHECK(ControlExchange_ReadFastInputs(&angle, &target, &pending));
    CHECK(pending && angle.stamp.sequence == 43U && target.sequence == 1U);
    CHECK(critical_entries == before + 1U && critical_depth == 0U);

    snapshot.stamp.sequence = 5U;
    snapshot.stop_epoch = 9U;
    snapshot.position = (motor_position_t){3, 0.25f};
    ControlExchange_PublishSnapshot(&snapshot);
    snapshot.position.turns = 0;
    CHECK(ControlExchange_ReadSnapshot(&snapshot));
    CHECK(snapshot.position.turns == 3 && snapshot.position.angle_rad == 0.25f);
    CHECK(snapshot.stop_epoch == 9U && snapshot.stamp.sequence == 5U);
    ControlExchange_Init();
    CHECK(!ControlExchange_ReadSetpoint(&target));
    target.sequence = 0U;
    CHECK(ControlExchange_PublishSetpoint(&target) == JM_OK);
}

static void test_request_lifetime(void)
{
    ControlExchange_Init();
    control_request_t request = {.request_id = 42U, .expected_stop_epoch = 8U,
        .kind = CONTROL_REQUEST_CALIBRATE_CURRENT};
    control_request_t taken;
    control_request_result_t result = {.request_id = 42U, .result = JM_OK,
        .state = MOTOR_STATE_READY, .stop_epoch = 8U};
    control_request_result_t received;
    CHECK(ControlExchange_TryRequest(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryBeginRequest(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_CompleteRequest(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryTakeResult(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryBeginRequest(&taken) == JM_EMPTY);
    CHECK(ControlExchange_TryTakeResult(&received) == JM_EMPTY);
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
    request.request_id = 43U;
    CHECK(ControlExchange_TryRequest(&request) == JM_BUSY);
    CHECK(ControlExchange_CompleteRequest(&result) == JM_STALE);
    CHECK(ControlExchange_TryBeginRequest(&taken) == JM_OK && taken.request_id == 42U);
    CHECK(ControlExchange_TryBeginRequest(&taken) == JM_EMPTY);
    CHECK(ControlExchange_TryRequest(&request) == JM_BUSY);
    CHECK(ControlExchange_TryTakeResult(&received) == JM_EMPTY);
    result.request_id = 43U;
    CHECK(ControlExchange_CompleteRequest(&result) == JM_STALE);
    result.request_id = 42U;
    CHECK(ControlExchange_CompleteRequest(&result) == JM_OK);
    CHECK(ControlExchange_CompleteRequest(&result) == JM_STALE);
    CHECK(ControlExchange_TryRequest(&request) == JM_BUSY);
    CHECK(ControlExchange_TryTakeResult(&received) == JM_OK);
    CHECK(received.request_id == 42U && received.state == MOTOR_STATE_READY);
    CHECK(ControlExchange_TryTakeResult(&received) == JM_EMPTY);
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
}

static void test_quiesced_abort(void)
{
    for (unsigned int active = 0U; active < 2U; ++active) {
        ControlExchange_Init();
        control_request_t request = {.request_id = 100U + active};
        control_request_result_t received;
        CHECK(ControlExchange_AbortRequestAfterQuiesce(JM_TIMEOUT, 3U, MOTOR_FAULT_ADC_FRAME) == JM_OK);
        CHECK(ControlExchange_TryTakeResult(&received) == JM_EMPTY);
        CHECK(ControlExchange_TryRequest(&request) == JM_OK);
        CHECK(ControlExchange_AbortRequestAfterQuiesce(JM_OK, 3U, 0U) == JM_INVALID_ARGUMENT);
        if (active) CHECK(ControlExchange_TryBeginRequest(&request) == JM_OK);
        CHECK(ControlExchange_AbortRequestAfterQuiesce(JM_TIMEOUT, 3U, MOTOR_FAULT_ADC_FRAME) == JM_OK);
        CHECK(ControlExchange_TryRequest(&request) == JM_BUSY);
        /* 重复恢复不能覆盖已经完成的错误原因或停止代次。 */
        CHECK(ControlExchange_AbortRequestAfterQuiesce(JM_IO_ERROR, 4U, MOTOR_FAULT_DRIVER) == JM_OK);
        CHECK(ControlExchange_TryTakeResult(&received) == JM_OK);
        CHECK(received.request_id == 100U + active && received.result == JM_TIMEOUT);
        CHECK(received.state == MOTOR_STATE_FAULT && received.stop_epoch == 3U);
        CHECK(received.faults == MOTOR_FAULT_ADC_FRAME);
    }
    ControlExchange_Init();
    control_request_t request = {.request_id = 77U};
    control_request_result_t completed = {.request_id = 77U, .result = JM_OK,
        .state = MOTOR_STATE_READY, .stop_epoch = 12U};
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
    CHECK(ControlExchange_TryBeginRequest(&request) == JM_OK);
    CHECK(ControlExchange_CompleteRequest(&completed) == JM_OK);
    CHECK(ControlExchange_AbortRequestAfterQuiesce(JM_TIMEOUT, 13U, MOTOR_FAULT_DRIVER) == JM_OK);
    CHECK(ControlExchange_TryTakeResult(&completed) == JM_OK);
    CHECK(completed.result == JM_OK && completed.stop_epoch == 12U && completed.state == MOTOR_STATE_READY);
}

static void test_reliable_fifo(void)
{
    CHECK(APP_REPLY_QUEUE_CAPACITY == 16U);
    CHECK(APP_COMMAND_QUEUE_CAPACITY >= APP_REPLY_QUEUE_CAPACITY);
    ControlExchange_Init();
    host_command_t command = {0}, taken;
    host_reply_t reply = {0}, received;
    CHECK(ControlExchange_TryPostCommand(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryTakeCommand(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryPostReply(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryTakeReply(NULL) == JM_INVALID_ARGUMENT);
    CHECK(ControlExchange_TryTakeCommand(&taken) == JM_EMPTY);
    CHECK(ControlExchange_TryTakeReply(&received) == JM_EMPTY);
    CHECK(ControlExchange_TryPostReply(&reply) == JM_QUEUE_FULL);
    for (uint32_t i = 0U; i < APP_REPLY_QUEUE_CAPACITY; ++i) {
        command.host_sequence = i;
        command.received_us = 100U + i;
        CHECK(ControlExchange_TryPostCommand(&command) == JM_OK);
    }
    CHECK(ControlExchange_TryPostCommand(&command) == JM_QUEUE_FULL);
    for (uint32_t i = 0U; i < APP_REPLY_QUEUE_CAPACITY; ++i) {
        CHECK(ControlExchange_TryTakeCommand(&taken) == JM_OK);
        CHECK(taken.host_sequence == i && taken.received_us == 100U + i);
    }
    /* 命令已经出队，但最终应答尚未生成，预留位置仍必须占用。 */
    CHECK(ControlExchange_TryPostCommand(&command) == JM_QUEUE_FULL);
    for (uint32_t i = 0U; i < APP_REPLY_QUEUE_CAPACITY; ++i) {
        reply.host_sequence = i;
        CHECK(ControlExchange_TryPostReply(&reply) == JM_OK);
    }
    CHECK(ControlExchange_TryPostReply(&reply) == JM_QUEUE_FULL);
    CHECK(ControlExchange_TryPostCommand(&command) == JM_QUEUE_FULL);
    CHECK(ControlExchange_TryTakeReply(&received) == JM_OK && received.host_sequence == 0U);
    command.host_sequence = 16U;
    CHECK(ControlExchange_TryPostCommand(&command) == JM_OK);
    CHECK(ControlExchange_TryPostCommand(&command) == JM_QUEUE_FULL);
    CHECK(ControlExchange_TryTakeCommand(&taken) == JM_OK && taken.host_sequence == 16U);
    reply.host_sequence = 16U;
    CHECK(ControlExchange_TryPostReply(&reply) == JM_OK);
    for (uint32_t i = 1U; i <= APP_REPLY_QUEUE_CAPACITY; ++i) {
        CHECK(ControlExchange_TryTakeReply(&received) == JM_OK && received.host_sequence == i);
    }
    CHECK(ControlExchange_TryTakeReply(&received) == JM_EMPTY);
    /* 多次跨过物理数组末端，验证两个环形队列独立回绕。 */
    for (uint32_t i = 0U; i < 100U; ++i) {
        command.host_sequence = i + 1000U;
        CHECK(ControlExchange_TryPostCommand(&command) == JM_OK);
        CHECK(ControlExchange_TryTakeCommand(&taken) == JM_OK);
        CHECK(taken.host_sequence == i + 1000U);
        reply.host_sequence = taken.host_sequence;
        CHECK(ControlExchange_TryPostReply(&reply) == JM_OK);
        CHECK(ControlExchange_TryTakeReply(&received) == JM_OK);
        CHECK(received.host_sequence == i + 1000U);
    }
}

int main(void)
{
    test_latest_mailboxes();
    test_request_lifetime();
    test_quiesced_abort();
    test_reliable_fifo();
    CHECK(critical_depth == 0U && critical_entries > 0U);
    puts("control-exchange mailbox/request/FIFO tests passed");
    return 0;
}

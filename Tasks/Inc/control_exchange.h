#ifndef CONTROL_EXCHANGE_H
#define CONTROL_EXCHANGE_H

#include "host_protocol.h"
#include "motor_types.h"

/* 数据所有权、容量和临界区约定见 docs/concurrency.md。
 * 所有 Try/Publish/Read 函数的执行时间均有上界且不阻塞。
 * 实现按值复制数据，不得跨执行上下文借用任务栈对象的指针。 */
void ControlExchange_Init(void);

/* EncoderTask 为唯一写者，快速控制环为唯一读者；启动时数据无效。 */
void ControlExchange_PublishEncoder(const encoder_sample_t *sample);
bool ControlExchange_ReadEncoder(encoder_sample_t *sample);

/* SupervisorTask 为唯一写者，按设计允许新目标覆盖旧目标。
 * 保留原始 received_us 和 expected_stop_epoch；发布或重复接收命令
 * 均不得延长旧目标的有效期。 */
jm_status_t ControlExchange_PublishSetpoint(const motor_setpoint_t *setpoint);
bool ControlExchange_ReadSetpoint(motor_setpoint_t *setpoint);

/* ADC 快环一次读取两份输入和请求提示。返回目标是否就绪，未发布的编码器置为无效。 */
bool ControlExchange_ReadFastInputs(encoder_sample_t *angle, motor_setpoint_t *target,
                                    bool *request_pending);

/* 同时只允许一个未完成操作。标定期间请求槽持续占用，
 * 直至最终结果被取走；请求和结果均不得被覆盖。 */
jm_status_t ControlExchange_TryRequest(const control_request_t *request);
jm_status_t ControlExchange_TryBeginRequest(control_request_t *request);
jm_status_t ControlExchange_CompleteRequest(const control_request_result_t *result);
jm_status_t ControlExchange_TryTakeResult(control_request_result_t *result);
/* 恢复管理者的例外入口：仅在 PWM 已关闭、触发已停止、所有 ADC 回调均已静止后调用。
 * 将尚未处理或正在执行的请求以错误结果结束，结果状态为 FAULT，
 * 同时保留任何已经完成的结果。
 * 不得与 TryBeginRequest/CompleteRequest 并发运行，也不得执行控制操作。 */
jm_status_t ControlExchange_AbortRequestAfterQuiesce(jm_status_t reason,
                                                   uint32_t stop_epoch,
                                                   motor_faults_t faults);

/* 快速控制环降频发布快照；任务先复制快照，再进行格式化处理。 */
void ControlExchange_PublishSnapshot(const motor_snapshot_t *snapshot);
bool ControlExchange_ReadSnapshot(motor_snapshot_t *snapshot);

/* CommTask -> SupervisorTask 的固定容量 FIFO；STOP 改走 Tasks_RequestStop。
 * 接受可靠请求时还需预留最终应答槽；无法预留时，
 * 在接受操作之前返回 BUSY/QUEUE_FULL。 */
jm_status_t ControlExchange_TryPostCommand(const host_command_t *command);
jm_status_t ControlExchange_TryTakeCommand(host_command_t *command);
/* SupervisorTask -> CommTask 的可靠结果使用固定容量 FIFO；队列拥塞
 * 必须反馈到命令接收环节。遥测不使用此队列。 */
jm_status_t ControlExchange_TryPostReply(const host_reply_t *reply);
jm_status_t ControlExchange_TryTakeReply(host_reply_t *reply);

#endif

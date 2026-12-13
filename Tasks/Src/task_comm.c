#include "tasks_private.h"
#include "control_exchange.h"
#include "bsp_fdcan.h"
#include "bsp_random.h"
#include "remote_host.h"
#include "motor_power.h"
#include <string.h>

#define LOCAL_REPLIES 16U
#define RECEIVE_BUDGET 32U
#define TRANSMIT_BUDGET 3U
#define TRANSMIT_TIMEOUT_US 20000U
static host_reply_t reply_queue[LOCAL_REPLIES];
static uint32_t reply_read,reply_write,reply_count;
static bsp_can_frame_t transmit_frames[HOST_PROTOCOL_MAX_FRAMES];
static size_t transmit_count,transmit_index;
static uint32_t transmit_started;
static bool transport_fault;
static bool random_ready;
static volatile uint32_t pending_stop_replies;

static void receive_stop_irq(const bsp_can_frame_t *frame,void *context)
{
    (void)context;
    if (!HostProtocol_IsStopFrame(frame,APP_CAN_NODE_ID)) return;
    /* 高优先级入口只做无 RTOS 的关断和事件记录，不经过普通收包队列。 */
    Tasks_RequestStop(MOTOR_FAULT_NONE);
    if (pending_stop_replies!=UINT32_MAX) ++pending_stop_replies;
}

static void stop_link(void)
{
    remote_host_state_t host;
    RemoteHost_GetState(&host);
    if (host.online) Tasks_RequestStop(MOTOR_FAULT_COMM_TIMEOUT);
    RemoteHost_Reset();
}

static void describe_state(host_reply_t *reply)
{
    motor_snapshot_t snapshot;
    bsp_pwm_safety_state_t safety;
    if (ControlExchange_ReadSnapshot(&snapshot)) reply->state=snapshot.state;
    MotorPower_GetSafetyState(&safety);
    reply->stop_epoch=safety.stop_epoch; reply->faults=safety.faults;
    if (safety.faults!=0U) reply->state=MOTOR_STATE_FAULT;
    else if (safety.latched_stop && (reply->state==MOTOR_STATE_RUNNING || reply->state==MOTOR_STATE_ARMING))
        reply->state=MOTOR_STATE_READY;
}

static bool queue_reply(const host_reply_t *reply)
{
    if (reply_count==LOCAL_REPLIES) return false;
    reply_queue[reply_write]=*reply; reply_write=(reply_write+1U)%LOCAL_REPLIES; ++reply_count;
    return true;
}

static void service_stop_receipts(void)
{
    while (reply_count<LOCAL_REPLIES) {
        bsp_irq_key_t key=BSP_CriticalEnter();
        bool pending=pending_stop_replies!=0U;
        if (pending) --pending_stop_replies;
        BSP_CriticalExit(key);
        if (!pending) break;
        host_reply_t reply={.stage=HOST_REPLY_ACCEPTED};
        /* 停止已在中断中完成。这里只回复最新停止代次，绝不再次 Trip。 */
        describe_state(&reply);
        (void)queue_reply(&reply);
    }
}

static void receive_command(const host_command_t *command,uint32_t now_us,bool bus_off)
{
    host_reply_t reply={0};
    reply.session_id=command->session_id; reply.host_sequence=command->host_sequence;
    reply.stage=HOST_REPLY_ACCEPTED;
    if (command->kind==HOST_COMMAND_STOP) {
        /* STOP 只允许经 FIFO1 快速路径执行；普通任务不执行、不重复确认。 */
        return;
    }
    /* 没有立即应答容量时不执行新命令；主机可使用原序号在有界超时后重试。 */
    bool silent=command->kind==HOST_COMMAND_SETPOINT;
    if (!silent && reply_count==LOCAL_REPLIES) return;
    if ((uint32_t)(now_us-command->received_us)>=g_motor_config.limits.host_timeout_us) return;
    if (command->kind==HOST_COMMAND_HELLO) {
        Tasks_RequestStop(MOTOR_FAULT_NONE);
        RemoteHost_Reset();
        reply.result=(random_ready && !bus_off) ?
            RemoteHost_CreateChallenge(command->session_id,now_us,reply.challenge) : JM_NOT_READY;
        if (reply.result!=JM_OK) return;
        transport_fault=false; reply.stage=HOST_REPLY_CHALLENGE;
    } else if (RemoteHost_FindReply(command->session_id,command->host_sequence,&reply)==JM_OK) {
        /* 重发仅补发收到确认，代次更新为本次确认时的值，不重新执行命令。 */
        describe_state(&reply);
        if (!silent) (void)queue_reply(&reply);
        return;
    } else if (command->kind==HOST_COMMAND_CONFIRM) {
        reply.result=RemoteHost_Confirm(command->session_id,command->payload.challenge,now_us);
        if (reply.result==JM_OK) reply.result=RemoteHost_Accept(command,command->received_us);
        /* CONFIRM 校验失败不能回“收到”，否则主控会误判握手成立。 */
        if (reply.result!=JM_OK) return;
    } else {
        reply.result=RemoteHost_Accept(command,command->received_us);
        if (reply.result!=JM_OK) return;
        if (command->kind!=HOST_COMMAND_HEARTBEAT)
            reply.result=ControlExchange_TryPostCommand(command);
    }
    describe_state(&reply);
    /* 缓存的是收到确认；即使应用队列满也不把它解释为入队或执行成功。 */
    if (command->kind==HOST_COMMAND_CONTROL_REQUEST || command->kind==HOST_COMMAND_CONFIRM)
        (void)RemoteHost_RememberReply(&reply);
    /* 连续目标不逐条占用 CAN 应答带宽，实际应用序号由周期遥测报告。 */
    if (!silent) (void)queue_reply(&reply);
}

static void service_transmit(uint32_t now_us,uint32_t *last_telemetry_us)
{
    if (transmit_index==transmit_count) {
        transmit_index=0U; transmit_count=0U;
        jm_status_t encoded=JM_OK;
        if (reply_count!=0U) {
            host_reply_t *reply=&reply_queue[reply_read];
            encoded=HostProtocol_EncodeReply(reply,transmit_frames,HOST_PROTOCOL_MAX_FRAMES,&transmit_count);
            reply_read=(reply_read+1U)%LOCAL_REPLIES; --reply_count;
        } else if ((uint32_t)(now_us-*last_telemetry_us)>=APP_TELEMETRY_PERIOD_US) {
            motor_snapshot_t snapshot;
            remote_host_state_t host;
            RemoteHost_GetState(&host);
            *last_telemetry_us=now_us;
            if (ControlExchange_ReadSnapshot(&snapshot))
                encoded=HostProtocol_EncodeTelemetry(&snapshot,host.online ? host.session_id : 0U,
                                                     transmit_frames,HOST_PROTOCOL_MAX_FRAMES,&transmit_count);
        }
        if (encoded!=JM_OK) { transmit_count=0U; stop_link(); return; }
        transmit_started=now_us;
    }
    if (transmit_count==0U) return;
    if ((uint32_t)(now_us-transmit_started)>=TRANSMIT_TIMEOUT_US) {
        /* 放弃未完成分包，不无限等待硬件发送槽；连接复位后须重新握手。 */
        transmit_index=transmit_count=0U;
        stop_link(); return;
    }
    for (unsigned sent=0U;sent<TRANSMIT_BUDGET && transmit_index<transmit_count;++sent) {
        jm_status_t status=BSP_FDCAN_TrySend(&transmit_frames[transmit_index]);
        if (status==JM_BUSY) break;
        if (status!=JM_OK) { transmit_index=transmit_count=0U; stop_link(); break; }
        ++transmit_index;
    }
}

static void drain_results(void)
{
    host_reply_t reply;
    /* 内部结果用于释放请求资源，不发送完成/失败应答，也不覆盖收到确认缓存。
     * 即使 CAN 发送队列已满，也要继续消费内部结果，避免控制请求被堵住。 */
    for (unsigned i=0U;i<APP_REPLY_QUEUE_CAPACITY;++i)
        if (ControlExchange_TryTakeReply(&reply)!=JM_OK) break;
}

static jm_status_t start_can(void)
{
    const bsp_fdcan_filter_t filters[]={
        {.id=HOST_PROTOCOL_STOP_ID(APP_CAN_NODE_ID),.mask=0x7FFU,.fifo=BSP_FDCAN_FIFO1},
        {.id=HOST_PROTOCOL_COMMAND_ID(APP_CAN_NODE_ID),.mask=0x7FFU,.fifo=BSP_FDCAN_FIFO0}
    };
    const bsp_fdcan_config_t config={
        .nominal_bitrate=APP_CAN_BITRATE,.data_bitrate=APP_CAN_BITRATE,
        .allow_fd=false,.allow_brs=false,.filters=filters,.filter_count=2U,
        .priority_rx=receive_stop_irq,.priority_user=NULL
    };
    jm_status_t status=HostProtocol_Init(APP_CAN_NODE_ID);
    if (status==JM_OK) status=BSP_FDCAN_Init(&config,Tasks_CanNotify,NULL);
    if (status==JM_OK) status=BSP_FDCAN_Start();
    return status;
}

void TaskComm_Run(void *argument)
{
    (void)argument;
    (void)osThreadFlagsWait(TASK_FLAG_START,osFlagsWaitAny,osWaitForever);
    RemoteHost_Reset();
    pending_stop_replies=0U;
    random_ready=BSP_Random_Init()==JM_OK;
    if (start_can()!=JM_OK) {
        Tasks_RequestStop(MOTOR_FAULT_DRIVER);
        for (;;) (void)osDelay(100U);
    }
    bsp_fdcan_diagnostics_t previous={0};
    uint32_t last_telemetry_us=BSP_TimeNowUs();
    uint32_t wait_ticks=(osKernelGetTickFreq()*APP_COMM_WAIT_MS+999U)/1000U;
    if (wait_ticks==0U) wait_ticks=1U;
    for (;;) {
        bsp_fdcan_diagnostics_t current={0};
        (void)BSP_FDCAN_GetDiagnostics(&current);
        bool dropped=current.rx_ring_dropped!=previous.rx_ring_dropped ||
                     current.rx_hardware_lost!=previous.rx_hardware_lost;
        if ((current.bus_off || dropped) && !transport_fault) {
            Tasks_RequestStop(MOTOR_FAULT_COMM_TIMEOUT);
            RemoteHost_Reset(); transport_fault=true;
        }
        previous=current;
        /* 先取走已预留的最终结果，释放 Supervisor 的可靠应答容量。 */
        drain_results();
        service_stop_receipts();
        for (unsigned received=0U;received<RECEIVE_BUDGET;++received) {
            bsp_can_frame_t frame;
            if (BSP_FDCAN_TryReceive(&frame)!=JM_OK) break;
            host_command_t command;
            if (HostProtocol_Feed(&frame,&command)==JM_OK)
                receive_command(&command,BSP_TimeNowUs(),current.bus_off);
        }
        uint32_t now_us=BSP_TimeNowUs();
        if (RemoteHost_IsTimedOut(now_us,g_motor_config.limits.host_timeout_us)) stop_link();
        service_stop_receipts();
        service_transmit(now_us,&last_telemetry_us);
        (void)osThreadFlagsWait(TASK_FLAG_IO,osFlagsWaitAny,wait_ticks);
    }
}

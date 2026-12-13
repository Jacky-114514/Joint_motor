/* 直接纳入任务入口以测试内部接收调度；外围队列、CAN、RTOS 和功率输出均使用替身。 */
#include "../Tasks/Src/task_comm.c"
#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#condition); exit(1); \
} } while (0)

const motor_control_config_t g_motor_config={.limits={.host_timeout_us=300000U}};
static bsp_pwm_safety_state_t safety;
static unsigned stop_calls,post_calls;
static jm_status_t post_status=JM_OK;
static bool final_available;
static host_reply_t final_reply;
static uint32_t random_value=100U;
static bsp_fdcan_priority_rx_t test_priority_rx;
static void *test_priority_user;
static uint32_t critical_key;
static unsigned notify_calls,tx_calls;

bsp_irq_key_t BSP_CriticalEnter(void) { uint32_t previous=critical_key; critical_key=1U; return previous; }
void BSP_CriticalExit(bsp_irq_key_t previous) { critical_key=previous; }

void Tasks_RequestStop(motor_faults_t reasons)
{
    ++stop_calls; ++safety.stop_epoch; safety.latched_stop=true; safety.armed=false;
    safety.faults|=reasons;
}
void MotorPower_GetSafetyState(bsp_pwm_safety_state_t *out) { *out=safety; }
bool ControlExchange_ReadSnapshot(motor_snapshot_t *out)
{
    *out=(motor_snapshot_t){.state=MOTOR_STATE_READY}; return true;
}
jm_status_t ControlExchange_TryPostCommand(const host_command_t *command)
{
    (void)command;
    if (post_status==JM_OK) ++post_calls;
    return post_status;
}
jm_status_t ControlExchange_TryTakeReply(host_reply_t *out)
{
    if (!final_available) return JM_EMPTY;
    *out=final_reply; final_available=false; return JM_OK;
}
jm_status_t BSP_Random_Init(void) { return JM_OK; }
jm_status_t BSP_Random_GetWord(uint32_t *out) { *out=++random_value; return JM_OK; }
uint32_t BSP_TimeNowUs(void) { return 1000U; }
void Tasks_CanNotify(void *context) { (void)context; ++notify_calls; }
jm_status_t BSP_FDCAN_Init(const bsp_fdcan_config_t *config,bsp_fdcan_notify_t callback,void *user)
{
    (void)user;
    CHECK(config->filter_count==2U && callback==Tasks_CanNotify && config->priority_rx!=NULL);
    CHECK(config->filters[0].id==HOST_PROTOCOL_STOP_ID(APP_CAN_NODE_ID) &&
          config->filters[0].mask==0x7FFU && config->filters[0].fifo==BSP_FDCAN_FIFO1);
    CHECK(config->filters[1].id==HOST_PROTOCOL_COMMAND_ID(APP_CAN_NODE_ID) &&
          config->filters[1].mask==0x7FFU && config->filters[1].fifo==BSP_FDCAN_FIFO0);
    test_priority_rx=config->priority_rx; test_priority_user=config->priority_user;
    return JM_OK;
}
jm_status_t BSP_FDCAN_Start(void) { return JM_OK; }
jm_status_t BSP_FDCAN_GetDiagnostics(bsp_fdcan_diagnostics_t *out) { memset(out,0,sizeof(*out)); return JM_OK; }
jm_status_t BSP_FDCAN_TryReceive(bsp_can_frame_t *out) { (void)out; return JM_EMPTY; }
jm_status_t BSP_FDCAN_TrySend(const bsp_can_frame_t *frame) { (void)frame; ++tx_calls; return JM_OK; }
uint32_t osThreadFlagsWait(uint32_t flags,uint32_t options,uint32_t timeout)
{
    (void)flags; (void)options; (void)timeout; return 0U;
}
osStatus_t osDelay(uint32_t ticks) { (void)ticks; return osOK; }
uint32_t osKernelGetTickFreq(void) { return 1000U; }

static void reset_test(void)
{
    RemoteHost_Reset(); reply_count=reply_read=reply_write=0U;
    memset(&safety,0,sizeof(safety)); stop_calls=post_calls=0U;
    final_available=false; post_status=JM_OK; random_ready=true;
    pending_stop_replies=0U; critical_key=0U; notify_calls=tx_calls=0U;
    CHECK(start_can()==JM_OK);
}

static void check_wire_reply(const host_reply_t *reply,uint8_t opcode)
{
    bsp_can_frame_t frames[16]; size_t count=0U,used=0U; uint8_t packet[96];
    CHECK(HostProtocol_EncodeReply(reply,frames,16U,&count)==JM_OK);
    for (size_t i=0U;i<count;++i) {
        CHECK(frames[i].id==0x201U);
        memcpy(packet+used,frames[i].data+2,frames[i].length-2U); used+=frames[i].length-2U;
    }
    CHECK(packet[0]==opcode);
    if (opcode==0x82U) CHECK(used==23U && count==4U);
    else CHECK(used==15U && count==3U);
}

static void establish(void)
{
    host_command_t hello={.kind=HOST_COMMAND_HELLO,.session_id=7U,.host_sequence=1U,.received_us=100U};
    receive_command(&hello,100U,false);
    CHECK(stop_calls==1U && reply_count==1U && reply_queue[reply_read].stage==HOST_REPLY_CHALLENGE);
    check_wire_reply(&reply_queue[reply_read],0x82U);
    host_command_t confirm={.kind=HOST_COMMAND_CONFIRM,.session_id=7U,.host_sequence=2U,.received_us=200U};
    memcpy(confirm.payload.challenge,reply_queue[reply_read].challenge,sizeof(confirm.payload.challenge));
    reply_count=reply_read=reply_write=0U;
    receive_command(&confirm,200U,false);
    CHECK(reply_count==1U && reply_queue[reply_read].stage==HOST_REPLY_ACCEPTED);
    check_wire_reply(&reply_queue[reply_read],0x80U);
    remote_host_state_t host; RemoteHost_GetState(&host);
    CHECK(host.online && host.last_host_sequence==2U);
    reply_count=reply_read=reply_write=0U;
}

static void test_silent_setpoints(void)
{
    reset_test(); establish();
    host_command_t command={.kind=HOST_COMMAND_SETPOINT,.session_id=7U,.host_sequence=3U,.received_us=300U};
    receive_command(&command,300U,false);
    CHECK(post_calls==1U && reply_count==0U);
    receive_command(&command,400U,false);
    CHECK(post_calls==1U && reply_count==0U);
    final_reply=(host_reply_t){.session_id=7U,.host_sequence=3U,.stage=HOST_REPLY_ACCEPTED};
    final_available=true; drain_results();
    CHECK(!final_available && reply_count==0U);
    host_reply_t cached;
    CHECK(RemoteHost_FindReply(7U,3U,&cached)==JM_EMPTY);
    CHECK(RemoteHost_FindReply(7U,2U,&cached)==JM_OK && cached.stage==HOST_REPLY_ACCEPTED);
    for (unsigned i=0U;i<APP_REPLY_QUEUE_CAPACITY;++i) {
        command.host_sequence=4U+i;
        receive_command(&command,400U,false);
    }
    CHECK(post_calls==1U+APP_REPLY_QUEUE_CAPACITY && reply_count==0U);
    post_status=JM_QUEUE_FULL;
    command.host_sequence+=1U;
    receive_command(&command,500U,false);
    CHECK(post_calls==1U+APP_REPLY_QUEUE_CAPACITY && reply_count==0U);
    CHECK(RemoteHost_FindReply(7U,command.host_sequence,&cached)==JM_EMPTY);
    /* 高频目标不会淘汰握手或控制命令的收到确认缓存。 */
    CHECK(RemoteHost_FindReply(7U,2U,&cached)==JM_OK && cached.stage==HOST_REPLY_ACCEPTED);
    receive_command(&command,600U,false);
    CHECK(post_calls==1U+APP_REPLY_QUEUE_CAPACITY);
}

static void test_reliable_stop_and_timeout(void)
{
    reset_test(); establish();
    host_command_t command={.kind=HOST_COMMAND_CONTROL_REQUEST,.session_id=7U,.host_sequence=3U,.received_us=300U};
    receive_command(&command,300U,false);
    CHECK(post_calls==1U && reply_count==1U && reply_queue[reply_read].stage==HOST_REPLY_ACCEPTED);
    check_wire_reply(&reply_queue[reply_read],0x80U);
    receive_command(&command,400U,false);
    CHECK(post_calls==1U && reply_count==2U);
    final_reply=(host_reply_t){.session_id=7U,.host_sequence=3U,.stage=HOST_REPLY_APPLIED};
    final_available=true; drain_results();
    CHECK(!final_available && reply_count==2U);
    host_reply_t cached;
    CHECK(RemoteHost_FindReply(7U,3U,&cached)==JM_OK && cached.stage==HOST_REPLY_ACCEPTED);
    check_wire_reply(&cached,0x80U);
    reply_count=LOCAL_REPLIES;
    final_reply.result=JM_FAULT; final_reply.stage=HOST_REPLY_REJECTED;
    final_available=true; drain_results();
    CHECK(!final_available && reply_count==LOCAL_REPLIES);
    command.host_sequence=4U; receive_command(&command,400U,false);
    CHECK(post_calls==1U);
    bsp_can_frame_t stop={.id=HOST_PROTOCOL_STOP_ID(APP_CAN_NODE_ID),.length=5U,
        .data={0x53,0x54,0x4F,0x50,0},.timestamp_us=500U};
    safety.armed=true;
    test_priority_rx(&stop,test_priority_user);
    CHECK(stop_calls==2U && safety.stop_epoch==2U && reply_count==LOCAL_REPLIES);
    CHECK(!safety.armed && safety.latched_stop && pending_stop_replies==1U && notify_calls==0U && tx_calls==0U);
    service_stop_receipts();
    CHECK(stop_calls==2U && pending_stop_replies==1U); /* 回复队列满不影响中断停机。 */
    reply_count=reply_read=reply_write=0U;
    service_stop_receipts(); service_stop_receipts();
    CHECK(stop_calls==2U && safety.stop_epoch==2U && pending_stop_replies==0U && reply_count==1U);
    CHECK(reply_queue[reply_read].session_id==0U && reply_queue[reply_read].host_sequence==0U &&
          reply_queue[reply_read].stop_epoch==2U);
    check_wire_reply(&reply_queue[reply_read],0x80U);
    host_command_t decoded_stop={.kind=HOST_COMMAND_STOP,.received_us=500U};
    receive_command(&decoded_stop,550U,false);
    CHECK(stop_calls==2U && reply_count==1U); /* 普通解码入口不能重复停机或确认。 */
    reply_count=reply_read=reply_write=0U;
    command.host_sequence=3U; receive_command(&command,550U,false);
    CHECK(post_calls==1U && reply_count==1U && reply_queue[reply_read].stop_epoch==2U);
    command.host_sequence=4U;
    receive_command(&command,600U,false);
    CHECK(post_calls==2U);
    stop_link(); stop_link();
    CHECK(stop_calls==3U && (safety.faults&MOTOR_FAULT_COMM_TIMEOUT)!=0U);
    remote_host_state_t host; RemoteHost_GetState(&host); CHECK(!host.online);
}

static void test_stop_validation_and_repetition(void)
{
    reset_test();
    const bsp_can_frame_t valid={.id=HOST_PROTOCOL_STOP_ID(APP_CAN_NODE_ID),.length=5U,
        .data={0x53,0x54,0x4F,0x50,0}};
    bsp_can_frame_t invalid=valid;
    ++invalid.id; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.extended_id=true; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.fd=true; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.brs=true; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.length=4U; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.length=6U; test_priority_rx(&invalid,test_priority_user);
    invalid=valid; invalid.data[4]=1U; test_priority_rx(&invalid,test_priority_user);
    test_priority_rx(NULL,test_priority_user);
    CHECK(stop_calls==0U && pending_stop_replies==0U);
    test_priority_rx(&valid,test_priority_user); test_priority_rx(&valid,test_priority_user);
    CHECK(stop_calls==2U && safety.stop_epoch==2U && pending_stop_replies==2U);
    service_stop_receipts();
    CHECK(stop_calls==2U && safety.stop_epoch==2U && reply_count==2U && pending_stop_replies==0U);
    pending_stop_replies=UINT32_MAX;
    test_priority_rx(&valid,test_priority_user);
    CHECK(stop_calls==3U && pending_stop_replies==UINT32_MAX);
}

static void test_receipt_limits(void)
{
    reset_test(); establish();
    host_command_t command={.kind=HOST_COMMAND_CONTROL_REQUEST,.session_id=7U,.host_sequence=3U,.received_us=300U};
    post_status=JM_QUEUE_FULL;
    receive_command(&command,300U,false);
    CHECK(post_calls==0U && reply_count==1U);
    check_wire_reply(&reply_queue[reply_read],0x80U);
    post_status=JM_OK;
    receive_command(&command,400U,false);
    CHECK(post_calls==0U && reply_count==2U); /* 收到确认不保证入队，重发也不重新入队。 */
    command.host_sequence=4U; command.session_id=8U;
    receive_command(&command,500U,false);
    CHECK(post_calls==0U && reply_count==2U);
    command.session_id=7U;
    receive_command(&command,300300U,false);
    CHECK(post_calls==0U && reply_count==2U);

    reset_test();
    host_command_t hello={.kind=HOST_COMMAND_HELLO,.session_id=7U,.host_sequence=1U,.received_us=100U};
    receive_command(&hello,100U,false);
    CHECK(reply_count==1U);
    host_command_t confirm={.kind=HOST_COMMAND_CONFIRM,.session_id=7U,.host_sequence=2U,.received_us=200U};
    /* 错误挑战不能得到收到确认，否则主控会把失败握手当作成功。 */
    reply_count=reply_read=reply_write=0U;
    receive_command(&confirm,200U,false);
    remote_host_state_t host; RemoteHost_GetState(&host);
    CHECK(reply_count==0U && !host.online);
    reset_test(); random_ready=false;
    receive_command(&hello,100U,false);
    CHECK(stop_calls==1U && reply_count==0U);
}

int main(void)
{
    test_silent_setpoints(); test_reliable_stop_and_timeout(); test_receipt_limits();
    test_stop_validation_and_repetition();
    puts("communication queue/stop/ack suppression tests passed"); return 0;
}

#include "host_protocol.h"
#include "remote_host.h"
#include "bsp_random.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#condition); exit(1); \
} } while (0)
static uint32_t random_word=0x12345678U;
static bool random_failed;
jm_status_t BSP_Random_GetWord(uint32_t *word)
{
    if (random_failed) return JM_IO_ERROR;
    *word=++random_word; return JM_OK;
}

static void put32(uint8_t *out,uint32_t value)
{
    for (unsigned i=0;i<4U;++i) out[i]=(uint8_t)(value>>(8U*i));
}
static uint32_t read32(const uint8_t *in)
{
    return (uint32_t)in[0]|((uint32_t)in[1]<<8)|((uint32_t)in[2]<<16)|((uint32_t)in[3]<<24);
}
static size_t make_packet(uint8_t *out,uint8_t opcode,const uint8_t *body,size_t size)
{
    memset(out,0,96U); out[0]=opcode; out[1]=(uint8_t)(15U+size);
    put32(out+3,0x12345678U); put32(out+7,42U); put32(out+11,7U);
    if (size!=0U) memcpy(out+15,body,size);
    return size+15U;
}
static size_t fragment(const uint8_t *packet,bsp_can_frame_t *frames,uint32_t start)
{
    size_t size=packet[1],count=(size+5U)/6U;
    for (size_t i=0;i<count;++i) {
        size_t bytes=size-6U*i; if (bytes>6U) bytes=6U;
        frames[i]=(bsp_can_frame_t){.id=0x101U,.length=(uint8_t)(bytes+2U),.timestamp_us=start+(uint32_t)i*100U};
        frames[i].data[0]=9U; frames[i].data[1]=(uint8_t)i;
        memcpy(frames[i].data+2,packet+6U*i,bytes);
    }
    return count;
}
static jm_status_t feed_packet(const uint8_t *packet,host_command_t *command)
{
    bsp_can_frame_t frames[16]; size_t count=fragment(packet,frames,1000U);
    for (size_t i=0;i+1U<count;++i) CHECK(HostProtocol_Feed(&frames[i],command)==JM_EMPTY);
    return HostProtocol_Feed(&frames[count-1U],command);
}
static size_t reassemble(const bsp_can_frame_t *frames,size_t count,uint8_t *packet)
{
    size_t used=0U;
    for (size_t i=0;i<count;++i) {
        CHECK(frames[i].data[0]==frames[0].data[0] && frames[i].data[1]==i);
        memcpy(packet+used,frames[i].data+2,frames[i].length-2U); used+=frames[i].length-2U;
    }
    CHECK(used==packet[1]);
    return used;
}

static void test_packet_validation(void)
{
    CHECK(HostProtocol_Init(0U)==JM_INVALID_ARGUMENT);
    CHECK(HostProtocol_Init(64U)==JM_INVALID_ARGUMENT);
    CHECK(HostProtocol_Init(1U)==JM_OK);
    /* 小端 binary32：id=0.5 A，iq=-0.25 A。 */
    uint8_t current[9]={1U,0U,0U,0U,0x3FU,0U,0U,0x80U,0xBEU};
    uint8_t packet[96]; host_command_t command;
    CHECK(make_packet(packet,0x10U,current,sizeof(current))==24U);
    CHECK(feed_packet(packet,&command)==JM_OK);
    CHECK(command.kind==HOST_COMMAND_SETPOINT && command.received_us==1000U);
    CHECK(command.session_id==0x12345678U && command.host_sequence==42U && command.expected_stop_epoch==7U);
    CHECK(command.payload.setpoint.id_a==0.5f && command.payload.setpoint.iq_a==-0.25f);
    /* 删除 CRC 后仍严格拒绝非法头部和旧格式的额外尾部。 */
    packet[2]=1U;
    CHECK(feed_packet(packet,&command)==JM_INVALID_ARGUMENT);
    packet[2]=0U;
    packet[1]=26U;
    CHECK(feed_packet(packet,&command)==JM_INVALID_ARGUMENT);
    packet[1]=24U;
    put32(packet+16,0x7FC00000U);
    CHECK(feed_packet(packet,&command)==JM_INVALID_ARGUMENT);
    uint8_t position[13]={3U};
    put32(position+1,0xFFFFFFFEU); put32(position+5,0x3F800000U);
    CHECK(make_packet(packet,0x10U,position,sizeof(position))==28U);
    CHECK(feed_packet(packet,&command)==JM_OK && command.payload.setpoint.position.turns==-2);
    put32(packet+20,0x40C90FDBU);
    CHECK(feed_packet(packet,&command)==JM_INVALID_ARGUMENT);
    uint8_t control[4]={1U,3U,100U,0U};
    CHECK(make_packet(packet,0x20U,control,4U)==19U);
    CHECK(feed_packet(packet,&command)==JM_OK);
    CHECK(command.payload.request.expires_us==101000U && command.payload.request.requested_mode==MOTOR_MODE_POSITION);
    packet[17]=0U;
    CHECK(feed_packet(packet,&command)==JM_INVALID_ARGUMENT);
    (void)make_packet(packet,0x7FU,NULL,0U);
    CHECK(feed_packet(packet,&command)==JM_UNSUPPORTED);
    CHECK(make_packet(packet,0x01U,NULL,0U)==15U);
    CHECK(feed_packet(packet,&command)==JM_OK && command.kind==HOST_COMMAND_HELLO);
    uint8_t challenge[8]={1U,2U,3U,4U,5U,6U,7U,8U};
    CHECK(make_packet(packet,0x02U,challenge,sizeof(challenge))==23U);
    CHECK(feed_packet(packet,&command)==JM_OK && command.kind==HOST_COMMAND_CONFIRM);
    CHECK(command.payload.challenge[0]==0x04030201U && command.payload.challenge[1]==0x08070605U);
    /* 板端专用消息不得被当成下行命令。 */
    for (uint8_t opcode=0x80U;opcode<=0x82U;++opcode) {
        (void)make_packet(packet,opcode,challenge,sizeof(challenge));
        CHECK(feed_packet(packet,&command)==JM_UNSUPPORTED);
    }
}

static void test_fragments_and_stop(void)
{
    uint8_t packet[96]; bsp_can_frame_t frames[16]; host_command_t command;
    CHECK(make_packet(packet,3U,NULL,0U)==15U);
    size_t count=fragment(packet,frames,0xFFFFFFF0U);
    CHECK(count==3U);
    CHECK(HostProtocol_Feed(&frames[0],&command)==JM_EMPTY);
    CHECK(HostProtocol_Feed(&frames[2],&command)==JM_STALE);
    CHECK(HostProtocol_Feed(&frames[0],&command)==JM_EMPTY);
    CHECK(HostProtocol_Feed(&frames[1],&command)==JM_EMPTY);
    CHECK(HostProtocol_Feed(&frames[1],&command)==JM_STALE);
    CHECK(HostProtocol_Feed(&frames[0],&command)==JM_EMPTY);
    CHECK(HostProtocol_Feed(&frames[1],&command)==JM_EMPTY);
    CHECK(HostProtocol_Feed(&frames[2],&command)==JM_OK);
    CHECK(command.received_us==0xFFFFFFF0U);
    CHECK(HostProtocol_Feed(&frames[0],&command)==JM_EMPTY);
    frames[1].timestamp_us=frames[0].timestamp_us+20001U;
    CHECK(HostProtocol_Feed(&frames[1],&command)==JM_STALE);
    CHECK(HostProtocol_Feed(&frames[0],&command)==JM_EMPTY);
    frames[1].timestamp_us=frames[0].timestamp_us+100U; --frames[1].length;
    CHECK(HostProtocol_Feed(&frames[1],&command)==JM_INVALID_ARGUMENT);
    bsp_can_frame_t stop={.id=0x081U,.length=5U,.data={0x53,0x54,0x4F,0x50,0},.timestamp_us=99U};
    CHECK(HostProtocol_Feed(&stop,&command)==JM_OK && command.kind==HOST_COMMAND_STOP);
    CHECK(command.received_us==99U);
    stop.data[4]=1U; CHECK(HostProtocol_Feed(&stop,&command)==JM_INVALID_ARGUMENT);
    stop.data[4]=0U;
    stop.length=8U; CHECK(HostProtocol_Feed(&stop,&command)==JM_INVALID_ARGUMENT);
    stop.length=6U; CHECK(HostProtocol_Feed(&stop,&command)==JM_INVALID_ARGUMENT);
    stop.length=4U; CHECK(HostProtocol_Feed(&stop,&command)==JM_INVALID_ARGUMENT);
    stop.length=5U;
    stop.fd=true; CHECK(HostProtocol_Feed(&stop,&command)==JM_INVALID_ARGUMENT);
}

static void test_sessions(void)
{
    uint32_t challenge[2],old[2]; remote_host_state_t state;
    RemoteHost_Reset();
    host_command_t command={.session_id=7U,.host_sequence=0xFFFFFFFEU,.kind=HOST_COMMAND_HEARTBEAT};
    CHECK(RemoteHost_Accept(&command,10U)==JM_NOT_READY);
    CHECK(RemoteHost_CreateChallenge(7U,100U,old)==JM_OK);
    CHECK(RemoteHost_CreateChallenge(7U,200U,challenge)==JM_OK);
    CHECK(RemoteHost_Confirm(7U,old,300U)==JM_STALE);
    CHECK(RemoteHost_CreateChallenge(7U,400U,challenge)==JM_OK);
    CHECK(RemoteHost_Confirm(7U,challenge,2000401U)==JM_STALE);
    CHECK(RemoteHost_CreateChallenge(7U,0xFFFFFFF0U,challenge)==JM_OK);
    CHECK(RemoteHost_Confirm(7U,challenge,20U)==JM_OK);
    CHECK(RemoteHost_Accept(&command,100U)==JM_OK);
    CHECK(RemoteHost_Accept(&command,200U)==JM_STALE);
    command.host_sequence=1U; CHECK(RemoteHost_Accept(&command,300U)==JM_OK);
    command.host_sequence=0xFFFFFFFDU; CHECK(RemoteHost_Accept(&command,400U)==JM_STALE);
    CHECK(!RemoteHost_IsTimedOut(599U,300U) && RemoteHost_IsTimedOut(600U,300U));
    RemoteHost_GetState(&state); CHECK(state.last_valid_message_us==300U);
    host_reply_t reply={.session_id=7U,.stage=HOST_REPLY_ACCEPTED};
    for (uint32_t i=1U;i<=9U;++i) { reply.host_sequence=i; CHECK(RemoteHost_RememberReply(&reply)==JM_OK); }
    CHECK(RemoteHost_FindReply(7U,1U,&reply)==JM_EMPTY);
    CHECK(RemoteHost_FindReply(7U,9U,&reply)==JM_OK);
    reply.stop_epoch=8U; CHECK(RemoteHost_RememberReply(&reply)==JM_OK);
    CHECK(RemoteHost_FindReply(7U,9U,&reply)==JM_OK && reply.stop_epoch==8U);
    random_failed=true;
    CHECK(RemoteHost_CreateChallenge(7U,100U,challenge)==JM_IO_ERROR);
    RemoteHost_GetState(&state); CHECK(!state.online);
    random_failed=false;
}

static void test_output_encoding(void)
{
    host_reply_t reply={.session_id=0x12345678U,.host_sequence=42U,.stop_epoch=7U,
        .stage=HOST_REPLY_CHALLENGE,.state=MOTOR_STATE_READY,.challenge={0x10203040U,0x50607080U}};
    bsp_can_frame_t frames[16]; size_t count=99U; uint8_t packet[96];
    CHECK(HostProtocol_EncodeReply(&reply,frames,3U,&count)==JM_QUEUE_FULL && count==0U);
    CHECK(HostProtocol_EncodeReply(&reply,frames,16U,&count)==JM_OK && count==4U);
    CHECK(reassemble(frames,count,packet)==23U && frames[0].id==0x201U);
    CHECK(packet[0]==0x82U && read32(packet+3)==0x12345678U && read32(packet+11)==7U);
    CHECK(read32(packet+15)==0x10203040U && read32(packet+19)==0x50607080U);
    reply.stage=HOST_REPLY_ACCEPTED;
    CHECK(HostProtocol_EncodeReply(&reply,frames,2U,&count)==JM_QUEUE_FULL && count==0U);
    CHECK(HostProtocol_EncodeReply(&reply,frames,16U,&count)==JM_OK && count==3U);
    CHECK(reassemble(frames,count,packet)==15U && frames[0].id==0x201U);
    /* 收到确认只有公共头，不泄露内部状态、执行结果或挑战字段。 */
    const uint8_t ack[15]={0x80U,0x0FU,0U,0x78U,0x56U,0x34U,0x12U,
        0x2AU,0U,0U,0U,7U,0U,0U,0U};
    CHECK(memcmp(packet,ack,sizeof(ack))==0);
    const struct { host_reply_stage_t stage; jm_status_t result; } cases[]={
        {HOST_REPLY_ACCEPTED,JM_OK}, {HOST_REPLY_APPLIED,JM_OK},
        {HOST_REPLY_BUSY,JM_QUEUE_FULL}, {HOST_REPLY_REJECTED,JM_FAULT}
    };
    for (size_t i=0U;i<sizeof(cases)/sizeof(cases[0]);++i) {
        reply.stage=cases[i].stage; reply.result=cases[i].result;
        CHECK(HostProtocol_EncodeReply(&reply,frames,16U,&count)==JM_OK && count==3U);
        CHECK(reassemble(frames,count,packet)==15U && memcmp(packet,ack,sizeof(ack))==0);
    }
    reply.stage=HOST_REPLY_CHALLENGE; reply.result=JM_FAULT;
    CHECK(HostProtocol_EncodeReply(&reply,frames,16U,&count)==JM_INVALID_ARGUMENT);
    reply.stage=(host_reply_stage_t)-1;
    CHECK(HostProtocol_EncodeReply(&reply,frames,16U,&count)==JM_INVALID_ARGUMENT);
    CHECK(RemoteHost_BeginSession(123U,0U)==JM_OK);
    motor_snapshot_t snapshot={.stamp={100U,0U},.stop_epoch=5U,.position={-3,1.0f}};
    snapshot.bus.source=VOLTAGE_CONFIGURED_NOMINAL;
    CHECK(HostProtocol_EncodeTelemetry(&snapshot,123U,frames,16U,&count)==JM_OK && count==10U);
    CHECK(reassemble(frames,count,packet)==55U && frames[0].id==0x281U);
    CHECK(read32(packet+3)==123U && read32(packet+7)==100U && read32(packet+27)==0xFFFFFFFDU);
}

int main(void)
{
    /* 快速 STOP 校验不依赖普通解码器初始化或重组状态。 */
    bsp_can_frame_t stop={.id=0x081U,.length=5U,.data={0x53,0x54,0x4F,0x50,0}};
    CHECK(HostProtocol_IsStopFrame(&stop,1U));
    CHECK(!HostProtocol_IsStopFrame(&stop,0U) && !HostProtocol_IsStopFrame(&stop,64U));
    test_packet_validation(); test_fragments_and_stop(); test_sessions(); test_output_encoding();
    puts("protocol/reassembly/session tests passed"); return 0;
}

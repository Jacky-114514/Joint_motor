#include "host_protocol.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>

/* 逻辑包由 15 字节公共头和载荷组成，不含版本字段或应用层 CRC。 */
#define PACKET_MIN 15U
#define REASSEMBLY_TIMEOUT_US 20000U
static uint8_t node;
static uint8_t tx_transfer;
static uint8_t rx_buffer[HOST_PROTOCOL_MAX_PACKET];
static size_t rx_used, rx_expected;
static uint8_t rx_transfer, rx_next;
static uint32_t rx_started;
static bool rx_active;

static uint16_t get16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static void put32(uint8_t *p, uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
static float get_float(const uint8_t *p) { uint32_t u=get32(p); float f; memcpy(&f,&u,4U); return f; }
static void put_float(uint8_t *p, float f) { uint32_t u; memcpy(&u,&f,4U); put32(p,u); }
jm_status_t HostProtocol_Init(uint8_t node_id)
{
    if (node_id==0U || node_id>63U || sizeof(float)!=4U) return JM_INVALID_ARGUMENT;
    node=node_id; tx_transfer=0U; rx_active=false; rx_used=0U;
    return JM_OK;
}

static jm_status_t decode(const uint8_t *p, size_t n, uint32_t received, host_command_t *command)
{
    if (n<PACKET_MIN || p[1]!=n || p[2]!=0U) return JM_INVALID_ARGUMENT;
    memset(command,0,sizeof(*command));
    command->session_id=get32(p+3); command->host_sequence=get32(p+7);
    command->expected_stop_epoch=get32(p+11); command->received_us=received;
    size_t length=n-PACKET_MIN;
    const uint8_t *body=p+PACKET_MIN;
    switch (p[0]) {
    case 0x01:
        if (length!=0U || command->session_id==0U) return JM_INVALID_ARGUMENT;
        command->kind=HOST_COMMAND_HELLO; return JM_OK;
    case 0x02:
        if (length!=8U || command->session_id==0U) return JM_INVALID_ARGUMENT;
        command->kind=HOST_COMMAND_CONFIRM;
        command->payload.challenge[0]=get32(body); command->payload.challenge[1]=get32(body+4);
        return JM_OK;
    case 0x03:
        if (length!=0U) return JM_INVALID_ARGUMENT;
        command->kind=HOST_COMMAND_HEARTBEAT; return JM_OK;
    case 0x10: {
        if (length!=9U && length!=13U) return JM_INVALID_ARGUMENT;
        command->kind=HOST_COMMAND_SETPOINT;
        motor_setpoint_t *s=&command->payload.setpoint;
        s->mode=(motor_mode_t)body[0]; s->sequence=command->host_sequence;
        s->received_us=received; s->expected_stop_epoch=command->expected_stop_epoch;
        if (s->mode==MOTOR_MODE_CURRENT && length==9U) {
            s->id_a=get_float(body+1); s->iq_a=get_float(body+5);
        } else if (s->mode==MOTOR_MODE_VELOCITY && length==9U) {
            s->velocity_rad_s=get_float(body+1); s->feedforward_iq_a=get_float(body+5);
        } else if (s->mode==MOTOR_MODE_POSITION && length==13U) {
            uint32_t turns=get32(body+1); memcpy(&s->position.turns,&turns,4U);
            s->position.angle_rad=get_float(body+5); s->feedforward_iq_a=get_float(body+9);
            if (s->position.angle_rad<0.0f || s->position.angle_rad>=6.283185307179586f) return JM_INVALID_ARGUMENT;
        } else return JM_INVALID_ARGUMENT;
        if (!isfinite(s->id_a)||!isfinite(s->iq_a)||!isfinite(s->velocity_rad_s)||
            !isfinite(s->position.angle_rad)||!isfinite(s->feedforward_iq_a)) return JM_INVALID_ARGUMENT;
        return JM_OK;
    }
    case 0x20: {
        if (length!=4U || body[0]>4U || body[1]>3U) return JM_INVALID_ARGUMENT;
        uint16_t valid_ms=get16(body+2);
        if (valid_ms==0U || valid_ms>5000U || (body[0]!=1U && body[1]!=0U)) return JM_INVALID_ARGUMENT;
        command->kind=HOST_COMMAND_CONTROL_REQUEST;
        control_request_t *request=&command->payload.request;
        request->request_id=command->host_sequence;
        request->expected_stop_epoch=command->expected_stop_epoch;
        request->kind=(control_request_kind_t)body[0];
        request->requested_mode=(motor_mode_t)body[1];
        request->expires_us=received+(uint32_t)valid_ms*1000U;
        return JM_OK;
    }
    default: return JM_UNSUPPORTED;
    }
}

bool HostProtocol_IsStopFrame(const bsp_can_frame_t *frame,uint8_t node_id)
{
    static const uint8_t payload[5]={0x53,0x54,0x4F,0x50,0x00};
    return frame!=NULL && node_id!=0U && node_id<=63U &&
        frame->id==HOST_PROTOCOL_STOP_ID(node_id) && !frame->extended_id && !frame->fd && !frame->brs &&
        frame->length==sizeof(payload) && memcmp(frame->data,payload,sizeof(payload))==0;
}

jm_status_t HostProtocol_Feed(const bsp_can_frame_t *frame, host_command_t *command)
{
    if (frame==NULL || command==NULL) return JM_INVALID_ARGUMENT;
    if (node==0U) return JM_NOT_READY;
    if (frame->extended_id || frame->fd || frame->brs || frame->length>8U) return JM_INVALID_ARGUMENT;
    if (frame->id==HOST_PROTOCOL_STOP_ID(node)) {
        if (!HostProtocol_IsStopFrame(frame,node)) return JM_INVALID_ARGUMENT;
        memset(command,0,sizeof(*command)); command->kind=HOST_COMMAND_STOP;
        command->received_us=frame->timestamp_us; return JM_OK;
    }
    if (frame->id!=HOST_PROTOCOL_COMMAND_ID(node)) return JM_UNSUPPORTED;
    if (frame->length<3U) { rx_active=false; return JM_INVALID_ARGUMENT; }
    uint8_t index=frame->data[1];
    if (index==0U) {
        if (frame->length!=8U) { rx_active=false; return JM_INVALID_ARGUMENT; }
        rx_transfer=frame->data[0]; rx_next=0U; rx_used=0U;
        rx_started=frame->timestamp_us; rx_expected=frame->data[3];
        rx_active=(rx_expected>=PACKET_MIN && rx_expected<=HOST_PROTOCOL_MAX_PACKET);
    }
    if (!rx_active || frame->data[0]!=rx_transfer || index!=rx_next ||
        (uint32_t)(frame->timestamp_us-rx_started)>REASSEMBLY_TIMEOUT_US) {
        rx_active=false; return JM_STALE;
    }
    size_t count=(size_t)frame->length-2U;
    size_t remaining=rx_expected-rx_used;
    if (count!=(remaining>6U ? 6U : remaining)) { rx_active=false; return JM_INVALID_ARGUMENT; }
    memcpy(rx_buffer+rx_used,frame->data+2,count); rx_used+=count; ++rx_next;
    if (rx_used<rx_expected) return JM_EMPTY;
    rx_active=false;
    return decode(rx_buffer,rx_used,rx_started,command);
}

static jm_status_t encode(uint8_t opcode,uint32_t session,uint32_t sequence,uint32_t epoch,
                          const uint8_t *body,size_t body_length,uint32_t id,
                          bsp_can_frame_t *frames,size_t capacity,size_t *frame_count)
{
    if (frames==NULL || frame_count==NULL) return JM_INVALID_ARGUMENT;
    *frame_count=0U;
    if (node==0U) return JM_NOT_READY;
    size_t length=PACKET_MIN+body_length;
    size_t count=(length+5U)/6U;
    if (length>HOST_PROTOCOL_MAX_PACKET || count>capacity) return JM_QUEUE_FULL;
    uint8_t packet[HOST_PROTOCOL_MAX_PACKET]={0};
    packet[0]=opcode; packet[1]=(uint8_t)length;
    put32(packet+3,session); put32(packet+7,sequence); put32(packet+11,epoch);
    if (body_length!=0U) memcpy(packet+PACKET_MIN,body,body_length);
    uint8_t transfer=++tx_transfer;
    for (size_t i=0; i<count; ++i) {
        size_t bytes=length-i*6U; if (bytes>6U) bytes=6U;
        memset(&frames[i],0,sizeof(frames[i])); frames[i].id=id;
        frames[i].length=(uint8_t)(bytes+2U); frames[i].data[0]=transfer; frames[i].data[1]=(uint8_t)i;
        memcpy(frames[i].data+2,packet+i*6U,bytes);
    }
    *frame_count=count; return JM_OK;
}

jm_status_t HostProtocol_EncodeReply(const host_reply_t *reply,bsp_can_frame_t *frames,
                                    size_t capacity,size_t *frame_count)
{
    if (frame_count!=NULL) *frame_count=0U;
    if (reply==NULL || (unsigned)reply->stage>HOST_REPLY_CHALLENGE) return JM_INVALID_ARGUMENT;
    if (reply->stage==HOST_REPLY_CHALLENGE) {
        if (reply->result!=JM_OK) return JM_INVALID_ARGUMENT;
        uint8_t challenge[8];
        put32(challenge,reply->challenge[0]); put32(challenge+4,reply->challenge[1]);
        return encode(0x82U,reply->session_id,reply->host_sequence,reply->stop_epoch,challenge,sizeof(challenge),
                      HOST_PROTOCOL_REPLY_ID(node),frames,capacity,frame_count);
    }
    return encode(0x80U,reply->session_id,reply->host_sequence,reply->stop_epoch,NULL,0U,
                  HOST_PROTOCOL_REPLY_ID(node),frames,capacity,frame_count);
}

jm_status_t HostProtocol_EncodeTelemetry(const motor_snapshot_t *snapshot,uint32_t session_id,bsp_can_frame_t *frames,
                                        size_t capacity,size_t *frame_count)
{
    if (snapshot==NULL) return JM_INVALID_ARGUMENT;
    uint8_t body[40]={0};
    body[0]=(uint8_t)snapshot->state; body[1]=(uint8_t)snapshot->mode; body[2]=(uint8_t)snapshot->bus.source;
    put32(body+4,snapshot->faults); put32(body+8,snapshot->applied_setpoint_sequence);
    uint32_t turns; memcpy(&turns,&snapshot->position.turns,4U); put32(body+12,turns);
    put_float(body+16,snapshot->position.angle_rad); put_float(body+20,snapshot->velocity_rad_s);
    put_float(body+24,snapshot->id_a); put_float(body+28,snapshot->iq_a);
    put_float(body+32,snapshot->bus.volts); put32(body+36,snapshot->encoder_age_us);
    return encode(0x81U,session_id,snapshot->stamp.sequence,snapshot->stop_epoch,body,sizeof(body),
                  HOST_PROTOCOL_TELEMETRY_ID(node),frames,capacity,frame_count);
}

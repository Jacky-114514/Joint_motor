#include "remote_host.h"
#include "bsp_random.h"
#include <string.h>

#define REPLY_CACHE_SIZE 8U
static remote_host_state_t state;
static host_reply_t replies[REPLY_CACHE_SIZE];
static bool reply_used[REPLY_CACHE_SIZE];
static unsigned reply_next;
static bool have_sequence, challenge_pending;
static uint32_t pending_session, pending_challenge[2], challenge_time;

void RemoteHost_Reset(void)
{
    memset(&state,0,sizeof(state)); memset(reply_used,0,sizeof(reply_used));
    have_sequence=false; challenge_pending=false; reply_next=0U;
}

jm_status_t RemoteHost_CreateChallenge(uint32_t session_id,uint32_t now_us,uint32_t challenge[2])
{
    if (session_id==0U || challenge==NULL) return JM_INVALID_ARGUMENT;
    RemoteHost_Reset();
    if (BSP_Random_GetWord(&pending_challenge[0])!=JM_OK ||
        BSP_Random_GetWord(&pending_challenge[1])!=JM_OK) return JM_IO_ERROR;
    if ((pending_challenge[0]|pending_challenge[1])==0U) return JM_IO_ERROR;
    pending_session=session_id; challenge_time=now_us; challenge_pending=true;
    challenge[0]=pending_challenge[0]; challenge[1]=pending_challenge[1]; return JM_OK;
}

jm_status_t RemoteHost_BeginSession(uint32_t session_id,uint32_t now_us)
{
    if (session_id==0U) return JM_INVALID_ARGUMENT;
    RemoteHost_Reset(); state.online=true; state.session_id=session_id;
    state.last_valid_message_us=now_us; return JM_OK;
}

jm_status_t RemoteHost_Confirm(uint32_t session_id,const uint32_t challenge[2],uint32_t now_us)
{
    if (challenge==NULL) return JM_INVALID_ARGUMENT;
    if (!challenge_pending || session_id!=pending_session ||
        (uint32_t)(now_us-challenge_time)>2000000U ||
        challenge[0]!=pending_challenge[0] || challenge[1]!=pending_challenge[1]) {
        challenge_pending=false; return JM_STALE;
    }
    return RemoteHost_BeginSession(session_id,now_us);
}

jm_status_t RemoteHost_Accept(const host_command_t *command,uint32_t now_us)
{
    if (command==NULL) return JM_INVALID_ARGUMENT;
    if (!state.online || command->session_id!=state.session_id) return JM_NOT_READY;
    uint32_t difference=command->host_sequence-state.last_host_sequence;
    if (have_sequence && (difference==0U || difference>=0x80000000U)) return JM_STALE;
    state.last_host_sequence=command->host_sequence; have_sequence=true;
    state.last_valid_message_us=now_us; return JM_OK;
}

jm_status_t RemoteHost_RememberReply(const host_reply_t *reply)
{
    if (reply==NULL || reply->session_id!=state.session_id) return JM_INVALID_ARGUMENT;
    unsigned slot=REPLY_CACHE_SIZE;
    for (unsigned i=0;i<REPLY_CACHE_SIZE;++i) if (reply_used[i] && replies[i].host_sequence==reply->host_sequence) { slot=i; break; }
    if (slot==REPLY_CACHE_SIZE) { slot=reply_next; reply_next=(reply_next+1U)%REPLY_CACHE_SIZE; }
    replies[slot]=*reply; reply_used[slot]=true; return JM_OK;
}

jm_status_t RemoteHost_FindReply(uint32_t session_id,uint32_t host_sequence,host_reply_t *reply)
{
    if (reply==NULL) return JM_INVALID_ARGUMENT;
    for (unsigned i=0;i<REPLY_CACHE_SIZE;++i) if (reply_used[i] && replies[i].session_id==session_id &&
        replies[i].host_sequence==host_sequence) { *reply=replies[i]; return JM_OK; }
    return JM_EMPTY;
}

void RemoteHost_GetState(remote_host_state_t *out) { if (out!=NULL) *out=state; }
bool RemoteHost_IsTimedOut(uint32_t now_us,uint32_t timeout_us)
{
    return state.online && (uint32_t)(now_us-state.last_valid_message_us)>=timeout_us;
}

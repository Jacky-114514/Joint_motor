#include "mt6701qt.h"
#include "bsp_i2c.h"
#include "bsp_system.h"
#include <stdbool.h>
#include <string.h>

static mt6701qt_config_t configuration;
static uint8_t register_address, high_byte, low_byte;
static uint8_t phase;
static uint32_t transaction_id, sample_sequence, sample_started;
static bool initialized;
static bool cancel_requested;

static jm_status_t submit_register(uint8_t address,uint8_t *value)
{
    register_address=address;
    bsp_i2c_transaction_t request={0};
    request.transaction_id=++transaction_id; request.address_7bit=configuration.address_7bit;
    request.tx_data=&register_address; request.tx_length=1U;
    request.rx_data=value; request.rx_length=1U;
    request.timeout_us=configuration.transaction_timeout_us;
    return BSP_I2C_Submit(&request);
}

jm_status_t MT6701QT_Init(const mt6701qt_config_t *config)
{
    if (config==NULL || (config->address_7bit!=0x06U && config->address_7bit!=0x46U) ||
        config->transaction_timeout_us==0U || config->transaction_timeout_us>=0x40000000U) return JM_INVALID_ARGUMENT;
    if (phase!=0U) return JM_BUSY;
    cancel_requested=false;
    configuration=*config; sample_sequence=0U; initialized=true; return JM_OK;
}

jm_status_t MT6701QT_RequestSample(uint32_t now_us)
{
    if (!initialized) return JM_NOT_READY;
    if (phase!=0U) return JM_BUSY;
    sample_started=now_us;
    jm_status_t result=submit_register(0x03U,&high_byte);
    if (result==JM_OK) phase=1U;
    return result;
}

jm_status_t MT6701QT_Poll(uint32_t now_us,encoder_sample_t *sample)
{
    if (sample==NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    (void)BSP_I2C_ServiceTimeout(now_us);
    if (phase==0U) return JM_EMPTY;
    bsp_i2c_completion_t completion;
    jm_status_t status=BSP_I2C_PollCompletion(&completion);
    if (status!=JM_OK) return status;
    if (phase==1U) sample_started=completion.started_us;
    bool valid=completion.transaction_id==transaction_id &&
        completion.result==BSP_I2C_TRANSFER_COMPLETE && completion.received_length==1U;
    /* 高字节已完成但整次采样未完成时，取消仍禁止启动低字节的新事务。 */
    if (phase==1U && cancel_requested) valid=false;
    if (valid && phase==1U) {
        /* 严格遵循数据手册的先 0x03 后 0x04 两次单字节读。 */
        status=submit_register(0x04U,&low_byte);
        if (status==JM_OK) { phase=2U; return JM_EMPTY; }
        valid=false;
    }
    memset(sample,0,sizeof(*sample)); sample->stamp.sequence=++sample_sequence;
    sample->stamp.time_us=sample_started; sample->acquisition_us=BSP_TimeNowUs()-sample_started;
    sample->valid=valid;
    phase=0U;
    cancel_requested=false;
    if (!valid) return completion.result==BSP_I2C_TRANSFER_TIMEOUT ? JM_TIMEOUT : JM_IO_ERROR;
    uint16_t raw=(uint16_t)(((uint16_t)high_byte<<6)|((uint16_t)low_byte>>2));
    sample->mechanical_angle_rad=(float)raw*(6.283185307179586f/16384.0f);
    return JM_OK;
}

jm_status_t MT6701QT_Cancel(void)
{
    if (phase==0U) return JM_EMPTY;
    cancel_requested=true;
    return BSP_I2C_Cancel(transaction_id);
}

#include "mt6701qt.h"
#include "bsp_i2c.h"
#include "bsp_system.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr,"%s:%d: %s\n",__FILE__,__LINE__,#condition); exit(1); \
} } while (0)
static bsp_i2c_transaction_t borrowed;
static bsp_i2c_completion_t completion;
static bool active,done;
static uint32_t now;
uint32_t BSP_TimeNowUs(void) { return now; }
jm_status_t BSP_I2C_Submit(const bsp_i2c_transaction_t *request)
{
    if (active) return JM_BUSY;
    CHECK(request->address_7bit==0x06U && request->tx_length==1U && request->rx_length==1U);
    borrowed=*request; active=true; done=false;
    completion=(bsp_i2c_completion_t){.transaction_id=request->transaction_id,.started_us=now};
    return JM_OK;
}
jm_status_t BSP_I2C_PollCompletion(bsp_i2c_completion_t *out)
{
    if (!done) return JM_EMPTY;
    *out=completion; active=false; done=false; memset(&borrowed,0,sizeof(borrowed)); return JM_OK;
}
jm_status_t BSP_I2C_ServiceTimeout(uint32_t time_us)
{
    if (active && !done && (uint32_t)(time_us-completion.started_us)>=borrowed.timeout_us) {
        completion.result=BSP_I2C_TRANSFER_TIMEOUT; done=true; return JM_TIMEOUT;
    }
    return JM_OK;
}
jm_status_t BSP_I2C_Cancel(uint32_t id)
{
    CHECK(active && id==borrowed.transaction_id);
    if (!done) { completion.result=BSP_I2C_TRANSFER_CANCELLED; done=true; }
    return JM_OK;
}
static void finish(uint8_t value)
{
    CHECK(active && !done); *borrowed.rx_data=value; done=true;
    completion.result=BSP_I2C_TRANSFER_COMPLETE; completion.received_length=1U; completion.completed_us=now;
}

int main(void)
{
    const mt6701qt_config_t config={0x06U,2500U}; encoder_sample_t sample;
    CHECK(MT6701QT_Init(&config)==JM_OK);
    now=100U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    CHECK(*borrowed.tx_data==0x03U && MT6701QT_RequestSample(now)==JM_BUSY);
    CHECK(MT6701QT_Poll(now,&sample)==JM_EMPTY);
    now=200U; finish(0x80U);
    CHECK(MT6701QT_Poll(now,&sample)==JM_EMPTY && *borrowed.tx_data==0x04U);
    now=300U; finish(0x03U);
    CHECK(MT6701QT_Poll(now,&sample)==JM_OK && sample.valid);
    CHECK(fabsf(sample.mechanical_angle_rad-3.141592653589793f)<1.0e-6f);
    CHECK(sample.stamp.time_us==100U && sample.acquisition_us==200U);
    now=500U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    now=3000U; CHECK(MT6701QT_Poll(now,&sample)==JM_TIMEOUT && !sample.valid);
    CHECK(!active && sample.stamp.time_us==500U);
    now=4000U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    CHECK(MT6701QT_Cancel()==JM_OK && active);
    CHECK(MT6701QT_Poll(now,&sample)==JM_IO_ERROR && !sample.valid && !active);
    now=5000U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    now=5100U; finish(0xFFU); CHECK(MT6701QT_Poll(now,&sample)==JM_EMPTY);
    now=5200U; finish(0xFCU); CHECK(MT6701QT_Poll(now,&sample)==JM_OK);
    CHECK(sample.mechanical_angle_rad<6.283185307179586f && sample.mechanical_angle_rad>6.28f);
    /* 取消发生在高字节完成之后，也不能再启动低字节事务。 */
    now=6000U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    finish(0U); CHECK(MT6701QT_Cancel()==JM_OK);
    CHECK(MT6701QT_Poll(now,&sample)==JM_IO_ERROR && !sample.valid && !active);
    /* 整次采样的最后一个事务先完成时，取消保留完整的成功结果。 */
    now=7000U; CHECK(MT6701QT_RequestSample(now)==JM_OK);
    finish(0U); CHECK(MT6701QT_Poll(now,&sample)==JM_EMPTY && active);
    finish(0U); CHECK(MT6701QT_Cancel()==JM_OK);
    CHECK(MT6701QT_Poll(now,&sample)==JM_OK && sample.mechanical_angle_rad==0.0f);
    puts("MT6701 asynchronous sampling tests passed"); return 0;
}

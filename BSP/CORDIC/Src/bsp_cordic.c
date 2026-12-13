#include "bsp_cordic.h"

#include <stdbool.h>
#include <stdint.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>

#if defined(STM32G474xx) && !defined(JM_NATIVE_TEST)
#include "stm32g4xx_hal.h"
#define CORDIC_HARDWARE_BACKEND 1
#else
#define CORDIC_HARDWARE_BACKEND 0
#endif

#define CORDIC_PI_F 3.14159265358979323846f
#define CORDIC_Q31_PER_RAD (2147483648.0f / CORDIC_PI_F)
#define CORDIC_WAIT_LIMIT 128U

static bool initialized;

jm_status_t BSP_CORDIC_Init(void)
{
#if CORDIC_HARDWARE_BACKEND
    /* 独占此单元；明确重置，避免继承其他函数或旧结果的状态。 */
    __HAL_RCC_CORDIC_CLK_ENABLE();
    __HAL_RCC_CORDIC_FORCE_RESET();
    __HAL_RCC_CORDIC_RELEASE_RESET();
    CORDIC->CSR = CORDIC_FUNCTION_COSINE | CORDIC_PRECISION_6CYCLES
        | CORDIC_SCALE_0 | CORDIC_NBWRITE_2 | CORDIC_NBREAD_2
        | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS;
#endif
    initialized = true;
    return JM_OK;
}

jm_status_t BSP_CORDIC_SinCosRad(float angle_rad, float *sine, float *cosine)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    if (sine == NULL || cosine == NULL || sine == cosine || !(fabsf(angle_rad) <= CORDIC_PI_F)) {
        return JM_INVALID_ARGUMENT;
    }
#if CORDIC_HARDWARE_BACKEND
    /* 角度采用 angle/pi 的 Q1.31 编码，+pi 与 -pi 等价；避免 +1 转换溢出。 */
    const float scaled_angle = angle_rad * CORDIC_Q31_PER_RAD;
    const int32_t angle_q31 = fabsf(angle_rad) == CORDIC_PI_F
        ? INT32_MIN : scaled_angle >= 2147483648.0f ? INT32_MAX : (int32_t)scaled_angle;
    CORDIC->WDATA = (uint32_t)angle_q31;
    CORDIC->WDATA = UINT32_C(0x7fffffff);
    for (uint32_t attempt = 0U; attempt < CORDIC_WAIT_LIMIT; ++attempt) {
        if ((CORDIC->CSR & CORDIC_CSR_RRDY) != 0U) {
            const int32_t cosine_q31 = (int32_t)CORDIC->RDATA;
            const int32_t sine_q31 = (int32_t)CORDIC->RDATA;
            *cosine = (float)cosine_q31 * (1.0f / 2147483648.0f);
            *sine = (float)sine_q31 * (1.0f / 2147483648.0f);
            return JM_OK;
        }
    }
    initialized = false;
    return JM_TIMEOUT;
#else
    /* 本机测试和无 CORDIC 的移植平台使用完整软件后端。 */
    *sine = sinf(angle_rad);
    *cosine = cosf(angle_rad);
    return JM_OK;
#endif
}

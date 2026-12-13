#include "bsp_fmac.h"

#include <stdbool.h>
#include <limits.h>
#include <string.h>

static int16_t coefficients[BSP_FMAC_FIR_MAX_TAPS];
static int16_t history[BSP_FMAC_FIR_MAX_TAPS];
static size_t tap_count;
static size_t cursor;
static bool initialized;

jm_status_t BSP_FMAC_FirQ15_Init(const int16_t *new_coefficients, size_t new_tap_count)
{
    initialized = false;
    if (new_coefficients == NULL || new_tap_count == 0U || new_tap_count > BSP_FMAC_FIR_MAX_TAPS) {
        return JM_INVALID_ARGUMENT;
    }
    /* 当前采用精确软件后端，严格按接口的 64 位累加和末端舍入定义计算。
     * 移植为 FMAC 硬件后端时，应保持相同的可观测输出语义。 */
    memcpy(coefficients, new_coefficients, new_tap_count * sizeof(coefficients[0]));
    memset(history, 0, sizeof(history));
    tap_count = new_tap_count;
    cursor = 0U;
    initialized = true;
    return JM_OK;
}

jm_status_t BSP_FMAC_FirQ15_Reset(void)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    memset(history, 0, sizeof(history));
    cursor = 0U;
    return JM_OK;
}

jm_status_t BSP_FMAC_FirQ15_Process(int16_t sample, int16_t *output)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    if (output == NULL) {
        return JM_INVALID_ARGUMENT;
    }
    history[cursor] = sample;
    size_t index = cursor;
    int64_t sum = 0;
    for (size_t coefficient = 0U; coefficient < tap_count; ++coefficient) {
        sum += (int64_t)coefficients[coefficient] * history[index];
        index = index == 0U ? tap_count - 1U : index - 1U;
    }
    cursor = cursor + 1U == tap_count ? 0U : cursor + 1U;
    /* 整数除法向零截断，先按符号加半个量化步，得到中点远离零的最近舍入。 */
    int64_t rounded = sum >= 0 ? (sum + 16384) / 32768 : (sum - 16384) / 32768;
    if (rounded > INT16_MAX) {
        rounded = INT16_MAX;
    } else if (rounded < INT16_MIN) {
        rounded = INT16_MIN;
    }
    *output = (int16_t)rounded;
    return JM_OK;
}

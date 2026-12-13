#include "bsp_crc.h"

static bool initialized;

static uint32_t reflect_bits(uint32_t value, uint8_t width)
{
    uint32_t reversed = 0U;
    for (uint8_t bit = 0U; bit < width; ++bit) {
        reversed = (reversed << 1U) | (value & 1U);
        value >>= 1U;
    }
    return reversed;
}

jm_status_t BSP_CRC_Init(void)
{
    /* 软件后端完整实现参数语义，避免把外设默认 CRC 冒充协议 CRC。 */
    initialized = true;
    return JM_OK;
}

jm_status_t BSP_CRC_Calculate(const bsp_crc_spec_t *spec, const uint8_t *data,
                             size_t length, uint32_t *result)
{
    if (!initialized) {
        return JM_NOT_READY;
    }
    if (spec == NULL || result == NULL || (data == NULL && length != 0U)) {
        return JM_INVALID_ARGUMENT;
    }
    if (spec->width != 8U && spec->width != 16U && spec->width != 32U) {
        return JM_UNSUPPORTED;
    }
    const uint32_t mask = spec->width == 32U ? UINT32_MAX
        : (UINT32_C(1) << spec->width) - 1U;
    const uint32_t top_bit = UINT32_C(1) << (spec->width - 1U);
    if (spec->polynomial == 0U || (spec->polynomial & ~mask) != 0U
        || (spec->initial & ~mask) != 0U || (spec->xor_output & ~mask) != 0U) {
        return JM_INVALID_ARGUMENT;
    }
    uint32_t crc = spec->initial;
    for (size_t index = 0U; index < length; ++index) {
        const uint32_t byte = spec->reflect_input ? reflect_bits(data[index], 8U) : data[index];
        crc ^= byte << (spec->width - 8U);
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            crc = (crc & top_bit) != 0U ? (crc << 1U) ^ spec->polynomial : crc << 1U;
            crc &= mask;
        }
    }
    if (spec->reflect_output) {
        crc = reflect_bits(crc, spec->width);
    }
    *result = (crc ^ spec->xor_output) & mask;
    return JM_OK;
}

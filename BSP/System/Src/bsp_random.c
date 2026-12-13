#include "bsp_random.h"
#include "bsp_system.h"
#include "stm32g4xx_hal.h"
#include <stdbool.h>

static bool ready;
static bool previous_valid;
static uint32_t previous_word;

jm_status_t BSP_Random_Init(void)
{
    ready = false;
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
    osc.HSI48State = RCC_HSI48_ON;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) return JM_IO_ERROR;
    RCC_PeriphCLKInitTypeDef clock = {0};
    clock.PeriphClockSelection = RCC_PERIPHCLK_RNG;
    clock.RngClockSelection = RCC_RNGCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&clock) != HAL_OK) return JM_IO_ERROR;
    __HAL_RCC_RNG_CLK_ENABLE();
    __HAL_RCC_RNG_FORCE_RESET();
    __HAL_RCC_RNG_RELEASE_RESET();
    RNG->CR = RNG_CR_RNGEN;
    previous_valid = false;
    ready = true;
    uint32_t discarded;
    /* 首字只建立连续重复检测基准，不直接作为会话挑战。 */
    return BSP_Random_GetWord(&discarded);
}

jm_status_t BSP_Random_GetWord(uint32_t *value)
{
    if (value == NULL) return JM_INVALID_ARGUMENT;
    if (!ready) return JM_NOT_READY;
    uint32_t start = BSP_TimeNowUs();
    for (uint32_t polls = 0; polls < 200000U; ++polls) {
        uint32_t status = RNG->SR;
        if ((status & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) != 0U) {
            ready = false;
            RNG->CR = 0U;
            return JM_IO_ERROR;
        }
        if ((status & RNG_SR_DRDY) != 0U) {
            uint32_t word = RNG->DR;
            if (previous_valid && word == previous_word) {
                ready = false;
                RNG->CR = 0U;
                return JM_IO_ERROR;
            }
            previous_word = word;
            previous_valid = true;
            *value = word;
            return JM_OK;
        }
        if ((uint32_t)(BSP_TimeNowUs() - start) >= 1000U) break;
    }
    ready = false;
    RNG->CR = 0U;
    return JM_TIMEOUT;
}

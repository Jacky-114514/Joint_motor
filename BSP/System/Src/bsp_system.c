#include "bsp_system.h"
#include "stm32g4xx_hal.h"
#include <stdbool.h>

static bool system_ready;
static bool watchdog_running;
static bool watchdog_expired;
static bsp_control_timeout_callback_t timeout_callback;
static void *timeout_context;

static uint32_t timer_clock_hz(void)
{
    uint32_t clock = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != 0U) {
        clock *= 2U;
    }
    return clock;
}

jm_status_t BSP_System_Init(void)
{
    uint32_t clock = timer_clock_hz();
    if (clock < 1000000U || (clock % 1000000U) != 0U) {
        return JM_UNSUPPORTED;
    }
    if (system_ready) {
        return JM_OK;
    }
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();
    TIM2->CR1 = 0U;
    TIM2->DIER = 0U;
    TIM2->PSC = clock / 1000000U - 1U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CNT = 0U;
    TIM2->CR1 = TIM_CR1_URS | TIM_CR1_CEN;

    TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_URS;
    TIM7->DIER = 0U;
    TIM7->PSC = clock / 1000000U - 1U;
    TIM7->ARR = 99U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->SR = 0U;
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, 2U, 0U);
    HAL_NVIC_ClearPendingIRQ(TIM7_DAC_IRQn);
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    system_ready = true;
    return JM_OK;
}

uint32_t BSP_TimeNowUs(void)
{
    return system_ready ? TIM2->CNT : 0U;
}

jm_status_t BSP_ControlWatchdog_Start(uint32_t timeout_us,
                                     bsp_control_timeout_callback_t callback,
                                     void *user)
{
    if (!system_ready) {
        return JM_NOT_READY;
    }
    if (callback == NULL || timeout_us < 2U || timeout_us > 65536U) {
        return JM_INVALID_ARGUMENT;
    }
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (watchdog_running) {
        BSP_CriticalExit(key);
        return JM_BUSY;
    }
    TIM7->CR1 &= ~TIM_CR1_CEN;
    TIM7->DIER = 0U;
    TIM7->ARR = timeout_us - 1U;
    TIM7->EGR = TIM_EGR_UG;
    TIM7->CNT = 0U;
    TIM7->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM7_DAC_IRQn);
    timeout_callback = callback;
    timeout_context = user;
    watchdog_expired = false;
    watchdog_running = true;
    TIM7->DIER = TIM_DIER_UIE;
    TIM7->CR1 |= TIM_CR1_CEN;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_ControlWatchdog_Refresh(void)
{
    if (!system_ready) {
        return JM_NOT_READY;
    }
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t was_enabled = TIM7->CR1 & TIM_CR1_CEN;
    TIM7->CR1 &= ~TIM_CR1_CEN;
    /* 停止后再检查 UIF，避免已经到期的事件被刷新操作吞掉。 */
    if (!watchdog_running || watchdog_expired || was_enabled == 0U ||
        (TIM7->SR & TIM_SR_UIF) != 0U) {
        BSP_CriticalExit(key);
        return watchdog_expired || watchdog_running ? JM_FAULT : JM_NOT_READY;
    }
    TIM7->CNT = 0U;
    TIM7->CR1 |= TIM_CR1_CEN;
    BSP_CriticalExit(key);
    return JM_OK;
}

void BSP_ControlWatchdog_Stop(void)
{
    if (!system_ready) {
        return;
    }
    bsp_irq_key_t key = BSP_CriticalEnter();
    TIM7->CR1 &= ~TIM_CR1_CEN;
    TIM7->DIER = 0U;
    TIM7->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM7_DAC_IRQn);
    watchdog_running = false;
    timeout_callback = NULL;
    timeout_context = NULL;
    BSP_CriticalExit(key);
}

void BSP_TIM7_IRQHandler(void)
{
    if ((TIM7->SR & TIM_SR_UIF) == 0U) {
        return;
    }
    TIM7->SR = 0U;
    TIM7->DIER = 0U;
    TIM7->CR1 &= ~TIM_CR1_CEN;
    watchdog_expired = true;
    watchdog_running = false;
    if (timeout_callback != NULL) {
        timeout_callback(timeout_context);
    }
}

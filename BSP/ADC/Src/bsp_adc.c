#include "bsp_adc.h"
#include "bsp_pwm.h"
#include "bsp_system.h"
#include "board_config.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_adc.h"
#include <stdbool.h>

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern ADC_HandleTypeDef hadc3;

static bsp_adc_frame_callback_t frame_callback;
static bsp_adc_error_callback_t error_callback;
static void *callback_context;
static bool initialized;
static bool running;
static bool rejected;
static uint32_t last_target_update;
static uint32_t last_trigger_us;

#define ADC_COMPLETION_FLAGS (ADC_ISR_JEOC | ADC_ISR_JEOS)
#define ADC_FAULT_FLAGS (ADC_ISR_JQOVF | ADC_ISR_OVR)
#define ADC_FAULT_INTERRUPTS (ADC_IER_JQOVFIE | ADC_IER_OVRIE)

static bool configuration_valid(ADC_TypeDef *adc, uint32_t channel)
{
    /* 配置由 CubeMX 生成；这里只接受已经纳入采样时序预算的硬件组合。 */
    return LL_ADC_GetResolution(adc) == LL_ADC_RESOLUTION_12B &&
           LL_ADC_GetDataAlignment(adc) == LL_ADC_DATA_ALIGN_RIGHT &&
           LL_ADC_INJ_GetTriggerSource(adc) == LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2 &&
           LL_ADC_INJ_GetTriggerEdge(adc) == LL_ADC_INJ_TRIG_EXT_RISING &&
           LL_ADC_INJ_GetSequencerLength(adc) == LL_ADC_INJ_SEQ_SCAN_DISABLE &&
           __LL_ADC_CHANNEL_TO_DECIMAL_NB(LL_ADC_INJ_GetSequencerRanks(adc, LL_ADC_INJ_RANK_1)) ==
               __LL_ADC_CHANNEL_TO_DECIMAL_NB(channel) &&
           LL_ADC_INJ_GetQueueMode(adc) == LL_ADC_INJ_QUEUE_DISABLE &&
           LL_ADC_GetChannelSamplingTime(adc, channel) == LL_ADC_SAMPLINGTIME_24CYCLES_5 &&
           LL_ADC_GetChannelSingleDiff(adc, channel) == 0U &&
           (adc->CFGR & (ADC_CFGR_JAUTO | ADC_CFGR_JDISCEN)) == 0U &&
           (adc->CFGR2 & (ADC_CFGR2_JOVSE | ADC_CFGR2_GCOMP)) == 0U &&
           (adc->CR & (ADC_CR_ADSTART | ADC_CR_JADSTART)) == 0U;
}

static void clear_flags(void)
{
    ADC1->ISR = ADC_COMPLETION_FLAGS | ADC_FAULT_FLAGS;
    ADC2->ISR = ADC_COMPLETION_FLAGS | ADC_FAULT_FLAGS;
    ADC3->ISR = ADC_COMPLETION_FLAGS | ADC_FAULT_FLAGS;
}

/* 错误回调保留单一调用点，避免内联到正常采样路径，便于审计 CCM 依赖。 */
static __attribute__((noinline)) void reject_frame(uint32_t errors)
{
    if (rejected || !running) return;
    rejected = true;
    ADC1->IER = 0U;
    ADC2->IER = 0U;
    ADC3->IER = 0U;
    clear_flags();
    /* 拒绝帧后直接关断，不等待看门狗或后续转换。 */
    BSP_PWM_Trip(MOTOR_FAULT_ADC_FRAME);
    if (error_callback != NULL) {
        error_callback(errors, last_target_update + 1U, callback_context);
    }
}

jm_status_t BSP_ADC_Init(bsp_adc_frame_callback_t on_frame,
                        bsp_adc_error_callback_t on_error, void *user)
{
    if (on_frame == NULL || on_error == NULL) return JM_INVALID_ARGUMENT;
    if (running || (TIM1->CR1 & TIM_CR1_CEN) != 0U ||
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U) return JM_BUSY;
    if (hadc1.Instance != ADC1 || hadc2.Instance != ADC2 || hadc3.Instance != ADC3) {
        return JM_NOT_READY;
    }
    if (!configuration_valid(ADC1, LL_ADC_CHANNEL_4) ||
        !configuration_valid(ADC2, LL_ADC_CHANNEL_17) ||
        !configuration_valid(ADC3, LL_ADC_CHANNEL_12) ||
        LL_ADC_GetCommonClock(ADC12_COMMON) != LL_ADC_CLOCK_ASYNC_DIV1 ||
        LL_ADC_GetCommonClock(ADC345_COMMON) != LL_ADC_CLOCK_ASYNC_DIV1 ||
        LL_ADC_GetMultimode(ADC12_COMMON) != LL_ADC_MULTI_INDEPENDENT ||
        LL_ADC_GetMultimode(ADC345_COMMON) != LL_ADC_MULTI_INDEPENDENT ||
        HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC12) != BSP_BOARD_ADC_CLOCK_HZ ||
        HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC345) != BSP_BOARD_ADC_CLOCK_HZ) {
        initialized = false;
        return JM_UNSUPPORTED;
    }
    ADC1->IER = 0U;
    ADC2->IER = 0U;
    ADC3->IER = 0U;
    HAL_NVIC_DisableIRQ(ADC1_2_IRQn);
    HAL_NVIC_DisableIRQ(ADC3_IRQn);
    /* 单端 ADC 本体校准与 CurrentSense 的模拟零偏校准是两个步骤。 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK) {
        initialized = false;
        return JM_IO_ERROR;
    }
    frame_callback = on_frame;
    error_callback = on_error;
    callback_context = user;
    last_target_update = 0U;
    last_trigger_us = 0U;
    rejected = false;
    clear_flags();
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 3U, 0U);
    HAL_NVIC_SetPriority(ADC3_IRQn, 3U, 0U);
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    HAL_NVIC_ClearPendingIRQ(ADC3_IRQn);
    initialized = true;
    return JM_OK;
}

jm_status_t BSP_ADC_GetScale(bsp_adc_scale_t *scale)
{
    if (scale == NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    scale->full_scale_count = 4096U;
    scale->reference_voltage_v = BSP_BOARD_ADC_REFERENCE_V;
    return JM_OK;
}

jm_status_t BSP_ADC_Start(void)
{
    if (!initialized) return JM_NOT_READY;
    if (running || (TIM1->CR1 & TIM_CR1_CEN) != 0U ||
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U) return JM_BUSY;
    clear_flags();
    /* 三个独立 ADC 均使用同一个 TIM1 TRGO2 上升沿；先全部进入等待触发状态。 */
    if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) return JM_IO_ERROR;
    if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK) {
        (void)HAL_ADCEx_InjectedStop(&hadc1);
        return JM_IO_ERROR;
    }
    if (HAL_ADCEx_InjectedStart(&hadc3) != HAL_OK) {
        (void)HAL_ADCEx_InjectedStop(&hadc2);
        (void)HAL_ADCEx_InjectedStop(&hadc1);
        return JM_IO_ERROR;
    }
    last_target_update = 0U;
    last_trigger_us = 0U;
    rejected = false;
    clear_flags();
    running = true;
    ADC1->IER = ADC_FAULT_INTERRUPTS;
    ADC2->IER = ADC_FAULT_INTERRUPTS;
    ADC3->IER = ADC_FAULT_INTERRUPTS | ADC_IER_JEOSIE;
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    HAL_NVIC_ClearPendingIRQ(ADC3_IRQn);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
    HAL_NVIC_EnableIRQ(ADC3_IRQn);
    return JM_OK;
}

jm_status_t BSP_ADC_Stop(void)
{
    if (!initialized) return JM_NOT_READY;
    if (__get_IPSR() != 0U || (TIM1->CR1 & TIM_CR1_CEN) != 0U ||
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U) return JM_BUSY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    ADC1->IER = 0U;
    ADC2->IER = 0U;
    ADC3->IER = 0U;
    HAL_NVIC_DisableIRQ(ADC1_2_IRQn);
    HAL_NVIC_DisableIRQ(ADC3_IRQn);
    running = false;
    BSP_CriticalExit(key);
    /* 任务上下文运行到此时，先前的 ADC ISR 已返回；随后终止硬件转换。 */
    HAL_StatusTypeDef s1 = HAL_ADCEx_InjectedStop(&hadc1);
    HAL_StatusTypeDef s2 = HAL_ADCEx_InjectedStop(&hadc2);
    HAL_StatusTypeDef s3 = HAL_ADCEx_InjectedStop(&hadc3);
    clear_flags();
    HAL_NVIC_ClearPendingIRQ(ADC1_2_IRQn);
    HAL_NVIC_ClearPendingIRQ(ADC3_IRQn);
    return s1 == HAL_OK && s2 == HAL_OK && s3 == HAL_OK ? JM_OK : JM_IO_ERROR;
}

void BSP_ADC_ErrorIRQHandler(void)
{
    uint32_t status = ADC1->ISR | ADC2->ISR | ADC3->ISR;
    if ((status & ADC_FAULT_FLAGS) != 0U) {
        reject_frame(BSP_ADC_ERROR_HARDWARE);
    }
}

void BSP_ADC_IRQHandler(void)
{
    if (!running || rejected) {
        ADC3->ISR = ADC_COMPLETION_FLAGS | ADC_FAULT_FLAGS;
        return;
    }
    /* 正常帧只读一次各路状态。仅在 ADC1/2 尚未完成时启动有界等待。 */
    const uint32_t adc3 = ADC3->ISR;
    uint32_t adc1 = ADC1->ISR, adc2 = ADC2->ISR;
    if (((adc1 | adc2 | adc3) & ADC_FAULT_FLAGS) != 0U) {
        reject_frame(BSP_ADC_ERROR_HARDWARE);
        return;
    }
    if ((adc3 & ADC_ISR_JEOS) == 0U) return;
    if ((adc1 & adc2 & ADC_ISR_JEOS) == 0U) {
        const uint32_t entry_us = BSP_TimeNowUs();
        for (uint32_t attempt = 0U; attempt < 256U; ++attempt) {
            adc1 = ADC1->ISR;
            adc2 = ADC2->ISR;
            if ((adc1 & adc2 & ADC_ISR_JEOS) != 0U || BSP_TimeNowUs() - entry_us >= 2U) break;
        }
        if (((adc1 | adc2 | ADC3->ISR) & ADC_FAULT_FLAGS) != 0U) {
            reject_frame(BSP_ADC_ERROR_HARDWARE);
            return;
        }
        if ((adc1 & adc2 & ADC_ISR_JEOS) == 0U) {
            reject_frame(BSP_ADC_ERROR_INCOMPLETE);
            return;
        }
    }
    bsp_pwm_sample_context_t timing;
    if (BSP_PWM_GetSampleContext(&timing) != JM_OK) {
        reject_frame(BSP_ADC_ERROR_SEQUENCE);
        return;
    }
    uint32_t interval = timing.trigger_us - last_trigger_us;
    if (timing.target_update_seq != last_target_update + 1U ||
        (last_target_update != 0U && (interval < 48U || interval > 52U))) {
        reject_frame(BSP_ADC_ERROR_TRIGGER_LOST);
        return;
    }
    /* JDR 无周期标签。只有完成标志、清理历史、定时器相位和时间间隔一致，
     * 才能把本组三路结果赋予同一个软件采样序号。 */
    bsp_adc_frame_t frame;
    frame.error_flags = 0U;
    frame.stamp.sequence = timing.target_update_seq;
    frame.stamp.time_us = timing.trigger_us;
    bsp_irq_key_t key = BSP_CriticalEnter();
    /* 验时后若被更高优先级中断拖延，不得再读取可能已经覆写的 JDR。
     * 三路取数和清标志作为同一短临界区完成，期间不会跨越下一触发。 */
    if (BSP_TimeNowUs() - timing.trigger_us > BSP_BOARD_ADC_MAX_LATENCY_US) {
        BSP_CriticalExit(key);
        reject_frame(BSP_ADC_ERROR_SEQUENCE);
        return;
    }
    frame.raw[0] = ADC3->JDR1;
    frame.raw[1] = ADC1->JDR1;
    frame.raw[2] = ADC2->JDR1;
    frame.completed_mask = MOTOR_PHASE_ALL_MASK;
    frame.window_valid_mask = timing.valid_mask;
    frame.target_update_seq = timing.target_update_seq;
    frame.commit_deadline_us = timing.commit_deadline_us;
    clear_flags();
    last_target_update = timing.target_update_seq;
    last_trigger_us = timing.trigger_us;
    BSP_CriticalExit(key);
    frame_callback(&frame, callback_context);
}

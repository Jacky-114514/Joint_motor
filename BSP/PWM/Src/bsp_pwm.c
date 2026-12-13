#include "bsp_pwm.h"
#include "bsp_system.h"
#include "board_config.h"
#include "stm32g4xx_hal.h"
#include <math.h>
#include <string.h>

extern TIM_HandleTypeDef htim1;

static bsp_pwm_config_t pwm_config;
static bsp_pwm_safety_state_t safety;
static bool initialized;
static bool timebase_running;
static bool pending_valid;
static uint32_t update_sequence;
static uint32_t pending_sequence;
static uint32_t pending_compare[3];
static uint32_t active_compare[3];
static uint32_t last_update_us;
static uint32_t sample_compare_limit;
/* 0=关闭，1=等待预充，2=预充首周期，3=等待中性矢量，4=正常使能。 */
static uint8_t arm_phase;

static uint32_t timer_clock_hz(void)
{
    uint32_t clock = HAL_RCC_GetPCLK2Freq();
    return (RCC->CFGR & RCC_CFGR_PPRE2) == 0U ? clock : clock * 2U;
}

static bool read_phase(uint32_t *phase)
{
    /* 计数方向可能在读 CNT 时翻转，最多重读三次，禁止无界重试。 */
    for (uint32_t attempt = 0U; attempt < 3U; ++attempt) {
        uint32_t before = TIM1->CR1 & TIM_CR1_DIR;
        uint32_t count = TIM1->CNT;
        uint32_t after = TIM1->CR1 & TIM_CR1_DIR;
        if (before == after && count <= BSP_BOARD_PWM_ARR) {
            *phase = before != 0U ? 2U * BSP_BOARD_PWM_ARR - count : count;
            return true;
        }
    }
    return false;
}

static void write_compare(const uint32_t compare[3])
{
    TIM1->CCR3 = compare[0];
    TIM1->CCR2 = compare[1];
    TIM1->CCR1 = compare[2];
}

static void disable_output(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    __DSB();
    safety.armed = false;
    arm_phase = 0U;
    pending_valid = false;
}

static void trip_locked(motor_faults_t faults)
{
    disable_output();
    safety.latched_stop = true;
    safety.faults |= faults;
    ++safety.stop_epoch;
    safety.last_stop_us = BSP_TimeNowUs();
}

jm_status_t BSP_PWM_Init(const bsp_pwm_config_t *config)
{
    if (config == NULL || !isfinite(config->duty_min) ||
        !isfinite(config->duty_max) || !isfinite(config->sample_guard_us) ||
        config->duty_min < 0.0f || config->duty_min >= 0.5f ||
        config->duty_max <= 0.5f || config->duty_max >= 1.0f ||
        config->sample_guard_us < 1.0f || config->sample_guard_us > 5.0f) {
        return JM_INVALID_ARGUMENT;
    }
    if (htim1.Instance != TIM1 || timer_clock_hz() != BSP_BOARD_TIM_CLOCK_HZ ||
        config->carrier_hz != BSP_BOARD_PWM_HZ ||
        config->dead_time_ns < 585U || config->dead_time_ns > 591U) {
        return JM_UNSUPPORTED;
    }
    /* 在 ADC 触发前，低侧须已越过死区并稳定到板级要求。 */
    uint32_t guard_ticks = (uint32_t)ceilf(config->sample_guard_us * BSP_BOARD_TIMER_TICKS_US);
    uint32_t largest_compare = (uint32_t)(config->duty_max * BSP_BOARD_PWM_ARR + 0.5f);
    uint32_t latest_low_on = largest_compare + 100U + guard_ticks;
    uint32_t earliest_low_off = 2U * BSP_BOARD_PWM_ARR - largest_compare;
    uint32_t aperture_end = BSP_BOARD_ADC_TRIGGER + BSP_BOARD_ADC_APERTURE_TICKS +
                            100U + guard_ticks;
    if (latest_low_on >= BSP_BOARD_ADC_TRIGGER || aperture_end >= earliest_low_off) {
        return JM_INVALID_ARGUMENT;
    }
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (timebase_running || (TIM1->BDTR & TIM_BDTR_MOE) != 0U) {
        BSP_CriticalExit(key);
        return JM_BUSY;
    }
    pwm_config = *config;
    pwm_config.dead_time_ns = 588U;
    /* 将有效窗口的两侧约束合成一个严格上限，每相只需判断一次。 */
    const uint32_t on_limit = BSP_BOARD_ADC_TRIGGER - 100U - guard_ticks;
    const uint32_t off_limit = 2U * BSP_BOARD_PWM_ARR - aperture_end;
    sample_compare_limit = on_limit < off_limit ? on_limit : off_limit;
    uint32_t next_epoch = safety.stop_epoch + 1U;
    motor_faults_t retained_faults = safety.faults;
    memset(&safety, 0, sizeof(safety));
    safety.latched_stop = true;
    /* 重建后端不能使旧命令的停止代次再次有效，也不能代替显式清故障。 */
    safety.stop_epoch = next_epoch;
    safety.faults = retained_faults;
    safety.last_stop_us = BSP_TimeNowUs();
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE | TIM_CR1_URS;
    TIM1->DIER = 0U;
    TIM1->PSC = 0U;
    TIM1->ARR = BSP_BOARD_PWM_ARR;
    TIM1->RCR = 1U;
    /* PWM1 + 预装载，CH4 使用 PWM2 产生 TRGO2 上升沿。 */
    TIM1->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 = TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3PE |
                  TIM_CCMR2_OC4M_0 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2 |
                  TIM_CCMR2_OC4PE;
    TIM1->CR2 = TIM_TRGO_UPDATE | TIM_TRGO2_OC4REF;
    TIM1->BDTR = TIM_BDTR_OSSI | 100U;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E |
                 TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC3NE;
    for (uint32_t phase = 0U; phase < 3U; ++phase) {
        active_compare[phase] = BSP_BOARD_PWM_ARR / 2U;
    }
    write_compare(active_compare);
    TIM1->CCR4 = BSP_BOARD_ADC_TRIGGER;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CNT = 0U;
    TIM1->SR = 0U;
    HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 4U, 0U);
    HAL_NVIC_ClearPendingIRQ(TIM1_UP_TIM16_IRQn);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    pending_valid = false;
    arm_phase = 0U;
    update_sequence = 0U;
    initialized = true;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_GetConfig(bsp_pwm_config_t *config)
{
    if (config == NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    *config = pwm_config;
    return JM_OK;
}

jm_status_t BSP_PWM_StartTimebase(void)
{
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (timebase_running || safety.armed) {
        BSP_CriticalExit(key);
        return JM_BUSY;
    }
    disable_output();
    /* RM0440 29.3.5：启动前写 RCR=1，从 0 向上计数，更新位于下溢。 */
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_ARPE | TIM_CR1_URS;
    TIM1->RCR = 1U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CNT = 0U;
    TIM1->SR = 0U;
    update_sequence = 0U;
    last_update_us = BSP_TimeNowUs();
    HAL_NVIC_ClearPendingIRQ(TIM1_UP_TIM16_IRQn);
    TIM1->DIER = TIM_DIER_UIE;
    timebase_running = true;
    TIM1->CR1 |= TIM_CR1_CEN;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_StopTimebase(void)
{
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (safety.armed || (TIM1->BDTR & TIM_BDTR_MOE) != 0U) {
        BSP_CriticalExit(key);
        return JM_BUSY;
    }
    TIM1->DIER = 0U;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->CNT = 0U;
    TIM1->SR = 0U;
    HAL_NVIC_ClearPendingIRQ(TIM1_UP_TIM16_IRQn);
    timebase_running = false;
    pending_valid = false;
    arm_phase = 0U;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_StageDuty(const phase_abc_t *duty, uint32_t target_update_seq)
{
    if (duty == NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    /* 正向范围判断同时拒绝 NaN 和无穷大，换算时不再复制三相输入。 */
    const float lo = pwm_config.duty_min, hi = pwm_config.duty_max;
    if (!(duty->a >= lo && duty->a <= hi && duty->b >= lo && duty->b <= hi
          && duty->c >= lo && duty->c <= hi)) return JM_INVALID_ARGUMENT;
    const uint32_t compare[3] = {
        (uint32_t)(duty->a * BSP_BOARD_PWM_ARR + 0.5f),
        (uint32_t)(duty->b * BSP_BOARD_PWM_ARR + 0.5f),
        (uint32_t)(duty->c * BSP_BOARD_PWM_ARR + 0.5f)
    };
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t phase;
    if (!initialized || !timebase_running) {
        BSP_CriticalExit(key);
        return JM_NOT_READY;
    }
    if (target_update_seq != update_sequence + 1U) {
        BSP_CriticalExit(key);
        return JM_STALE;
    }
    if (!read_phase(&phase) || phase < BSP_BOARD_ADC_TRIGGER ||
        phase >= 2U * BSP_BOARD_PWM_ARR -
                 BSP_BOARD_COMMIT_GUARD_US * BSP_BOARD_TIMER_TICKS_US) {
        BSP_CriticalExit(key);
        return JM_DEADLINE_MISSED;
    }
    if (safety.latched_stop || safety.faults != MOTOR_FAULT_NONE) {
        BSP_CriticalExit(key);
        return JM_FAULT;
    }
    /* 预充期间只有内部序列可以改动预装载；上层可重复提交中性矢量。 */
    if (arm_phase >= 1U && arm_phase <= 3U) {
        bool neutral = compare[0] == BSP_BOARD_PWM_ARR / 2U &&
                       compare[1] == compare[0] && compare[2] == compare[0];
        BSP_CriticalExit(key);
        return neutral ? JM_OK : JM_BUSY;
    }
    memcpy(pending_compare, compare, sizeof(compare));
    write_compare(compare);
    pending_sequence = target_update_seq;
    pending_valid = true;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_Arm(uint32_t expected_stop_epoch)
{
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t phase;
    if (!initialized || !timebase_running) {
        BSP_CriticalExit(key); return JM_NOT_READY;
    }
    if (expected_stop_epoch != safety.stop_epoch) {
        BSP_CriticalExit(key); return JM_STALE;
    }
    if (BSP_MOTOR_OUTPUT_VERIFIED == 0 || safety.latched_stop ||
        safety.faults != MOTOR_FAULT_NONE) {
        BSP_CriticalExit(key); return JM_NOT_READY;
    }
    if (arm_phase != 0U || safety.armed) {
        BSP_CriticalExit(key); return JM_BUSY;
    }
    if (!pending_valid || pending_sequence != update_sequence + 1U ||
        !read_phase(&phase) || phase < BSP_BOARD_ADC_TRIGGER ||
        phase >= 2U * BSP_BOARD_PWM_ARR -
                 BSP_BOARD_COMMIT_GUARD_US * BSP_BOARD_TIMER_TICKS_US) {
        BSP_CriticalExit(key); return JM_DEADLINE_MISSED;
    }
    if (pending_compare[0] != BSP_BOARD_PWM_ARR / 2U ||
        pending_compare[1] != pending_compare[0] || pending_compare[2] != pending_compare[0]) {
        BSP_CriticalExit(key); return JM_INVALID_ARGUMENT;
    }
    /* 下一更新点锁存全低侧矢量，再跨过两个更新间隔为自举电容预充。 */
    memset(pending_compare, 0, sizeof(pending_compare));
    write_compare(pending_compare);
    arm_phase = 1U;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_Disarm(void)
{
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    disable_output();
    BSP_CriticalExit(key);
    return JM_OK;
}

void BSP_PWM_Trip(motor_faults_t faults)
{
    bsp_irq_key_t key = BSP_CriticalEnter();
    trip_locked(faults);
    BSP_CriticalExit(key);
}

void BSP_PWM_FatalDisable(void)
{
    /* 致命异常不得访问普通软件状态或等待锁。 */
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U) {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        TIM1->CCER = 0U;
        __DSB();
    }
}

jm_status_t BSP_PWM_ClearFault(uint32_t expected_stop_epoch)
{
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    if (expected_stop_epoch != safety.stop_epoch) {
        BSP_CriticalExit(key); return JM_STALE;
    }
    if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U || arm_phase != 0U) {
        BSP_CriticalExit(key); return JM_BUSY;
    }
    safety.faults = MOTOR_FAULT_NONE;
    safety.latched_stop = false;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_GetSafetyState(bsp_pwm_safety_state_t *state)
{
    if (state == NULL) return JM_INVALID_ARGUMENT;
    if (!initialized) return JM_NOT_READY;
    bsp_irq_key_t key = BSP_CriticalEnter();
    *state = safety;
    BSP_CriticalExit(key);
    return JM_OK;
}

jm_status_t BSP_PWM_GetSampleContext(bsp_pwm_sample_context_t *context)
{
    if (context == NULL) return JM_INVALID_ARGUMENT;
    bsp_irq_key_t key = BSP_CriticalEnter();
    uint32_t phase;
    if (!timebase_running || !read_phase(&phase) || phase < BSP_BOARD_ADC_TRIGGER ||
        phase > BSP_BOARD_ADC_TRIGGER +
                BSP_BOARD_ADC_MAX_LATENCY_US * BSP_BOARD_TIMER_TICKS_US) {
        BSP_CriticalExit(key); return JM_STALE;
    }
    uint32_t age_us = (phase - BSP_BOARD_ADC_TRIGGER) / BSP_BOARD_TIMER_TICKS_US;
    context->trigger_us = BSP_TimeNowUs() - age_us;
    context->target_update_seq = update_sequence + 1U;
    context->commit_deadline_us = context->trigger_us + 25U - BSP_BOARD_COMMIT_GUARD_US;
    context->valid_mask = 0U;
    if (safety.armed && arm_phase == 4U) {
        for (uint32_t index = 0U; index < 3U; ++index) {
            if (active_compare[index] < sample_compare_limit) {
                context->valid_mask |= (uint8_t)(1U << index);
            }
        }
    }
    BSP_CriticalExit(key);
    return JM_OK;
}

void BSP_PWM_UpdateIRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) == 0U) return;
    TIM1->SR = ~TIM_SR_UIF;
    if (!timebase_running) return;
    uint32_t now = BSP_TimeNowUs();
    uint32_t phase;
    uint32_t interval = now - last_update_us;
    if (!read_phase(&phase) || phase > 5U * BSP_BOARD_TIMER_TICKS_US ||
        interval < 44U || interval > 56U) {
        BSP_PWM_Trip(MOTOR_FAULT_DEADLINE);
        /* 不确定的更新相位不能继续作为采样周期依据。 */
        TIM1->DIER &= ~TIM_DIER_UIE;
        return;
    }
    last_update_us = now;
    bsp_irq_key_t key = BSP_CriticalEnter();
    ++update_sequence;
    if (pending_valid && pending_sequence == update_sequence) {
        memcpy(active_compare, pending_compare, sizeof(active_compare));
        pending_valid = false;
    } else if (safety.armed || arm_phase != 0U) {
        trip_locked(MOTOR_FAULT_DEADLINE);
    }
    if (!safety.latched_stop && safety.faults == MOTOR_FAULT_NONE && arm_phase == 1U) {
        TIM1->BDTR |= TIM_BDTR_MOE;
        arm_phase = 2U;
        /* 本次 IRQ 最迟在边界后 5us 到达，再保持两段间隔，MOE 至少有效 95us。
         * 再扣除约 0.588us 死区，低侧门极仍连续导通超过一个完整 PWM 周期。 */
        memset(pending_compare, 0, sizeof(pending_compare));
        write_compare(pending_compare);
        pending_sequence = update_sequence + 1U;
        pending_valid = true;
    } else if (!safety.latched_stop && safety.faults == MOTOR_FAULT_NONE && arm_phase == 2U) {
        arm_phase = 3U;
        for (uint32_t index = 0U; index < 3U; ++index) {
            pending_compare[index] = BSP_BOARD_PWM_ARR / 2U;
        }
        write_compare(pending_compare);
        pending_sequence = update_sequence + 1U;
        pending_valid = true;
    } else if (!safety.latched_stop && safety.faults == MOTOR_FAULT_NONE && arm_phase == 3U) {
        arm_phase = 4U;
        safety.armed = true;
    }
    BSP_CriticalExit(key);
}

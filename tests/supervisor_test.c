#include "control_exchange.h"

/* 保留真实交换区，只在恢复管理者的接管边界增加顺序断言。 */
static jm_status_t observed_abort(jm_status_t reason, uint32_t epoch, motor_faults_t faults);
#define ControlExchange_AbortRequestAfterQuiesce observed_abort
#include "../Tasks/Src/task_supervisor.c"
#undef ControlExchange_AbortRequestAfterQuiesce

#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>

#define CHECK(condition) do { if (!(condition)) { \
    fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #condition); exit(1); \
} } while (0)

typedef enum {
    EVENT_STOP, EVENT_WATCHDOG_STOP, EVENT_PWM_STOP, EVENT_ADC_STOP,
    EVENT_ABORT, EVENT_RESYNC, EVENT_ADC_INIT, EVENT_ADC_START,
    EVENT_WATCHDOG_START, EVENT_PWM_START, EVENT_FATAL
} event_t;

const motor_control_config_t g_motor_config = {.fast_loop_hz = 20000U,
    .duty_min = 0.15f, .duty_max = 0.85f,
    .limits = {.max_iq_a = 0.3f, .max_velocity_rad_s = 30.0f, .command_timeout_us = 100000U}};
osThreadId_t g_encoder_thread, g_comm_thread, g_monitor_thread, g_supervisor_thread;
static event_t events[256];
static size_t event_count;
static uint32_t critical_depth, now_us;
static unsigned abort_count, resync_count, adc_init_count, delay_count, exit_after_delays;
static bool adc_running, timebase_running, watchdog_running, expect_fatal, loop_exit_armed;
static bool inject_request_before_final_recovery;
static bsp_pwm_safety_state_t safety;
static jm_status_t adc_start_result, adc_stop_result, adc_init_result;
static jm_status_t pwm_start_result, pwm_stop_result, watchdog_start_result;
static jmp_buf escape;

static void record(event_t event)
{
    CHECK(event_count < sizeof(events) / sizeof(events[0]));
    events[event_count++] = event;
}

bsp_irq_key_t BSP_CriticalEnter(void) { return critical_depth++; }
void BSP_CriticalExit(bsp_irq_key_t key)
{
    CHECK(critical_depth == key + 1U);
    critical_depth = key;
}
uint32_t BSP_TimeNowUs(void) { return now_us; }
jm_status_t BSP_System_Init(void) { return JM_OK; }
jm_status_t BSP_PWM_Init(const bsp_pwm_config_t *config)
{
    CHECK(config != NULL && config->carrier_hz == 20000U);
    return JM_OK;
}
jm_status_t MotorPower_Init(void) { return JM_OK; }
void MotorPower_GetSafetyState(bsp_pwm_safety_state_t *value) { *value = safety; }

void Tasks_RequestStop(motor_faults_t faults)
{
    record(EVENT_STOP);
    safety.armed = false;
    safety.latched_stop = true;
    safety.faults |= faults;
    ++safety.stop_epoch;
}

void Tasks_FatalError(void)
{
    record(EVENT_FATAL);
    CHECK(expect_fatal);
    longjmp(escape, 1);
}

jm_status_t BSP_ADC_Start(void)
{
    record(EVENT_ADC_START);
    CHECK(!timebase_running && !safety.armed);
    if (adc_start_result == JM_OK) adc_running = true;
    return adc_start_result;
}

jm_status_t BSP_ADC_Stop(void)
{
    record(EVENT_ADC_STOP);
    CHECK(!timebase_running && !safety.armed);
    if (adc_stop_result == JM_OK) adc_running = false;
    return adc_stop_result;
}

jm_status_t BSP_ADC_Init(bsp_adc_frame_callback_t callback,
                        bsp_adc_error_callback_t error_callback, void *user)
{
    record(EVENT_ADC_INIT);
    CHECK(!adc_running && !timebase_running && !safety.armed);
    CHECK(callback == Tasks_ControlFastCallback && error_callback == ControlFast_AdcError && user == NULL);
    ++adc_init_count;
    return adc_init_result;
}

jm_status_t BSP_ControlWatchdog_Start(uint32_t timeout_us,
                                     bsp_control_timeout_callback_t callback, void *user)
{
    record(EVENT_WATCHDOG_START);
    CHECK(adc_running && !safety.armed);
    CHECK(timeout_us == APP_CONTROL_WATCHDOG_US && callback == ControlFast_Watchdog && user == NULL);
    if (watchdog_start_result == JM_OK) watchdog_running = true;
    return watchdog_start_result;
}

void BSP_ControlWatchdog_Stop(void)
{
    record(EVENT_WATCHDOG_STOP);
    watchdog_running = false;
}

jm_status_t BSP_PWM_StartTimebase(void)
{
    record(EVENT_PWM_START);
    CHECK(adc_running && watchdog_running && !safety.armed);
    if (pwm_start_result == JM_OK) timebase_running = true;
    return pwm_start_result;
}

jm_status_t BSP_PWM_StopTimebase(void)
{
    record(EVENT_PWM_STOP);
    CHECK(!safety.armed);
    if (pwm_stop_result == JM_OK) timebase_running = false;
    return pwm_stop_result;
}

jm_status_t ControlFast_Init(void) { return JM_OK; }
void ControlFast_ResyncAfterQuiesce(void)
{
    record(EVENT_RESYNC);
    CHECK(!adc_running && !timebase_running && !safety.armed);
    CHECK(abort_count > resync_count);
    ++resync_count;
}
uint32_t ControlFast_LastActivityUs(void) { return 0U; }
void Tasks_ControlFastCallback(const bsp_adc_frame_t *frame, void *user) { (void)frame; (void)user; }
void ControlFast_AdcError(uint32_t error, uint32_t sequence, void *user)
{
    (void)error; (void)sequence; (void)user;
}
void ControlFast_Watchdog(void *user) { (void)user; }

uint32_t osThreadFlagsSet(osThreadId_t thread, uint32_t flags) { (void)thread; return flags; }
osStatus_t osDelay(uint32_t ticks)
{
    (void)ticks;
    CHECK(loop_exit_armed);
    ++delay_count;
    if (inject_request_before_final_recovery && delay_count == 4U) {
        control_request_result_t previous;
        CHECK(ControlExchange_TryTakeResult(&previous) == JM_OK && previous.request_id == 42U);
        control_request_t request = {.request_id = 55U, .kind = CONTROL_REQUEST_CALIBRATE_CURRENT};
        CHECK(ControlExchange_TryRequest(&request) == JM_OK);
        CHECK(ControlExchange_TryBeginRequest(&request) == JM_OK);
    }
    if (delay_count == exit_after_delays) longjmp(escape, 2);
    now_us += 10000U;
    return osOK;
}

static jm_status_t observed_abort(jm_status_t reason, uint32_t epoch, motor_faults_t faults)
{
    record(EVENT_ABORT);
    CHECK(!adc_running && !timebase_running && !watchdog_running && !safety.armed);
    CHECK(safety.latched_stop && reason != JM_OK);
    ++abort_count;
    return ControlExchange_AbortRequestAfterQuiesce(reason, epoch, faults);
}

static void reset_test(void)
{
    ControlExchange_Init();
    waiting_result = false;
    confirmed_mode = MOTOR_MODE_DISABLED;
    event_count = critical_depth = 0U;
    abort_count = resync_count = adc_init_count = delay_count = exit_after_delays = 0U;
    adc_running = timebase_running = watchdog_running = expect_fatal = loop_exit_armed = false;
    inject_request_before_final_recovery = false;
    adc_start_result = adc_stop_result = adc_init_result = JM_OK;
    pwm_start_result = pwm_stop_result = watchdog_start_result = JM_OK;
    now_us = 1000U;
    safety = (bsp_pwm_safety_state_t){.latched_stop = true, .stop_epoch = 10U};
}

static void expect_events(const event_t *expected, size_t count)
{
    CHECK(event_count == count);
    for (size_t i = 0U; i < count; ++i) CHECK(events[i] == expected[i]);
}

static void test_start_order_and_rollback(void)
{
    reset_test();
    CHECK(start_sampling() == JM_OK);
    const event_t success[] = {EVENT_ADC_START, EVENT_WATCHDOG_START, EVENT_PWM_START};
    expect_events(success, sizeof(success) / sizeof(success[0]));
    CHECK(adc_running && timebase_running && watchdog_running && !safety.armed);

    reset_test();
    adc_start_result = JM_IO_ERROR;
    CHECK(start_sampling() == JM_IO_ERROR && event_count == 1U && events[0] == EVENT_ADC_START);
    CHECK(!adc_running && !timebase_running && !watchdog_running);

    reset_test();
    watchdog_start_result = JM_IO_ERROR;
    CHECK(start_sampling() == JM_IO_ERROR);
    const event_t watchdog_failure[] = {EVENT_ADC_START, EVENT_WATCHDOG_START,
        EVENT_WATCHDOG_STOP, EVENT_PWM_STOP, EVENT_ADC_STOP};
    expect_events(watchdog_failure, sizeof(watchdog_failure) / sizeof(watchdog_failure[0]));
    CHECK(!adc_running && !timebase_running && !watchdog_running);

    reset_test();
    pwm_start_result = JM_IO_ERROR;
    CHECK(start_sampling() == JM_IO_ERROR);
    const event_t pwm_failure[] = {EVENT_ADC_START, EVENT_WATCHDOG_START, EVENT_PWM_START,
        EVENT_WATCHDOG_STOP, EVENT_PWM_STOP, EVENT_ADC_STOP};
    expect_events(pwm_failure, sizeof(pwm_failure) / sizeof(pwm_failure[0]));
    CHECK(!adc_running && !timebase_running && !watchdog_running);
}

static void prepare_request(unsigned phase)
{
    control_request_t request = {.request_id = 42U, .kind = CONTROL_REQUEST_CALIBRATE_CURRENT};
    CHECK(ControlExchange_TryRequest(&request) == JM_OK);
    if (phase > 0U) CHECK(ControlExchange_TryBeginRequest(&request) == JM_OK);
    if (phase > 1U) {
        const control_request_result_t completed = {.request_id = 42U, .result = JM_OK,
            .state = MOTOR_STATE_READY, .stop_epoch = 8U};
        CHECK(ControlExchange_CompleteRequest(&completed) == JM_OK);
    }
}

static void test_quiesce_ownership(void)
{
    for (unsigned phase = 0U; phase < 3U; ++phase) {
        reset_test();
        prepare_request(phase);
        adc_running = timebase_running = watchdog_running = safety.armed = true;
        quiesce_sampling();
        const event_t expected[] = {EVENT_STOP, EVENT_WATCHDOG_STOP, EVENT_PWM_STOP,
            EVENT_ADC_STOP, EVENT_ABORT, EVENT_RESYNC};
        expect_events(expected, sizeof(expected) / sizeof(expected[0]));
        CHECK(abort_count == 1U && resync_count == 1U && !safety.armed);
        control_request_result_t result;
        CHECK(ControlExchange_TryTakeResult(&result) == JM_OK && result.request_id == 42U);
        if (phase < 2U) {
            CHECK(result.result == JM_FAULT && result.state == MOTOR_STATE_FAULT);
            CHECK(result.stop_epoch == 11U && (result.faults & MOTOR_FAULT_ADC_FRAME) != 0U);
        } else {
            CHECK(result.result == JM_OK && result.state == MOTOR_STATE_READY && result.stop_epoch == 8U);
        }
    }
}

static void test_failed_quiesce_is_fatal(void)
{
    for (volatile unsigned failing_adc = 0U; failing_adc < 2U; ++failing_adc) {
        reset_test();
        prepare_request(1U);
        adc_running = timebase_running = watchdog_running = safety.armed = true;
        if (failing_adc) adc_stop_result = JM_IO_ERROR;
        else pwm_stop_result = JM_BUSY;
        expect_fatal = true;
        if (setjmp(escape) == 0) {
            quiesce_sampling();
            CHECK(false);
        }
        CHECK(!safety.armed && safety.latched_stop && abort_count == 0U && resync_count == 0U);
        CHECK(events[event_count - 1U] == EVENT_FATAL);
        control_request_result_t result;
        CHECK(ControlExchange_TryTakeResult(&result) == JM_EMPTY);
        control_request_t another = {.request_id = 99U};
        CHECK(ControlExchange_TryRequest(&another) == JM_BUSY);
    }
}

static void test_recovery_failure(void)
{
    reset_test();
    prepare_request(1U);
    adc_running = timebase_running = watchdog_running = safety.armed = true;
    adc_init_result = JM_IO_ERROR;
    CHECK(recover_sampling() == JM_IO_ERROR);
    CHECK(!safety.armed && !adc_running && !timebase_running && !watchdog_running);
    CHECK(event_count == 7U && events[6] == EVENT_ADC_INIT && adc_init_count == 1U);
    control_request_result_t result;
    CHECK(ControlExchange_TryTakeResult(&result) == JM_OK && result.result == JM_FAULT);

    reset_test();
    adc_running = timebase_running = watchdog_running = safety.armed = true;
    pwm_start_result = JM_IO_ERROR;
    CHECK(recover_sampling() == JM_IO_ERROR);
    CHECK(!safety.armed && !adc_running && !timebase_running && !watchdog_running);
    CHECK(safety.latched_stop && (safety.faults & MOTOR_FAULT_ADC_FRAME) != 0U);
}

static void test_recovery_limit_quiesces(void)
{
    reset_test();
    prepare_request(1U);
    loop_exit_armed = true;
    inject_request_before_final_recovery = true;
    exit_after_delays = 5U;
    const int jump = setjmp(escape);
    if (jump == 0) TaskSupervisor_Run(NULL);
    CHECK(jump == 2);
    /* 首次初始化加三次恢复；第四次超时只停止并结束请求，不再重新启动采样。 */
    CHECK(adc_init_count == 4U && abort_count == 4U && resync_count == 4U);
    CHECK(!safety.armed && !adc_running && !timebase_running && !watchdog_running);
    control_request_result_t result;
    CHECK(ControlExchange_TryTakeResult(&result) == JM_OK && result.result == JM_FAULT);
    CHECK(result.request_id == 55U && result.stop_epoch == safety.stop_epoch);
}

int main(void)
{
    test_start_order_and_rollback();
    test_quiesce_ownership();
    test_failed_quiesce_is_fatal();
    test_recovery_failure();
    test_recovery_limit_quiesces();
    CHECK(critical_depth == 0U);
    puts("supervisor startup/quiesce/recovery tests passed");
    return 0;
}

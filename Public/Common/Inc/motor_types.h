#ifndef MOTOR_TYPES_H
#define MOTOR_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "jm_status.h"

/* 以下结构定义内存中的数据契约，不代表通信报文布局。采用国际单位制，
 * 未明确标注为电角度的角度均为机械角度。uint32_t 时间表示单调微秒计数，
 * 按模 2^32 回绕；时间比较的跨度必须小于 2^31 微秒。详见 docs/concurrency.md。 */
#define MOTOR_PHASE_A_MASK UINT8_C(1)
#define MOTOR_PHASE_B_MASK UINT8_C(2)
#define MOTOR_PHASE_C_MASK UINT8_C(4)
#define MOTOR_PHASE_ALL_MASK UINT8_C(7)

typedef struct { float a, b, c; } phase_abc_t;
typedef struct { uint32_t sequence, time_us; } sample_stamp_t;

/* 位置 = turns * 2*pi + angle_rad，其中 angle_rad 的范围为 [0, 2*pi)。
 * 未进行外部回零时，复位后无法保留相对多圈位置跟踪结果。 */
typedef struct { int32_t turns; float angle_rad; } motor_position_t;

typedef struct {
    sample_stamp_t stamp;       /* 时间戳为事务开始时刻，不是传感器内部锁存时刻。 */
    float mechanical_angle_rad; /* 机械角度范围：[0, 2*pi)。 */
    uint32_t acquisition_us;
    bool valid;
} encoder_sample_t;

typedef struct {
    sample_stamp_t stamp;
    phase_abc_t amperes;
    uint8_t valid_mask;
    uint8_t reconstructed_mask; /* 初版三电阻采样实现不进行重构，此值为零。 */
    bool calibrated;
} current_sample_t;

typedef enum {
    VOLTAGE_UNAVAILABLE = 0,
    VOLTAGE_CONFIGURED_NOMINAL,
    VOLTAGE_MEASURED
} voltage_source_t;

typedef struct {
    float volts;
    voltage_source_t source;
    uint32_t updated_us; /* 仅对实测电压值有意义。 */
    bool valid;
} bus_voltage_t;

typedef enum {
    MOTOR_MODE_DISABLED = 0,
    MOTOR_MODE_CURRENT,
    MOTOR_MODE_VELOCITY,
    MOTOR_MODE_POSITION
} motor_mode_t;

typedef enum {
    MOTOR_STATE_INIT = 0,
    MOTOR_STATE_UNCALIBRATED,
    MOTOR_STATE_CALIBRATING,
    MOTOR_STATE_READY,
    MOTOR_STATE_ARMING,
    MOTOR_STATE_RUNNING,
    MOTOR_STATE_FAULT
} motor_state_t;

typedef uint32_t motor_faults_t;
#define MOTOR_FAULT_NONE          UINT32_C(0)
#define MOTOR_FAULT_ADC_FRAME     (UINT32_C(1) << 0)
#define MOTOR_FAULT_CURRENT       (UINT32_C(1) << 1)
#define MOTOR_FAULT_ENCODER       (UINT32_C(1) << 2)
#define MOTOR_FAULT_DEADLINE      (UINT32_C(1) << 3)
#define MOTOR_FAULT_COMM_TIMEOUT  (UINT32_C(1) << 4)
#define MOTOR_FAULT_DRIVER        (UINT32_C(1) << 5)
#define MOTOR_FAULT_NUMERIC       (UINT32_C(1) << 6)
#define MOTOR_FAULT_CONFIGURATION (UINT32_C(1) << 7)

/* 最新目标值命令，不会使能电机或改变当前运行模式。
 * mode 必须与已确认的模式一致。命令序号在协议校验后由本地分配，
 * 不假设它与主机报文编号相同。 */
typedef struct {
    uint32_t sequence;
    uint32_t received_us; /* 已通过校验命令的原始接收时刻，作为超时计算起点。 */
    uint32_t published_us;
    uint32_t expected_stop_epoch;
    motor_mode_t mode;
    float id_a;
    float iq_a;
    float velocity_rad_s;
    motor_position_t position;
    float feedforward_iq_a;
} motor_setpoint_t;

typedef enum {
    CONTROL_REQUEST_CALIBRATE_CURRENT = 0,
    CONTROL_REQUEST_SET_MODE,
    CONTROL_REQUEST_ARM,
    CONTROL_REQUEST_DISARM,
    CONTROL_REQUEST_CLEAR_FAULT
} control_request_kind_t;

typedef struct {
    uint32_t request_id;
    uint32_t expected_stop_epoch;
    uint32_t expires_us;
    control_request_kind_t kind;
    motor_mode_t requested_mode;
} control_request_t;

typedef struct {
    uint32_t request_id;
    jm_status_t result; /* 应用层最终执行结果，不仅表示已收到请求。 */
    motor_state_t state;
    motor_faults_t faults;
    uint32_t stop_epoch;
} control_request_result_t;

typedef struct {
    sample_stamp_t stamp;
    current_sample_t current;
    encoder_sample_t encoder;
    bus_voltage_t bus;
    float dt_s;
} motor_control_input_t;

typedef struct {
    phase_abc_t duty; /* 高侧导通时间的归一化比例 [0,1]，还需满足板级限制。 */
    float electrical_angle_rad;
    float id_a, iq_a;
    float vd_v, vq_v;
    float id_target_a, iq_target_a;
    motor_position_t position;
    float velocity_rad_s;
    motor_faults_t faults;
    bool valid;
} motor_control_output_t;

/* 降频发布的状态快照；任务不得直接读取算法正在更新的内部状态。 */
typedef struct {
    sample_stamp_t stamp;
    motor_state_t state;
    motor_mode_t mode;
    motor_faults_t faults;
    uint32_t stop_epoch;
    uint32_t applied_setpoint_sequence;
    phase_abc_t current_a;
    phase_abc_t duty;
    motor_position_t position;
    float velocity_rad_s;
    float id_a, iq_a;
    float id_target_a, iq_target_a;
    bus_voltage_t bus;
    uint32_t encoder_age_us;
    uint32_t fast_loop_elapsed_us;
    uint32_t adc_rejected_frames;
    uint32_t deadline_misses;
} motor_snapshot_t;

#endif

#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include <stdbool.h>
#include <stdint.h>

/* 快速控制环运行期间配置保持不变。此处的任何默认值均不代表允许电机通电。
 * 详见 docs/architecture.md。 */
typedef struct {
    uint8_t pole_pairs;
    float phase_resistance_ohm;
    float phase_inductance_h;
    float flux_linkage_wb;
    float nominal_bus_voltage_v;
    int8_t encoder_direction; /* 编码器方向，取 +1 或 -1。 */
    float electrical_zero_rad;
    bool electrical_zero_valid;
} motor_parameters_t;

/* 连续时间 PID 参数约定：integral += ki * error * dt_s。
 * kd 与按时间归一化的导数相乘，具体微分策略由 PID 实现明确规定。
 * 各限幅值采用对应控制器的物理单位。 */
typedef struct {
    float kp, ki, kd;
    float integral_min, integral_max;
    float output_min, output_max;
} pid_parameters_t;

typedef struct {
    float max_phase_current_a;
    float max_iq_a;
    float max_velocity_rad_s;
    float max_acceleration_rad_s2;
    uint32_t encoder_max_age_us;
    uint32_t command_timeout_us;
    uint32_t host_timeout_us;
} motor_limits_t;

typedef struct {
    uint32_t fast_loop_hz;
    uint16_t velocity_divider;
    uint16_t position_divider;
    uint16_t telemetry_divider;
    uint16_t arming_max_cycles; /* 使能后等待有效运行采样的最大过渡周期数。 */
    float duty_min, duty_max; /* 必须与 BSP 已验证的采样窗口限制一致。 */
    motor_parameters_t motor;
    motor_limits_t limits;
    pid_parameters_t id_pid, iq_pid, velocity_pid, position_pid;
} motor_control_config_t;

#endif

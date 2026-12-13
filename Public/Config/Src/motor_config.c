#include "app_config.h"

/* 电流 PI 初值按 R=2.55Ω、L=0.9mH、目标带宽500rad/s推算。
 * 速度/位置参数仅供低电流调试，需实测整定；零偏无效时拒绝 ARM。 */
const motor_control_config_t g_motor_config = {
    .fast_loop_hz = 20000U,
    .velocity_divider = 20U,
    .position_divider = 100U,
    .telemetry_divider = 20U,
    .arming_max_cycles = 4U,
    .duty_min = 0.15f,
    .duty_max = 0.85f,
    .motor = {
        .pole_pairs = 7U,
        .phase_resistance_ohm = 2.55f,
        .phase_inductance_h = 0.0009f,
        .flux_linkage_wb = 0.0035f,
        .nominal_bus_voltage_v = 12.0f,
        .encoder_direction = 1,
        .electrical_zero_rad = 0.0f,
        .electrical_zero_valid = false
    },
    .limits = {
        .max_phase_current_a = 0.5f,
        .max_iq_a = 0.3f,
        .max_velocity_rad_s = 30.0f,
        .max_acceleration_rad_s2 = 20.0f,
        .encoder_max_age_us = 3000U,
        .command_timeout_us = 100000U,
        .host_timeout_us = 300000U
    },
    .id_pid = {0.45f, 1275.0f, 0.0f, -6.0f, 6.0f, -6.0f, 6.0f},
    .iq_pid = {0.45f, 1275.0f, 0.0f, -6.0f, 6.0f, -6.0f, 6.0f},
    .velocity_pid = {0.02f, 0.10f, 0.0f, -0.3f, 0.3f, -0.3f, 0.3f},
    .position_pid = {3.0f, 0.0f, 0.0f, -30.0f, 30.0f, -30.0f, 30.0f}
};

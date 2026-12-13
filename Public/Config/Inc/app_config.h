#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>
#include "motor_config.h"

/* 这些值是初版调试配置；电角度零偏确认后才可申请使能。 */
#ifndef APP_CAN_NODE_ID
#define APP_CAN_NODE_ID              1U
#endif
#define APP_CAN_BITRATE              500000U
#define APP_ENCODER_ADDRESS          0x06U
#define APP_ENCODER_TIMEOUT_US       2500U
#define APP_CONTROL_WATCHDOG_US      100U
#define APP_SNAPSHOT_PERIOD_US       1000U
#define APP_TELEMETRY_PERIOD_US      100000U
#define APP_COMM_WAIT_MS             1U
#define APP_COMMAND_QUEUE_CAPACITY   32U
#define APP_REPLY_QUEUE_CAPACITY     16U
#define APP_CURRENT_OFFSET_SAMPLES  1024U

/* 单独保留原始采样转换与物理电流方向，必须在实板调试时核对。 */
#define APP_CURRENT_SIGN_A  1
#define APP_CURRENT_SIGN_B  1
#define APP_CURRENT_SIGN_C  1

extern const motor_control_config_t g_motor_config;

#endif

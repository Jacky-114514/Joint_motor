#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* 本文件仅供 BSP 后端使用。完成门极极性、死区、采样窗口及限流实测后，
 * 才能通过构建宏或修改此处将输出验收标志设为 1。默认固件只采样和通信。 */
#ifndef BSP_MOTOR_OUTPUT_VERIFIED
#define BSP_MOTOR_OUTPUT_VERIFIED 0
#endif

#define BSP_BOARD_TIM_CLOCK_HZ       170000000UL
#define BSP_BOARD_PWM_HZ             20000UL
#define BSP_BOARD_PWM_ARR            4250UL
#define BSP_BOARD_ADC_TRIGGER        4200UL
#define BSP_BOARD_TIMER_TICKS_US     170UL
#define BSP_BOARD_PWM_PERIOD_US      50UL
#define BSP_BOARD_ADC_REFERENCE_V    3.3f
#define BSP_BOARD_ADC_CLOCK_HZ       42500000UL
/* 24.5 个采样周期及异步触发同步余量按 1us 保守覆盖。 */
#define BSP_BOARD_ADC_APERTURE_TICKS 170UL
#define BSP_BOARD_ADC_MAX_LATENCY_US 6UL
#define BSP_BOARD_COMMIT_GUARD_US    2UL

#endif

#ifndef BSP_CRC_H
#define BSP_CRC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "jm_status.h"

typedef struct {
    uint8_t width;      /* 8、16 或 32；其他位宽返回 JM_UNSUPPORTED */
    uint32_t polynomial; /* 按最高位优先的正常形式表示，省略最高次项 x^width */
    uint32_t initial;
    bool reflect_input;
    bool reflect_output;
    uint32_t xor_output;
} bsp_crc_spec_t;

/* 由 CommTask 管理该外设，中断或控制代码不得并发修改硬件配置。
 * 允许使用软件实现。 */
jm_status_t BSP_CRC_Init(void);
/* 严格的字节流计算约定：用 initial 初始化 width 位的最高位优先寄存器；
 * 若 reflect_input 为真，先将每个输入字节逐位反转，再按最高位优先的顺序，
 * 使用 polynomial 处理该字节的 8 位。若 reflect_output 为真，将最终 width 位
 * 寄存器逐位反转，再与 xor_output 异或，并仅保留 width 位。
 * 不进行隐式填充、字节交换或末尾补零，两次调用之间不保留计算状态。
 * polynomial、initial 和 xor_output 均须符合 width 位范围，polynomial 不得为零。
 * 结果在线上的字节顺序完全由 Protocol 决定。
 * 仅当 length==0 时 data 可以为空；result 必须非空。
 * 硬件不支持所需设置时，返回 JM_UNSUPPORTED 或使用等价软件实现，
 * 不得替换为 MCU 默认 CRC。以约定的测试向量作为移植验收依据。
 * 仅允许在任务上下文调用，不得隐式等待资源。 */
jm_status_t BSP_CRC_Calculate(const bsp_crc_spec_t *spec,
                             const uint8_t *data, size_t length,
                             uint32_t *result);

#endif

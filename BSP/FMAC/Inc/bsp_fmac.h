#ifndef BSP_FMAC_H
#define BSP_FMAC_H

#include <stddef.h>
#include <stdint.h>
#include "jm_status.h"

#define BSP_FMAC_FIR_MAX_TAPS 64U

/* 可选的单实例 Q15 FIR，只有显式选择后才启用。
 * Init 复制系数并清空历史状态，只能在快速控制环停止时调用。
 * 系数 b[0] 乘最新输入，b[k] 乘第 n-k 个输入。
 * coefficients 必须非空，tap_count 范围为 [1, BSP_FMAC_FIR_MAX_TAPS]。
 * 有符号输入和系数采用 Q1.15，乘积包含 30 位小数；
 * sum(b[k] * x[n-k]) 使用至少有符号 64 位累加器，仍保留 30 位小数，
 * 中间过程不作饱和处理。累加结果除以 32768，按最近值舍入，恰处中点时远离零舍入，
 * 然后饱和到 int16_t 的范围 [-32768,32767]，不得附加隐含的增益移位。
 * 硬件实现若不能满足上述算术定义，必须在初始化时返回 JM_UNSUPPORTED，
 * 以便选择软件实现。硬件或软件后端的选择须在创建滤波状态和启动控制前完成；
 * 运行期间不得在历史状态未同步的滤波器之间切换。 */
jm_status_t BSP_FMAC_FirQ15_Init(const int16_t *coefficients, size_t tap_count);
/* 仅由启动流程或管理任务在快速控制环停止时调用，用于清空历史状态。 */
jm_status_t BSP_FMAC_FirQ15_Reset(void);
/* Init 后由快速控制入口独占，同步执行、执行时间有界，不调用 RTOS。
 * 成功时推进一次历史状态并返回一个输出。运行时硬件错误会使实例失效，
 * 直到复位或重新初始化；不能假定状态未变而直接重试。
 * 禁止隐式循环等待 DMA。 */
jm_status_t BSP_FMAC_FirQ15_Process(int16_t sample, int16_t *output);

#endif

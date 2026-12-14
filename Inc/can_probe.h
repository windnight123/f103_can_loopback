/**
  ******************************************************************************
  * @file    can_probe.h
  * @brief   CAN 接收路径的时间探测（DWT 周期计数），用于评估 FIFO 突发容错。
  ******************************************************************************
  * 为什么需要它：
  *   平均帧率无法反映"毫秒级突发"。bxCAN 的 RX FIFO0 只有 **3 级深度**，
  *   若主循环某次被拖住几十毫秒，而这段时间总线持续来帧，第 4 帧就会覆盖丢失
  *   （bxCAN 在 FIFO 满后新帧被丢弃，OVR 置位）。
  *   "平均 99.5 帧/秒、drop=0"完全可能与"偶发 40ms 不响应、瞬间丢 2 帧"共存——
  *   只要丢失发生在两个采样点之间就被平均值稀释掉了。
  *
  * 因此这里直接测三个量（全部用 DWT->CYCCNT，精度 = 1/72MHz ≈ 13.9ns）：
  *
  *   probe_isr_gap_max_cycles   —— 相邻两次 RX 中断之间的**最大**间隔
  *   probe_isr_cost_max_cycles  —— 单次 RX 中断处理的**最大**耗时
  *   probe_fifo_peak            —— 进入中断时 FIFO 里积压的帧数峰值（0..3）
  *   probe_mainloop_gap_max     —— 主循环两次"排空接收队列"之间的最大间隔
  *
  * 判据：若 probe_isr_gap_max 接近 1/帧率，说明 FIFO 没有突发余量。
  *       3 级 FIFO 能容忍的突发时长 ≈ 3 × 帧时间（500kbps/8字节 ≈ 3×222µs ≈ 0.67ms）。
  ******************************************************************************
  */

#ifndef __CAN_PROBE_H
#define __CAN_PROBE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "main.h"   /* DWT / CAN 寄存器定义 */

/* ---- DWT 周期计数 ---- */

/** @brief 使能 DWT CYCCNT（Cortex-M3 需先解锁 DEMCR.TRCENA）。 */
void can_probe_init(void);

/** @brief 读当前周期计数（未初始化时返回 0）。 */
static inline uint32_t can_probe_cycles(void)
{
  return DWT->CYCCNT;
}

/** @brief 两个周期计数之差（无符号回绕安全）。 */
static inline uint32_t can_probe_elapsed(uint32_t t0, uint32_t t1)
{
  return t1 - t0;
}

/* ---- 探测结果（全部由中断/主循环写，可被调试器或串口读取）---- */

extern volatile uint32_t probe_isr_count;              /**< RX 中断进入次数 */
extern volatile uint32_t probe_isr_gap_max_cycles;     /**< 相邻中断最大间隔（周期数） */
extern volatile uint32_t probe_isr_gap_last_cycles;    /**< 上一次间隔 */
extern volatile uint32_t probe_isr_cost_max_cycles;    /**< 单次中断最大耗时 */
extern volatile uint32_t probe_fifo_peak;              /**< 中断入口时 FIFO 积压峰值 0..3 */
extern volatile uint32_t probe_fifo_overrun;           /**< RF0R.FOVR0 观测到的溢出次数 */
extern volatile uint32_t probe_mainloop_gap_max_cycles;/**< 主循环排空操作最大间隔 */
extern volatile uint32_t probe_isr_entry_last;         /**< 上次中断入口时刻 */

/** @brief 清零探针统计（每轮测试前调用，避免上一轮的峰值污染本轮）。
  * @note  不动 DWT 本身，只清计数器；同时把 isr_entry_last 对齐到当前，
  *        这样下一帧的 gap 是真实间隔而不是"距上次清零"。 */
void can_probe_reset(void);

/** @brief 把周期数换算成微秒（假设 72MHz）。 */
static inline uint32_t can_probe_to_us(uint32_t cycles)
{
  return cycles / 72U;
}

/* ---- ISR / 主循环插桩宏（can_app.c 与 main.c 都要用，故放头文件）----
 * 故意用宏而非函数：避免函数调用开销污染"中断耗时"的测量本身。 */

/* 中断入口：记录到达间隔 + FIFO 积压峰值 + 溢出标志 */
#define CAN_PROBE_ISR_ENTER(can_inst)                                        \
  do {                                                                       \
    const uint32_t _t   = DWT->CYCCNT;                                       \
    const uint32_t _gap = _t - probe_isr_entry_last;                         \
    probe_isr_entry_last      = _t;                                          \
    probe_isr_gap_last_cycles = _gap;                                        \
    /* 第一次中断要跳过：init 到首次中断之间可能隔了很久（比如等待对端上线），   \
     * 那个巨大的 gap 会被 max 永久记住，污染整个测量。                        */                                                         \
    if (probe_isr_count != 0U) {                                             \
      if (_gap > probe_isr_gap_max_cycles) { probe_isr_gap_max_cycles = _gap; } \
    }                                                                        \
    probe_isr_count++;                                                       \
    {                                                                        \
      /* RF0R.FMP0[1:0] = 当前 FIFO0 待读帧数(0..3)；读到 3 说明已顶格 */      \
      const uint32_t _fmp = ((can_inst)->RF0R) & CAN_RF0R_FMP0;              \
      if (_fmp > probe_fifo_peak) { probe_fifo_peak = _fmp; }                \
      if (((can_inst)->RF0R & CAN_RF0R_FOVR0) != 0U) {                       \
        probe_fifo_overrun++;                                                \
        (can_inst)->RF0R = CAN_RF0R_FOVR0;   /* 写 1 清除 */                  \
      }                                                                      \
    }                                                                        \
  } while (0)

/* 中断出口：记录本次处理耗时 */
#define CAN_PROBE_ISR_EXIT()                                                 \
  do {                                                                       \
    const uint32_t _cost = DWT->CYCCNT - probe_isr_entry_last;               \
    if (_cost > probe_isr_cost_max_cycles) {                                 \
      probe_isr_cost_max_cycles = _cost;                                     \
    }                                                                        \
  } while (0)

/* 主循环：记录两次"排空接收队列"之间的最大间隔 */
#define CAN_PROBE_MAINLOOP_MARK(var_last)                                    \
  do {                                                                       \
    const uint32_t _t   = DWT->CYCCNT;                                       \
    const uint32_t _gap = _t - (var_last);                                   \
    if (_gap > probe_mainloop_gap_max_cycles) {                              \
      probe_mainloop_gap_max_cycles = _gap;                                  \
    }                                                                        \
    (var_last) = _t;                                                         \
  } while (0)

#ifdef __cplusplus
}
#endif

#endif /* __CAN_PROBE_H */

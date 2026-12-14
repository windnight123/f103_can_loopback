/**
  ******************************************************************************
  * @file    can_probe.c
  * @brief   CAN 接收路径时间探测实现（DWT 周期计数）。
  ******************************************************************************
  * 设计原则（与 embedded-firmware-dev 的 ISR 纪律一致）：
  *   **中断里只做最小量的整数运算和赋值**，不调用任何 HAL 函数、不做 memcpy、
  *   不读 Flash 常量表。探测本身不能成为新的负载。
  *
  *   因此：
  *     - 所有统计都在中断里用"读计数器 + 比较 + 赋值"完成；
  *     - FIFO 积压用**进入中断时读一次 RF0R**得到，不再在循环里反复读；
  *     - 周期换算成微秒留给主循环（can_probe_to_us），中断里只存原始周期数。
  ******************************************************************************
  */

#include "can_probe.h"
#include "main.h"

/* ---- 探测结果 ---- */
volatile uint32_t probe_isr_count;
volatile uint32_t probe_isr_gap_max_cycles;
volatile uint32_t probe_isr_gap_last_cycles;
volatile uint32_t probe_isr_cost_max_cycles;
volatile uint32_t probe_fifo_peak;
volatile uint32_t probe_fifo_overrun;
volatile uint32_t probe_mainloop_gap_max_cycles;
volatile uint32_t probe_isr_entry_last;

void can_probe_init(void)
{
  /* Cortex-M3：必须先置 DEMCR.TRCENA，CYCCNT 才会走。
   * 这在 FreeRTOS 的 DWT 用法里也是同一套前置条件。 */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

  probe_isr_count             = 0U;
  probe_isr_gap_max_cycles    = 0U;
  probe_isr_gap_last_cycles   = 0U;
  probe_isr_cost_max_cycles   = 0U;
  probe_fifo_peak             = 0U;
  probe_fifo_overrun          = 0U;
  probe_mainloop_gap_max_cycles = 0U;
  probe_isr_entry_last        = DWT->CYCCNT;
}

void can_probe_reset(void)
{
  probe_isr_count               = 0U;
  probe_isr_gap_max_cycles      = 0U;
  probe_isr_gap_last_cycles     = 0U;
  probe_isr_cost_max_cycles     = 0U;
  probe_fifo_peak               = 0U;
  probe_fifo_overrun            = 0U;
  probe_mainloop_gap_max_cycles = 0U;
  /* 关键：把"上次中断时刻"对齐到当前，否则下一帧算出的 gap 是
   * "距上次清零过了多久"，会被当成本轮峰值污染。 */
  probe_isr_entry_last          = DWT->CYCCNT;
}
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can_app.h"
#include "can_probe.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
/** 日志 DMA 双缓冲与状态。s_log_buf[0]/[1] 交替，DMA 发 A 时写 B。
 *  ⚠ 每块要 >= s_log_line 的大小。stat 行加超时字段后已达 253 字节，
 *    256 会刚好截断（实测行尾 `to_ms=2001` 后丢失），故放大到 384。 */
static uint8_t  s_log_buf[2][384];
static volatile uint8_t  s_log_inflight = 0xFFU; /* DMA 正在发送的缓冲索引；0xFF = 空闲 */
static volatile uint8_t  s_log_pending;    /* 1 = 另一块缓冲有待发数据 */
static volatile uint16_t s_log_other_len;  /* 待发数据长度 */
static volatile uint8_t  s_log_other_idx;  /* 待发数据所在缓冲索引 */
static volatile uint32_t s_log_dma_drop;   /* 因 DMA 忙而丢弃的日志条数 */

/** 串口日志行缓冲。
  * 必须容得下最长的一行：stat 行展开后约 209 字节，取 256 留余量。
  * 早期设为 128 导致 stat 行被截断在 `can_state=` 附近，且换行符一起丢失，
  * 相邻两行粘连 —— 排查时极易误判成"日志乱码"。 */
static char s_log_line[384];

/* 启动诊断：Error_Handler 里靠这两个量说明"死在哪一步"。
 * 不是 static —— 便于调试器 Watch 直接按名字看。 */
volatile uint8_t app_uart_ready;    /**< 1 = USART1 已初始化，可以打日志 */
volatile uint8_t app_error_stage;   /**< 失败阶段：1=时钟 2=CAN 3=UART 4=can_app_start */

/* ---------------------------------------------------------------------------
 * 调试观察用的全局量。
 *
 * 故意**不加 static**：Keil 调试器的 Watch 窗口可以直接按名字观察；加了
 * static 就得写 "main.c\s_xxx" 这种别扭的限定名，而且换个编译单元就看不见。
 *
 * 没有串口时，"程序是否在跑、CAN 是否真的收到了帧"就靠下面这几个值判断：
 *   程序卡死      -> g_can_loop_count 停止增长
 *   发送没发出    -> g_can_tx_seq 停止增长
 *   发出但收不回  -> g_can_tx_seq 涨、g_can_match_count 不涨
 *   收到但内容错  -> g_can_mismatch_count 增长
 * ------------------------------------------------------------------------- */
volatile uint32_t g_can_tx_seq;            /**< 已发送帧数，正常持续增长 */
volatile uint32_t g_can_match_count;       /**< 收到且内容匹配的帧数，正常应≈发送数 */
volatile uint32_t g_can_peer_count;        /**< 收到对端（ESP32）周期帧的累计数，真实总线上靠它判定链路通 */
volatile uint32_t g_can_peer_other_count;  /**< 收到对端非周期帧（突发压力测试等）的累计数，属合法流量 */
volatile uint32_t g_can_mismatch_count;    /**< 收到既不属于本机也不属于对端的异常帧数，正常恒为 0 */
volatile uint32_t g_can_loop_count;        /**< 主循环迭代次数，停止增长=程序卡死 */
volatile uint32_t g_can_last_rx_ms;        /**< 最近一次收到回环帧的时刻 */
volatile uint32_t g_can_last_mismatch_ms;  /**< 最近一次内容不匹配的时刻 */
volatile uint32_t g_can_last_error_ms;     /**< 最近一次 CAN 错误中断的时刻 */
volatile uint32_t g_can_tx_skipped;        /**< 因故障锁存而主动放弃的发送次数 */

static uint32_t s_last_tx_ms;              /**< 上次发送时刻 */
static uint32_t s_last_report_ms;          /**< 上次打印统计时刻 */
static uint32_t s_seen_error_events;       /**< 已处理过的错误中断数，用于发现"新增错误" */
static uint32_t s_rx_log_div;              /**< 接收日志抽样计数器（仅用于打印节流） */
static uint32_t s_log_rate_base;           /**< 上一次速率统计时的接收计数（自适应抽样用） */
static uint32_t s_probe_mainloop_last;     /**< 上次排空 RX 的 DWT 时刻（FIFO 压力探针） */
#if (CAN_APP_EXT_PROBE_ENABLE != 0)
static uint32_t s_last_ext_probe_ms;       /**< 上次发扩展帧探针的时刻（前置验证专用） */
#endif
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_CAN_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---- 临时压力发送分支（测试方案 A.1，阶段 2B 专用，默认关闭）---------------
 * 为什么需要：F103 没有"按微秒周期连发"的串口命令，而阶段 2B 要测
 *   F103→ESP32 方向的接收上限，必须有本机高速发送源。
 *
 * 为什么用 DWT->CYCCNT 而不是 HAL_GetTick：
 *   HAL_GetTick 分辨率 1ms，而压测周期是 250~1000μs，用毫秒计时会在
 *   低周期档直接把速率算错（333μs 会变成 1000μs 或 0μs）。
 *   DWT 在 can_probe_init() 里已使能 CYCCNTENA，直接读即可。
 *
 * 为什么不检查 can_app_send 返回值：
 *   4000 帧/秒远超 3 个发送邮箱的处理能力，fail 必然增长，这是预期。
 *   有效帧数看对端 ESP32 的 rx，F103 的 fail 不作判定依据。
 * ------------------------------------------------------------------------- */
#if (CAN_APP_STRESS_TX != 0)
static uint32_t s_stress_last_cyc;
static uint32_t s_stress_seq;

/**
  * @brief  压测发送：按 DWT 周期计数直接做阈值判断，不做 µs 换算。
  * @note   **为什么不在 µs 域里比较（这里踩过一个隐蔽 bug）**：
  *         第一版写的是 `s_stress_last_us += PERIOD_US` 然后在 µs 域比较。
  *         实测 1ms 档跑出 8200 帧/秒（应 1000），而主循环频率高达 474kHz。
  *         原因是 µs 换算 `CYCCNT / (SystemCoreClock/1000000)` 之后，
  *         一个主循环内 now_us 只前进 2~3 µs，而 `s_stress_last_us += 1000`
  *         把基准推到未来 1000µs —— 下一轮 now_us 仍小于基准，
  *         本应"等到够 1000µs"，却因为基准被 4× 容差逻辑拉回 now，
  *         变成每轮都发。
  *         直接比较**周期数**（PERIOD_US × 72）可以完全避开 µs 截断与回绕：
  *         阈值是常量、差值用无符号回绕减法，59.6 秒回绕一次也仍然正确。
  */
static void stress_tx_poll(void)
{
  /* 每个 µs 对应的 CPU 周期数（72MHz 下为 72） */
  const uint32_t cyc_per_us = SystemCoreClock / 1000000U;
  const uint32_t period_cyc = CAN_APP_STRESS_PERIOD_US * cyc_per_us;

  const uint32_t now_cyc = DWT->CYCCNT;

  if ((uint32_t)(now_cyc - s_stress_last_cyc) >= period_cyc)
  {
    uint8_t d[CAN_APP_MAX_DLC];
    uint32_t i;

    /* 严格按周期推进基准，保持长期平均周期精确；
       落后超过 4 个周期（说明主循环被别的工作拖住）才对当前时刻，
       放弃补发——与正式发送的取舍一致，避免"补发"把邮箱压垮。 */
    s_stress_last_cyc += period_cyc;
    if ((uint32_t)(now_cyc - s_stress_last_cyc) >= (period_cyc * 4U))
    {
      s_stress_last_cyc = now_cyc;
    }

    for (i = 0U; i < CAN_APP_MAX_DLC; i++) { d[i] = 0U; }
    d[0] = (uint8_t)(s_stress_seq & 0xFFU);
    d[1] = (uint8_t)((s_stress_seq >> 8) & 0xFFU);
    d[4] = 0xA5U; d[5] = 0x5AU; d[6] = 0xC3U; d[7] = 0x3CU;
    s_stress_seq++;

    /* 返回值刻意忽略：邮箱满导致的 fail 是压测的正常现象 */
    (void)can_app_send(CAN_APP_TX_STD_ID, d, CAN_APP_MAX_DLC);
  }
}
#endif

/**
  * @brief  通过 USART1 输出一行日志（阻塞发送，超时 200ms）。
  * @note   不用 printf 重定向：那样需要实现 _write/_sys_write，并在 Keil 里
  *         打开 microlib 或重定向 fputc，额外引入隐藏依赖。这里显式
  *         vsnprintf + HAL_UART_Transmit，链路是看得见的两步。
  *         阻塞发送期间可能丢掉最多 3 帧回环消息——正是 can_app 的软件队列
  *         存在的理由：中断先把帧搬走，串口慢不影响收帧统计。
  */
static void app_log(const char *fmt, ...)
{
  va_list args;
  int     len;

  va_start(args, fmt);
  len = vsnprintf(s_log_line, sizeof(s_log_line), fmt, args);
  va_end(args);

  if (len <= 0)
  {
    return;
  }

  /* 截断时不是简单丢弃，而是**确保行尾还有换行**：
    * 否则半行会与下一条日志粘成一行，串口输出无法按行解析
    * （曾经就因为 buffer 128 装不下 209 字节的 stat 行，`can_state=` 后面的
    *  内容全部丢失，且下一行直接接上来，看起来像乱码）。 */
  if (len > (int)(sizeof(s_log_line) - 1U))
  {
    len = (int)(sizeof(s_log_line) - 1U);
    s_log_line[len - 2] = '\r';
    s_log_line[len - 1] = '\n';
  }

  /* ---- 非阻塞发送（DMA 双缓冲）----
   *
   * 为什么必须改：实测 HAL_UART_Transmit 阻塞发送在 40 行/秒时，
   * 光串口就占掉主循环约 348ms/秒。高帧率下这会把主循环拖到 700ms 才转一圈，
   * 即便接收队列 128 深也会被填满 —— **丢帧是日志造成的，不是 CAN 收不动**。
   *
   * 双缓冲策略：
   *   s_log_buf[0]/[1] 交替。DMA 正在发 A 时，新日志写 B 并置 pending；
   *   若 B 也在发（DMA 跟不上），**丢弃这条新日志**并计入 logdrop。
   *   宁可丢日志，也不阻塞主循环：日志是观测手段，不能反过来干扰被测系统。
   *   丢弃量从 stat 行的 logdrop 字段可见，不会静默。 */
  /* ---- 简化且无竞态的实现 ----
   * 关键：只用"一块正在发送的缓冲 + 一块暂存缓冲"，并在写入前确认目标缓冲
   * 不是 DMA 正在读的那块。
   *
   * 之前用 idx ^ 1 推算"另一块"，但在 TxCplt 回调切换 idx 后两块身份会变，
   * 导致 stat 行被后续 [rx] 行覆盖（实测 4000 帧/秒时 stat 行被从中间截断：
   * `[stat] tx=3800 ... rx=110063 match=0 pe[rx] seq=0 ...`）。
   *
   * 现在的规则：
   *   s_log_inflight = DMA 正在发送的缓冲索引（-1 表示空闲）
   *   写新日志时选一个 != s_log_inflight 的缓冲；若两块都不可用则丢弃。
   *   stat 行不允许丢：必要时忙等 inflight 清空。 */
  {
    const uint8_t is_stat = (uint8_t)((len >= 6) && (memcmp(s_log_line, "[stat]", 6) == 0));
    /* 修正：0xFF 表示空闲，0xFF^1=0xFE 会越界写坏内存（实测导致串口全无输出） */
    uint8_t target = (s_log_inflight == 0xFFU) ? 0U : (uint8_t)(s_log_inflight ^ 1U);

    if (s_log_pending != 0U)
    {
      /* 另一块已有待发数据，且正占用 target */
      if (is_stat != 0U)
      {
        uint32_t guard = 0U;
        while ((s_log_pending != 0U) && (guard < 400000U)) { guard++; }
      }
      if (s_log_pending != 0U)
      {
        s_log_dma_drop++;
      }
      else
      {
        target = (s_log_inflight == 0xFFU) ? 0U : (uint8_t)(s_log_inflight ^ 1U);
        (void)memcpy(s_log_buf[target], s_log_line, (size_t)len);
        s_log_pending   = 1U;
        s_log_other_len = (uint16_t)len;
        s_log_other_idx = target;
      }
    }
    else
    {
      (void)memcpy(s_log_buf[target], s_log_line, (size_t)len);
      if (s_log_inflight == 0xFFU)
      {
        /* 空闲：立即启动 */
        s_log_inflight = target;
        if (HAL_UART_Transmit_DMA(&huart1, s_log_buf[target], (uint16_t)len) != HAL_OK)
        {
          s_log_inflight = 0xFFU;
          s_log_dma_drop++;
        }
      }
      else
      {
        /* 有一块在发：这块留作 pending，由回调续发 */
        s_log_pending   = 1U;
        s_log_other_len = (uint16_t)len;
        s_log_other_idx = target;
      }
    }
  }
}

/**
  * @brief  打印一帧接收帧，带 seq/ok/peer 三个标记，与 ESP32 的 `[rx]` 同构。
  * @note   为什么要与 ESP32 同构：PC 端可视化工具（`can_lab_server.py`）是按
  *         KV 通用的方式解析的，`seq` 用于把 rx 与 tx 配成一对（收发对照与
  *         延迟面板），`ok` 区分"本机回声"与"内容错误"，`peer` 区分"对端心跳"。
  *         F103 原本只有 `id/ide/dlc/data/t`，缺这三个字段导致网页上 rx 无法
  *         与 tx 配对、且所有帧都被算成未分类。
  *
  *         字段语义（与 ESP32 保持一致）：
  *           seq  —— 该帧 data[0..1] 反解出的发送方序号。对端帧同样是它自己的
  *                   序号，网页据此与该节点的 tx 流配对。
  *           ok   —— 1 = 这一帧确实与本机最近发出的帧一致（回环自检成立时）；
  *                   真实总线下本机收不到自己的帧，故对端帧恒为 0，这是正确的。
  *           peer —— 1 = 判定为对端（ESP32）周期心跳；0 = 其他。
  *
  *         保留 F103 原有的 `ide=` 与 `t=`：ESP32 没有这两个，属 F103 超集，
  *         解析器按"有就取、没有就跳过"处理，不会影响兼容。
  */
static void app_dump_frame_rx(const can_app_frame_t *frame,
                              uint8_t is_expected, uint8_t is_peer,
                              uint8_t is_peer_other)
{
  /* seq 取自帧内 data[0..1]（小端）。DLC < 2 时没有可信序号，打 0。 */
  const uint32_t seq = (frame->dlc >= 2U)
                     ? (uint32_t)((uint16_t)frame->data[0] |
                                  ((uint16_t)frame->data[1] << 8))
                     : 0U;

  app_log("[rx] seq=%lu id=0x%03lX ide=%u dlc=%u data=%02X %02X %02X %02X %02X %02X %02X %02X ok=%u peer=%u other=%u t=%lums\r\n",
          (unsigned long)seq,
          (unsigned long)frame->id,
          (unsigned)frame->ide,
          (unsigned)frame->dlc,
          (unsigned)frame->data[0], (unsigned)frame->data[1],
          (unsigned)frame->data[2], (unsigned)frame->data[3],
          (unsigned)frame->data[4], (unsigned)frame->data[5],
          (unsigned)frame->data[6], (unsigned)frame->data[7],
          (unsigned)is_expected,
          /* peer / other 上报的是**最终分类结果**，不是各自判定函数的原始返回值。
             app_frame_is_peer_other() 的判据只是"ID=0x102 的标准数据帧"，它对
             心跳帧同样成立；若直接打印原始值，一个心跳帧会同时打出 peer=1 other=1，
             消费方无法据此判断它究竟归了哪一类。这里按主循环的 else-if 优先级
             归一：peer 优先，只有不是 peer 时才可能算 other。 */
          (unsigned)((is_peer != 0U) ? 1U : 0U),
          (unsigned)(((is_peer == 0U) && (is_peer_other != 0U)) ? 1U : 0U),
          (unsigned long)frame->tick_ms);
}

/**
  * @brief  判定收到的一帧是否就是本机刚发出去的那一帧（回环自检的判据）。
  * @note   只比对固定特征（帧类型 + 魔数字节），不比对序号：回环链路本身
  *         不保证"发出的第 N 帧就是收到的第 N 帧"，序号只用于展示连续性。
  */
static uint8_t app_frame_is_expected(const can_app_frame_t *frame)
{
  /* 为什么要连 data[0..1] 一起校验：
   * 早期只看 data[4..7] 的固定魔数，接入正常模式后发现总线上出现的噪声帧
   * 只要 ID 碰巧等于 0x123、DLC 碰巧 8，就会被误判成"匹配成功"，match 一路上涨。
   * 加上序号低 16 位一致性才算真正的"这就是我刚发的帧"。 */
  const uint16_t seq16 = (uint16_t)(g_can_tx_seq & 0xFFFFU);
  const uint16_t got   = (uint16_t)(frame->data[0] | ((uint16_t)frame->data[1] << 8));

  return (uint8_t)((frame->id      == CAN_APP_TX_STD_ID) &&
                   (frame->ide     == CAN_ID_STD)       &&
                   (frame->rtr     == CAN_RTR_DATA)     &&
                   (frame->dlc     == CAN_APP_MAX_DLC)  &&
                   (frame->data[4] == 0xA5U)            &&
                   (frame->data[5] == 0x5AU)            &&
                   (frame->data[6] == 0xC3U)            &&
                   (frame->data[7] == 0x3CU)            &&
                   (got <= seq16)                       &&  /* 不可能收到未来的序号 */
                   ((uint16_t)(seq16 - got) <= 8U));        /* 允许最多落后 8 帧 */
}

/**
  * @brief  判定这一帧是不是**对端节点**（ESP32）发来的。
  * @note   ⚠ 这是本工程在真实总线上唯一会成立的接收分支。
  *
  *         本机（F103）工作在自己的 ID 上，CAN 控制器不会把自己发的帧回送给
  *         接收 FIFO —— 也就是说**真实总线模式下 match 恒为 0 是正确的**，
  *         它只可能在"两个节点抢同一个 ID"或者回环自测时增长。
  *
  *         因此把"收到对端帧"单独计一类，才不会让 mismatch 被对端帧顶满、
  *         看起来像链路坏了。判定只认 ID + 固定特征字节，不比对序号
  *         （对端的序号是本机看不到的另一个计数器）。
  */
static uint8_t app_frame_is_peer(const can_app_frame_t *frame)
{
  return (uint8_t)((frame->id      == CAN_APP_PEER_STD_ID) &&
                   (frame->ide     == CAN_ID_STD)          &&
                   (frame->rtr     == CAN_RTR_DATA)        &&
                   (frame->dlc     == CAN_APP_MAX_DLC)     &&
                   (frame->data[2] == 0xE4U)               &&  /* ESP32 固件特征字节 */
                   (frame->data[3] == 0x05U)               &&
                   (frame->data[4] == 0xA5U)               &&
                   (frame->data[5] == 0x5AU)               &&
                   (frame->data[6] == 0xC3U)               &&
                   (frame->data[7] == 0x3CU));
}

/**
  * @brief  判定这一帧是否来自对端、但**不是**它的周期心跳帧。
  * @note   典型的场景是对端在做突发压力测试：那一批帧的 ID 仍然是对端的
  *         （0x102），但内容是递增填充而不是固定特征，所以过不了
  *         app_frame_is_peer()。
  *
  *         这类帧既不是本机回声、也不是总线噪声，它是**合法的对端流量**。
  *         如果把它算进 mismatch，一次突发就会把"内容错误"计数顶满，
  *         看起来就像链路坏了 —— 实际上那正是压力测试该有的样子。
  *         所以单独计一类（peer_burst），与真正的异常帧分开。
  */
static uint8_t app_frame_is_peer_other(const can_app_frame_t *frame)
{
  return (uint8_t)((frame->id  == CAN_APP_PEER_STD_ID) &&
                   (frame->ide == CAN_ID_STD)          &&
                   (frame->rtr == CAN_RTR_DATA));
}

/* ---- LED 状态编码 ---------------------------------------------------------
 * 没有串口时，PC13 的闪烁节奏就是唯一的"仪表盘"。四种状态互不重叠：
 *
 *   ACTIVE   正常     每收到一帧回环数据翻转一次 => 500ms 发送周期下是 1Hz 方波
 *   NO_RX    收不到   每 2 秒一个 100ms 短脉冲   => 慢速单闪
 *   MISMATCH 内容错   每 2 秒三连快闪(100ms×3)   => 明显的错误节奏
 *   ERROR    CAN 错   亮 1.5s / 灭 0.3s          => 长时间亮着
 *
 * 为什么用"图案表 + 时间戳"而不是 HAL_Delay 里做图案：主循环一旦阻塞，
 * 16 深的软件接收队列会在几秒内被回环帧填满并开始丢帧，观察结果就失真了。
 * ------------------------------------------------------------------------- */
typedef struct
{
  uint16_t hold_ms;   /**< 这一步保持多久 */
  uint8_t  level;     /**< 1 = 点亮，0 = 熄灭 */
} app_led_step_t;

typedef enum
{
  APP_LED_ACTIVE = 0,     /**< 由帧事件驱动，不用图案 */
  APP_LED_NO_RX,
  APP_LED_MISMATCH,
  APP_LED_ERROR,          /**< 错误中断 / 正在自动恢复（长亮） */
  APP_LED_LATCHED         /**< 故障锁存，自动恢复已放弃（半亮半灭慢闪） */
} app_led_mode_t;

static const app_led_step_t s_pat_no_rx[] =
{
  { 100U, 1U }, { 1900U, 0U }
};

static const app_led_step_t s_pat_mismatch[] =
{
  { 100U, 1U }, { 100U, 0U },
  { 100U, 1U }, { 100U, 0U },
  { 100U, 1U }, { 1500U, 0U }
};

static const app_led_step_t s_pat_error[] =
{
  { 1500U, 1U }, { 300U, 0U }
};

/* 故障锁存：亮 2s / 灭 2s。与上面的 s_pat_error(亮 1.5/灭 0.3，几乎常亮)
   有明显区别 —— "半亮半灭" = 已经放弃自动恢复，需要人工处理 */
static const app_led_step_t s_pat_latched[] =
{
  { 2000U, 1U }, { 2000U, 0U }
};

typedef struct
{
  const app_led_step_t *steps;
  uint8_t               count;
} app_led_pattern_t;

/* 顺序必须与 app_led_mode_t 一一对应 */
static const app_led_pattern_t s_patterns[] =
{
  { NULL, 0U },
  { s_pat_no_rx,    (uint8_t)(sizeof(s_pat_no_rx)    / sizeof(s_pat_no_rx[0]))    },
  { s_pat_mismatch, (uint8_t)(sizeof(s_pat_mismatch) / sizeof(s_pat_mismatch[0])) },
  { s_pat_error,    (uint8_t)(sizeof(s_pat_error)    / sizeof(s_pat_error[0]))    },
  { s_pat_latched,  (uint8_t)(sizeof(s_pat_latched)  / sizeof(s_pat_latched[0]))  }
};

static app_led_mode_t s_led_mode;
static uint8_t        s_led_step;
static uint32_t       s_led_deadline_ms;

/** PC13 板载 LED 为低电平点亮。 */
static void app_led_write(uint8_t on)
{
  HAL_GPIO_WritePin(LED_HEARTBEAT_GPIO_Port, LED_HEARTBEAT_Pin,
                    (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

/** 切换 LED 模式；模式没变时什么也不做，避免图案被反复重启。 */
static void app_led_set_mode(app_led_mode_t mode, uint32_t now)
{
  const app_led_pattern_t *pat;

  if (mode == s_led_mode)
  {
    return;
  }
  s_led_mode = mode;
  s_led_step = 0U;

  if (mode == APP_LED_ACTIVE)
  {
    return;                     /* ACTIVE 由每个收到的帧直接翻转，不用图案 */
  }

  pat = &s_patterns[mode];
  app_led_write(pat->steps[0].level);
  s_led_deadline_ms = now + pat->steps[0].hold_ms;
}

/** 推进图案：只在时间到时走一步，绝不阻塞主循环。 */
static void app_led_poll(uint32_t now)
{
  const app_led_pattern_t *pat;

  if (s_led_mode == APP_LED_ACTIVE)
  {
    return;
  }
  if ((int32_t)(now - s_led_deadline_ms) < 0)
  {
    return;
  }

  pat = &s_patterns[s_led_mode];
  s_led_step = (uint8_t)((s_led_step + 1U) % pat->count);
  app_led_write(pat->steps[s_led_step].level);
  s_led_deadline_ms = now + pat->steps[s_led_step].hold_ms;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* 诊断用：这两步在任何外设初始化之前，出错时串口还不可用，
    * 只能靠 LED 快闪告知。阶段号便于对照 Error_Handler 的输出说明。 */
  app_error_stage = 1U;    /* 出错即 SystemClock_Config（最可能是 HSE 起振失败） */
  app_uart_ready  = 0U;
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  /* DWT 周期计数：CAN 接收路径的时间探测（FIFO 突发余量分析） */
  can_probe_init();
  app_log("\r\n");
  app_log("=== f103_can_loopback : STM32F103C8T6 bxCAN loopback demo ===\r\n");
  app_log("SYSCLK=%lu Hz  PCLK1=%lu Hz\r\n",
          (unsigned long)HAL_RCC_GetSysClockFreq(),
          (unsigned long)HAL_RCC_GetPCLK1Freq());

  if (can_app_start() != HAL_OK)
  {
    app_log("!! can_app_start FAILED: step=%u ret=%lu errCode=0x%lX can_state=%d\r\n",
            (unsigned)g_can_start_step,
            (unsigned long)g_can_start_ret,
            (unsigned long)hcan.ErrorCode,
            (int)can_app_state());
    app_log("!! step: 1=ConfigFilter 2=HAL_CAN_Start 3=ActivateNotification\r\n");
    Error_Handler();
  }

  /* 波特率是从 CAN1->BTR 反算的，不照抄常量：.ioc 改了位时序，这里就跟着变。
    * 模式也是从 hcan.Init.Mode 反查的真实值，不写死字符串——
    * 否则切成 NORMAL 后日志还印 LOOPBACK，排查时会误判。 */
  {
    const char *mode_str = "?";
    switch (hcan.Init.Mode)
    {
      case CAN_MODE_LOOPBACK: mode_str = "LOOPBACK"; break;
      case CAN_MODE_NORMAL:   mode_str = "NORMAL";   break;
      case CAN_MODE_SILENT:   mode_str = "SILENT";   break;
      case CAN_MODE_SILENT_LOOPBACK: mode_str = "SILENT_LOOPBACK"; break;
      default: break;
    }
    app_log("CAN1 PA11=CAN_RX PA12=CAN_TX  mode=%s  baud=%lu bit/s\r\n",
            mode_str,
            (unsigned long)can_app_baudrate());
  }
  app_log("filter: bank0 / 32-bit mask / mask=0 (accept all) -> FIFO0, irq=RX0+SCE\r\n");
  app_log("TX: std id=0x%03X  period=%ums  data[4..7]=A5 5A C3 3C\r\n",
          (unsigned)CAN_APP_TX_STD_ID,
          (unsigned)CAN_APP_TX_PERIOD_MS);
  app_log("PEER: expect std id=0x%03X (ESP32); on a real bus match stays 0, watch peer\r\n",
          (unsigned)CAN_APP_PEER_STD_ID);

  s_last_tx_ms        = HAL_GetTick();
  s_last_report_ms    = s_last_tx_ms;
  /* 给一个初始"最近收到时刻"，避免刚上电 2 秒内被误判成 NO_RX */
  g_can_last_rx_ms    = s_last_tx_ms;
  /* 把"错误 / 内容不匹配"的最近时刻推到很久以前，避免上电即误判为故障态。
     uint32_t 相减会自动回绕，得到的是一个很大的"已过去多久"。 */
  g_can_last_error_ms    = s_last_tx_ms - 100000U;
  g_can_last_mismatch_ms = s_last_tx_ms - 100000U;
  s_seen_error_events = 0U;
#if (CAN_APP_EXT_PROBE_ENABLE != 0)
  /* 让第一帧探针在上电后约 500ms 发出，给串口和对端留出启动时间 */
  s_last_ext_probe_ms = s_last_tx_ms - (CAN_APP_EXT_PROBE_PERIOD_MS - 500U);
#endif
  /* 初始模式即 ACTIVE：LED 保持 CubeMX 初始化后的电平（PC13 低电平点亮，
     所以上电是亮的），第一帧回环数据到来后才开始按帧翻转 */
  app_led_set_mode(APP_LED_ACTIVE, s_last_tx_ms);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t now = HAL_GetTick();
    can_app_frame_t frame;
    const can_app_stats_t *st = can_app_stats();
    can_app_sup_state_t sup;

    /* 主循环心跳：这个值停止增长就说明程序卡死（而不是 CAN 不通） */
    g_can_loop_count++;

    /* ---- 0) 错误监督：检测 bus-off、按需自动重启、必要时锁存故障 ------ */
    can_app_service(now);
    sup = can_app_sup_state();

#if (CAN_APP_STRESS_TX != 0)
    /* ---- 0.2) 临时压力发送（阶段 2B）：绕过 10ms 周期槽，按 µs 周期连发 ----
      * 放在正式发送之前，且与之**并存**：正式 10ms 帧仍在发，
      * 但周期远小于 10ms，实际速率由压测分支主导。
      * 锁存时与正式发送一致地跳过，避免故障态下继续打总线。 */
    if (sup != CAN_SUP_LATCHED)
    {
      stress_tx_poll();
    }
#endif

#if (CAN_APP_EXT_PROBE_ENABLE != 0)
    /* ---- 0.5) 扩展帧探针：周期性发一帧 29 位扩展帧（前置验证专用）-----
      * 独立于正式收发：不动 g_can_stats、不动 g_can_tx_seq、不占用
      * 正式发送的时间槽，日志标签也用 [txe] 以便与 [tx] 区分。 */
    if ((uint32_t)(now - s_last_ext_probe_ms) >= CAN_APP_EXT_PROBE_PERIOD_MS)
    {
      uint8_t probe[CAN_APP_MAX_DLC];
      static uint32_t s_ext_probe_seq;

      s_last_ext_probe_ms += CAN_APP_EXT_PROBE_PERIOD_MS;

      /* 数据用 0xA5 起头、逐帧递增，便于对端确认"这是我发的探针"而不是噪声 */
      for (uint8_t i = 0U; i < CAN_APP_MAX_DLC; i++)
      {
        probe[i] = (uint8_t)(0xA5U + s_ext_probe_seq + i);
      }

      {
        const HAL_StatusTypeDef pst =
            can_app_send_ext(CAN_APP_EXT_PROBE_ID, probe, CAN_APP_EXT_PROBE_DLC);

        app_log("[txe] seq=%lu id=0x%08lX ide=4 dlc=%u data=%02X %02X %02X %02X %02X %02X %02X %02X result=%s\r\n",
                (unsigned long)s_ext_probe_seq,
                (unsigned long)CAN_APP_EXT_PROBE_ID,
                (unsigned)CAN_APP_EXT_PROBE_DLC,
                probe[0], probe[1], probe[2], probe[3],
                probe[4], probe[5], probe[6], probe[7],
                (pst == HAL_OK) ? "OK" : ((pst == HAL_BUSY) ? "BUSY" : "ERR"));
        s_ext_probe_seq++;
      }
    }
#endif

    /* ---- 1) 周期性发送一帧 ------------------------------------------- */
    if ((uint32_t)(now - s_last_tx_ms) >= CAN_APP_TX_PERIOD_MS)
    {
      uint8_t payload[CAN_APP_MAX_DLC];

      /* 调度时间戳推进：优先"对齐节拍"，落后太多则直接跟上。
       *
       * 早期写法只有 `s_last_tx_ms += PERIOD` 一句，在 10ms 这种短周期下会出问题：
       * 只要主循环一轮超过 10ms，now - s_last_tx_ms 就永远 ≥ 10，
       * 于是**每轮循环都发一帧**，实际速率变成主循环频率（实测 200 帧/秒，
       * 而不是 100）。周期性发送退化成"能发多快发多快"。
       *
       * 现在分两种情况：
       *   - 只迟到一个周期以内 -> 按节拍累加，保持长期平均周期的精确性；
       *   - 落后超过一个周期（主循环被日志/其他工作拖住）-> 直接对齐到 now，
       *     放弃补发。补发只会把队列压满、让迟滞雪上加霜。 */
      {
        const uint32_t next = s_last_tx_ms + CAN_APP_TX_PERIOD_MS;
        if ((uint32_t)(now - next) < CAN_APP_TX_PERIOD_MS)
        {
          s_last_tx_ms = next;          /* 正常节拍 */
        }
        else
        {
          s_last_tx_ms = now;           /* 落后太多：对齐当前时刻，不补发 */
        }
      }

      if (sup == CAN_SUP_LATCHED)
      {
        /* 故障已锁存：主动停止灌帧。继续发只会让邮箱长期占满、把日志刷成
          * 一片 "FAILED"，对定位问题毫无帮助，还会拖慢主循环。 */
        g_can_tx_skipped++;
      }
      else
      {
        g_can_tx_seq++;

        payload[0] = (uint8_t)(g_can_tx_seq & 0xFFU);          /* 序号低字节 */
        payload[1] = (uint8_t)((g_can_tx_seq >> 8) & 0xFFU);   /* 序号高字节 */
        payload[2] = (uint8_t)(now & 0xFFU);                   /* 发送时刻低字节 */
        payload[3] = (uint8_t)((now >> 8) & 0xFFU);            /* 发送时刻高字节 */
        payload[4] = 0xA5U;                                    /* 固定特征，用于回环判据 */
        payload[5] = 0x5AU;
        payload[6] = 0xC3U;
        payload[7] = 0x3CU;

        if (can_app_send(CAN_APP_TX_STD_ID, payload, CAN_APP_MAX_DLC) == HAL_OK)
        {
          /* 抽样打印：10ms 周期下逐帧打印会超出串口带宽
           * （151 字节 / 10ms = 15.1KB/s > 115200 8N1 的 11.5KB/s），
           * 阻塞主循环进而丢帧。每 CAN_APP_LOG_EVERY_N 帧打一条，带宽降到 1/10。
           * 注意：**只降低打印频率，发送、计数与判定逻辑全不受影响**。 */
          if ((g_can_tx_seq % CAN_APP_LOG_EVERY_N) == 0U)
          {
            app_log("[tx] seq=%lu id=0x%03X dlc=8 data=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                    (unsigned long)g_can_tx_seq,
                    (unsigned)CAN_APP_TX_STD_ID,
                    (unsigned)payload[0], (unsigned)payload[1],
                    (unsigned)payload[2], (unsigned)payload[3],
                    (unsigned)payload[4], (unsigned)payload[5],
                    (unsigned)payload[6], (unsigned)payload[7]);
          }
        }
        else
        {
          /* 发送失败是异常路径，必须每次都报，不能抽样，否则会漏掉间歇性故障 */
          app_log("[tx] FAILED seq=%lu (all 3 mailboxes busy)\r\n",
                  (unsigned long)g_can_tx_seq);
        }
      }
    }

    /* ---- 2) 把回环收到的帧全部取走并逐帧判定 ------------------------- */
    /* 主循环排空间隔探针：记录"最久多久没来取帧"。
     * 直接回答 FIFO 有没有突发余量 —— bxCAN 的 FIFO0 只有 3 级，
     * 若本值超过 3×帧时间（500kbps/8字节约 0.67ms），峰值期间必然丢帧。 */
    CAN_PROBE_MAINLOOP_MARK(s_probe_mainloop_last);

    while (can_app_rx_pop(&frame) != 0U)
    {
      g_can_last_rx_ms = now;
      /* ISR 不再打时间戳（见 can_app.c 说明），改在这里补——主循环时间充裕 */
      frame.tick_ms = now;

      /* 先判定、再打印：`[rx]` 行现在要带 ok/peer 两个标记，供可视化直接消费，
         所以不能像以前那样先打印后分类。三个判定函数互斥且无副作用，提前算安全。 */
      {
        const uint8_t is_expected = app_frame_is_expected(&frame);
        const uint8_t is_peer     = app_frame_is_peer(&frame);
        const uint8_t is_peer_oth = app_frame_is_peer_other(&frame);

        /* 接收侧抽样，且**自适应**。
         *
         * 固定每 10 帧一条在 500 帧/秒时只占串口 44%，但到 2000 帧/秒就需要
         * 20KB/s —— 超过 115200 8N1 的 11.5KB/s。日志本身会把串口打满，
         * 反过来拖慢主循环、造成"丢帧"，测出来的就是假象。
         *
         * 所以按实测速率动态放大抽样比，把日志带宽压在约 4KB/s（串口 35%）。
         * 异常帧仍不抽样，一条都不漏。 */
        if ((is_expected != 0U) || (is_peer != 0U) || (is_peer_oth != 0U))
        {
          /* rx 增量估算当前帧率：每 2 秒窗口超过 80 帧(=40 帧/秒) 就按比例放大 */
          const uint32_t rx_total = g_can_peer_count + g_can_match_count;
          const uint32_t rx_delta = rx_total - s_log_rate_base;
          uint32_t div = CAN_APP_LOG_EVERY_N;

          if (rx_delta > 80U)
          {
            const uint32_t want = rx_delta / 40U;   /* 目标 ~40 行/秒 */
            if (want > div) { div = want; }
            if (div > 1000U) { div = 1000U; }       /* 封顶，避免永远不打 */
          }
          if ((s_rx_log_div++ % div) == 0U)
          {
            app_dump_frame_rx(&frame, is_expected, is_peer, is_peer_oth);
          }
        }
        else
        {
          app_dump_frame_rx(&frame, is_expected, is_peer, is_peer_oth);
        }

        if (is_expected != 0U)
        {
          g_can_match_count++;
          /* 正常态下每收到一帧翻转一次 LED：闪烁本身就证明整条链路在跑 */
          if (s_led_mode == APP_LED_ACTIVE)
          {
            HAL_GPIO_TogglePin(LED_HEARTBEAT_GPIO_Port, LED_HEARTBEAT_Pin);
          }
        }
        else if (is_peer != 0U)
        {
          /* 对端帧：证明"总线上有另一个活的节点"，这是真实总线联调的正向证据。
             它既不是自己的回环回声（match），也不是内容错误（mismatch），
             所以单独计一类，并同样驱动 LED —— 收到对端帧说明链路确实在跑。 */
          g_can_peer_count++;
          if (s_led_mode == APP_LED_ACTIVE)
          {
            HAL_GPIO_TogglePin(LED_HEARTBEAT_GPIO_Port, LED_HEARTBEAT_Pin);
          }
        }
        else if (is_peer_oth != 0U)
        {
          /* 对端发来的非周期帧（典型：对端在做突发压力测试）。
             属于合法对端流量，单独计数，不算内容错误。 */
          g_can_peer_other_count++;
        }
        else
        {
          g_can_mismatch_count++;
          g_can_last_mismatch_ms = now;
        }
      }
    }

    /* ---- 3) 发现"新增的" CAN 错误中断（错误计数只增不减，要取变化）---- */
    if (st->error_events != s_seen_error_events)
    {
      s_seen_error_events = st->error_events;
      g_can_last_error_ms = now;
    }

    /* ---- 4) 决定 LED 模式。优先级：
     *         锁存故障 > 自动恢复中/错误 > 校验失败 > 收不到 > 正常 ------ */
    if (sup == CAN_SUP_LATCHED)
    {
      app_led_set_mode(APP_LED_LATCHED, now);
    }
    else if ((sup == CAN_SUP_RECOVERING) ||
             ((uint32_t)(now - g_can_last_error_ms) < 10000U))
    {
      /* 恢复中也用"长亮"表示：这本来就是异常状态，且持续时间通常很短 */
      app_led_set_mode(APP_LED_ERROR, now);
    }
    else if ((uint32_t)(now - g_can_last_mismatch_ms) < 10000U)
    {
      app_led_set_mode(APP_LED_MISMATCH, now);
    }
    else if ((uint32_t)(now - g_can_last_rx_ms) >= 2000U)
    {
      app_led_set_mode(APP_LED_NO_RX, now);
    }
    else
    {
      app_led_set_mode(APP_LED_ACTIVE, now);
    }
    app_led_poll(now);

    /* ---- 4.5) 通信超时日志（驱动层只置标志，打印由这里负责）--------------
     * 为什么不在 can_app.c 里打印：驱动层不依赖串口，才能独立复用。
     * 为什么限流：持续超时时每轮都打会刷爆 115200 串口、反过来拖慢主循环，
     *             让超时判断本身失真。驱动层按 CAN_APP_TIMEOUT_REPORT_MS 限流。 */
    if (can_app_timeout_take_log_flag() != 0U)
    {
      app_log("[to] timeout_active=%lums events=%lu last=%lums max=%lums since_rx=%lums\r\n",
              (unsigned long)st->timeout_active_ms,
              (unsigned long)st->timeout_events,
              (unsigned long)st->timeout_ms_last,
              (unsigned long)st->timeout_ms_max,
              (unsigned long)(now - g_can_rx_last_tick));
    }

    /* ---- 5) 周期统计（无串口时改看调试器 Watch 里的 g_can_* 变量）---- */
    if ((uint32_t)(now - s_last_report_ms) >= CAN_APP_REPORT_MS)
    {
      s_last_report_ms = now;
      /* 更新自适应抽样的基准：下一个 2 秒窗口用新的 rx 增量估算帧率 */
      s_log_rate_base = g_can_peer_count + g_can_match_count;
      app_log("[stat] tx=%lu ok=%lu fail=%lu skip=%lu | rx=%lu match=%lu peer=%lu other=%lu mismatch=%lu drop=%lu hwerr=%lu | err=%lu bof=%lu rcv=%lu latched=%lu | ec=%lu/%lu | can_state=%d sup=%d loop=%lu | isr_gap=%lu isr_cost=%lu fifo_pk=%lu ovr=%lu ml_gap=%lu logdrop=%lu | to=%lu to_ms=%lu to_max=%lu to_now=%lu\r\n",
              (unsigned long)st->tx_requested,
              (unsigned long)st->tx_ok,
              (unsigned long)st->tx_fail,
              (unsigned long)g_can_tx_skipped,
              (unsigned long)st->rx_frames,
              (unsigned long)g_can_match_count,
              (unsigned long)g_can_peer_count,
              (unsigned long)g_can_peer_other_count,
              (unsigned long)g_can_mismatch_count,
              (unsigned long)st->rx_dropped,
              (unsigned long)st->rx_hw_errors,
              (unsigned long)st->error_events,
              (unsigned long)st->busoff_events,
              (unsigned long)st->recoveries,
              (unsigned long)st->fault_latched,
              (unsigned long)st->tec,
              (unsigned long)st->rec,
              (int)can_app_state(),
              (int)sup,
              (unsigned long)g_can_loop_count,
              (unsigned long)can_probe_to_us(probe_isr_gap_max_cycles),
              (unsigned long)can_probe_to_us(probe_isr_cost_max_cycles),
              (unsigned long)probe_fifo_peak,
              (unsigned long)probe_fifo_overrun,
              (unsigned long)can_probe_to_us(probe_mainloop_gap_max_cycles),
              (unsigned long)s_log_dma_drop,
              (unsigned long)st->timeout_events,
              (unsigned long)st->timeout_ms_last,
              (unsigned long)st->timeout_ms_max,
              (unsigned long)st->timeout_active_ms);

      /* 打印完就重置探针：使每一条 stat 行反映"最近 2 秒窗口内的峰值"，
       * 而不是"自启动以来的历史峰值"。
       * 这解决了两个问题：
       *   ① 上一轮的峰值不会污染本轮（跨档位对比才有意义）；
       *   ② 不需要复位 MCU 来清零，避免重建 CAN 节点打断测试。
       * 代价：看不到跨窗口的极值，但阶梯测试关心的是"每档稳态承受力"，
       *       稳态峰值比历史极值更有意义。 */
      can_probe_reset();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_5TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_2TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = ENABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = ENABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel4_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_HEARTBEAT_GPIO_Port, LED_HEARTBEAT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_HEARTBEAT_Pin */
  GPIO_InitStruct.Pin = LED_HEARTBEAT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_HEARTBEAT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/**
  * @brief USART1 DMA 发送完成回调。
  * @note  在这里续发另一块缓冲（如果有待发数据），然后置空闲。
  *        这是双缓冲的"后半段"：DMA 发完 A 后自动切到 B，主循环无需等待。
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }

  /* 当前这笔发完：缓冲区释放 */
  s_log_inflight = 0xFFU;

  if (s_log_pending != 0U)
  {
    /* 有暂存数据：占用其缓冲并续发 */
    const uint8_t idx = s_log_other_idx;
    s_log_pending  = 0U;
    s_log_inflight = idx;
    if (HAL_UART_Transmit_DMA(&huart1, s_log_buf[idx], s_log_other_len) != HAL_OK)
    {
      s_log_inflight = 0xFFU;
      s_log_dma_drop++;
    }
  }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* 初始化失败现场取证：
    *
    * 早期版本一进来就 __disable_irq() 然后死循环快闪，结果**失败原因完全丢失**
    * （串口来不及输出、调试器也看不出卡在哪一步）。这里改为先把失败标志和
    * 关键状态用轮询方式打出去，再进入快闪。
    *
    * USART1 的初始化在 MX_USART1_UART_Init() 里，若错误发生在其之前
    * （最典型是 HSE 起振失败），串口还没配好，此时输出无效——所以先判
    * 一个全局标志 app_uart_ready。
    */
  volatile uint32_t i;

  if (app_uart_ready != 0U)
  {
    /* 用轮询发送，不依赖中断；此时 SysTick 可能已不可靠，超时给足 */
    app_log("\r\n!! ERROR_HANDLER  stage=%d  sysclk=%lu  pclk1=%lu  can_state=%d\r\n",
            (int)app_error_stage,
            (unsigned long)HAL_RCC_GetSysClockFreq(),
            (unsigned long)HAL_RCC_GetPCLK1Freq(),
            (int)can_app_state());
    app_log("!! 1=SystemClock_Config 2=MX_CAN_Init 3=MX_USART1 4=can_app_start\r\n");
  }

  for (;;)
  {
    HAL_GPIO_TogglePin(LED_HEARTBEAT_GPIO_Port, LED_HEARTBEAT_Pin);
    for (i = 0U; i < 300000U; i++)
    {
      __NOP();
    }
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
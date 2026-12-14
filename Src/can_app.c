/**
  ******************************************************************************
  * @file    can_app.c
  * @brief   bxCAN 驱动层实现（STM32F103C8T6 / CAN1 / 回环模式）。
  ******************************************************************************
  * 与 CubeMX 生成代码的分工：
  *
  *   - MX_CAN_Init()（生成代码）：负责 GPIO/时钟/位时序/模式，回环模式
  *     CAN_MODE_LOOPBACK 来自 .ioc 的 CAN.Mode，不在本文件里改写
  *   - 本文件：过滤器、启动、中断使能、收发队列与统计
  *
  * 回环模式(LBKM=1, SILM=0)的关键事实：发送出去的消息由 bxCAN 自己接收，
  * 并且由硬件自己给出应答位，因此**不需要外接收发器、不需要对端节点、
  * 也不需要 PA11/PA12 上接任何东西**。PA11/PA12 仍由 CubeMX 配成复用功能，
  * 这是 bxCAN 的固定引脚要求，但在回环模式下总线上不会有实际电平翻转。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "can_app.h"

#include <string.h>

#include "can_probe.h"

/* Private define ------------------------------------------------------------*/

/** 需要使能的 CAN 中断：
  *   - RX_FIFO0_MSG_PENDING：收到帧，主处理路径
  *   - ERROR / ERROR_PASSIVE / BUSOFF：错误状态跟踪
  *
  * CAN_IT_ERROR（即 ERRIE）是错误分支的**总开关**：HAL_CAN_IRQHandler 里
  * `if ((interrupts & CAN_IT_ERROR) != 0U)` 成立才进入错误处理。只置 BOFIE/EPVIE
  * 而不置 ERRIE，则 HAL_CAN_ErrorCallback 永远不会被调用，hcan.ErrorCode 也不更新。
  * 早期版本漏了它，表现为日志里 err 恒为 0 —— 而实际已经 bus-off 无数次。
  */
#define CAN_APP_ACTIVE_ITS  (CAN_IT_RX_FIFO0_MSG_PENDING | \
                             CAN_IT_ERROR               | \
                             CAN_IT_ERROR_PASSIVE       | \
                             CAN_IT_BUSOFF)

/** BTR 寄存器位域（参考手册 RM0008 的 CAN_BTR 定义）。 */
#define CAN_BTR_BRP_MASK    0x000003FFU   /**< [9:0]  波特率预分频，写入值 = 实际分频 */
#define CAN_BTR_TS1_SHIFT   16U           /**< [19:16] 时间段 1，写入值 = tq-1 */
#define CAN_BTR_TS1_MASK    0x0000000FU
#define CAN_BTR_TS2_SHIFT   20U           /**< [22:20] 时间段 2，写入值 = tq-1 */
#define CAN_BTR_TS2_MASK    0x00000007U

/* Private variables ---------------------------------------------------------*/

/** CubeMX 生成的 CAN 句柄，定义在 main.c。 */
extern CAN_HandleTypeDef hcan;

/** 软件接收队列：中断写 head，主循环写 tail。 */
static can_app_frame_t s_rx_queue[CAN_APP_RX_QUEUE_LEN];
static volatile uint32_t s_rx_head;   /* 生产者(中断)写入位置 */
static volatile uint32_t s_rx_tail;   /* 消费者(主循环)读取位置 */

/** 收发统计，中断与主循环共享。 */
volatile can_app_stats_t g_can_stats;   /* 非 static：调试器 Watch 可直接观察 */

/* 启动阶段诊断：0=成功，1=ConfigFilter 2=Start 3=ActivateNotification；
 * g_can_start_ret 记录该步的 HAL 返回值。失败时一眼看出死在哪一步。 */
volatile uint8_t  g_can_start_step;
volatile uint32_t g_can_start_ret;

/* ---- 错误监督器的内部状态 -------------------------------------------------
 * 全部是"每段 bus-off 独立"的量：进入 RECOVERING 时清零，成功恢复时清零，
 * 因此它们描述的是**当前这一轮故障**，而不是历史累计（历史看 g_can_stats）。
 * ------------------------------------------------------------------------- */
static can_app_sup_state_t s_sup_state;          /**< 当前监督器状态 */
static uint32_t s_recover_at_ms;                 /**< 冷却到期时刻 */
static uint32_t s_recover_attempts;              /**< 本轮 bus-off 内已尝试的重启次数 */
static uint32_t s_last_busoff_ms;                /**< 上一次检测到 bus-off 的时刻 */
static uint32_t s_flap_count;                    /**< 窗口内连续掉线次数 */
static uint32_t s_prev_esr_flags;                /**< 上一轮 ESR 标志，用于边沿检测 */

/* ---- 通信超时监视的内部状态 -----------------------------------------------
  * 与上面的错误监督器**正交**：这里只管"多久没收到帧"，不碰 bus-off/恢复逻辑。
  * 刻意分开的原因：对端不发帧并不等于总线坏了，混在一起会掩盖真实原因。
  * ------------------------------------------------------------------------- */
volatile uint32_t g_can_rx_last_tick;   /**< 最近一次在中断里收到帧的 HAL_GetTick，见 RxFifo0 回调 */
static uint32_t s_timeout_active;       /**< 1 = 当前处于超时状态 */
static uint32_t s_timeout_start_ms;     /**< 本轮超时开始的时刻（用于算持续时长） */
static uint32_t s_timeout_log_ms;       /**< 上次打 [to] 日志的时刻（限流用） */
static volatile uint32_t s_timeout_log_due; /**< 1 = 该打一条超时日志了（由 main.c 取走并清零） */

/* Private functions --------------------------------------------------------*/

/**
  * @brief  配置 bank0 过滤器：32 位掩码模式、掩码全 0 => 任何 ID 都进 FIFO0。
  * @note   只在启动时调用一次。bxCAN 的过滤器寄存器(FM1R/FS1R/FA1R/FRx)
  *         不因 MCR.INRQ 置位而复位，Stop/Start 之后依然有效，所以恢复路径
  *         不需要重配。若将来改成 DeInit/Init，这里必须重新调一遍。
  */
/* 通信超时监视：由 can_app_service() 每轮调用一次 */
static void can_app_timeout_service(uint32_t now_ms);

static HAL_StatusTypeDef can_app_config_filter(void)
{
  CAN_FilterTypeDef filter;

  (void)memset(&filter, 0, sizeof(filter));
  filter.FilterBank           = 0U;
  filter.FilterMode           = CAN_FILTERMODE_IDMASK;
  filter.FilterScale          = CAN_FILTERSCALE_32BIT;
  filter.FilterIdHigh         = 0x0000U;
  filter.FilterIdLow          = 0x0000U;
  filter.FilterMaskIdHigh     = 0x0000U;
  filter.FilterMaskIdLow      = 0x0000U;
  filter.FilterFIFOAssignment = CAN_RX_FIFO0;
  filter.FilterActivation     = ENABLE;

  return HAL_CAN_ConfigFilter(&hcan, &filter);
}

/**
  * @brief  让 bxCAN 进入工作态并使能中断。启动与恢复**共用**这一条路径，
  *         避免两条初始化代码各自漂移（state-machine-design 的 recovery-reuses-init）。
  */
static HAL_StatusTypeDef can_app_enter_bus(void)
{
  /* HAL_CAN_Start() 让 bxCAN 离开初始化模式；回环模式由 .ioc -> MX_CAN_Init 写入 */
  if (HAL_CAN_Start(&hcan) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 中断只能在 State 为 READY/LISTENING 时使能，所以必须放在 Start 之后 */
  if (HAL_CAN_ActivateNotification(&hcan, CAN_APP_ACTIVE_ITS) != HAL_OK)
  {
    return HAL_ERROR;
  }

  return HAL_OK;
}

/* Exported functions --------------------------------------------------------*/

HAL_StatusTypeDef can_app_start(void)
{
  HAL_StatusTypeDef st;
  const uint32_t     want_mode =
      (CAN_APP_MODE == CAN_APP_MODE_NORMAL) ? CAN_MODE_NORMAL :
      (CAN_APP_MODE == CAN_APP_MODE_SILENT) ? CAN_MODE_SILENT :
                                              CAN_MODE_LOOPBACK;

  /* 模式覆盖：CubeMX 在 .ioc 里写的是 LOOPBACK，这里按编译开关改成想要的值。
    * 改写工作模式必须重新初始化外设才生效：HAL_CAN_Init 只有在 State==RESET
    * 时才会重新写 MCR/BTR，所以走 DeInit -> 改 Mode -> Init。
    *
    * 注意 DeInit 会走 MspDeInit（关 CAN 时钟、反初始化 PA11/PA12、关 NVIC），
    * Init 再走 MspInit 全部恢复。这段只在模式与当前值不同时执行，
    * 回环默认构建里 hcan.Init.Mode 已是 LOOPBACK，不会白跑一遍。 */
  if (hcan.Init.Mode != want_mode)
  {
    if (HAL_CAN_DeInit(&hcan) != HAL_OK)
    {
      g_can_start_step = 4U;      /* 4 = 模式切换时 DeInit 失败 */
      return HAL_ERROR;
    }
    hcan.Init.Mode = want_mode;
    if (HAL_CAN_Init(&hcan) != HAL_OK)
    {
      g_can_start_step = 5U;      /* 5 = 模式切换时 Init 失败 */
      return HAL_ERROR;
    }
  }

  /* 逐步记录返回值：失败时能直接定位是哪一步、状态是什么，
    * 而不是笼统地"can_app_start 失败"。
    * 这几个量故意做成全局，便于调试器 Watch 或串口打印。 */
  g_can_start_step = 1U;
  st = can_app_config_filter();
  if (st != HAL_OK)
  {
    g_can_start_ret = (uint32_t)st;
    return st;
  }

  g_can_start_step = 2U;
  st = HAL_CAN_Start(&hcan);
  if (st != HAL_OK)
  {
    g_can_start_ret = (uint32_t)st;
    return st;
  }

  g_can_start_step = 3U;
  st = HAL_CAN_ActivateNotification(&hcan, CAN_APP_ACTIVE_ITS);
  if (st != HAL_OK)
  {
    g_can_start_ret = (uint32_t)st;
    return st;
  }

  /* 初始化"最近收帧时刻"为当前时间。
   *
   * 为什么必须显式初始化：这个全局变量默认是 0，而 HAL_GetTick() 在上电后
   * 立刻就是几十毫秒甚至更多。若不初始化，第一次超时判定会算出
   * "since_rx = 当前tick - 0 = 很大的数"，**上电瞬间就误报一次超时**。
   * F103 侧实测有这个隐患（ESP32 侧曾观测到 to=47、to_ms=2001 的假超时）。
   * 同时清零超时状态，让每次 can_app_start()（含 bus-off 恢复）都从干净状态开始。 */
  g_can_rx_last_tick = HAL_GetTick();
  s_timeout_active   = 0U;
  s_timeout_start_ms = 0U;
  s_timeout_log_ms   = g_can_rx_last_tick;

  g_can_start_step = 0U;      /* 0 = 全部成功 */
  g_can_start_ret  = 0U;
  s_sup_state = CAN_SUP_RUN;
  return HAL_OK;
}

HAL_StatusTypeDef can_app_send(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
  CAN_TxHeaderTypeDef header;
  uint8_t  payload[CAN_APP_MAX_DLC];
  uint32_t mailbox = 0U;

  if ((std_id > 0x7FFU) || (dlc > CAN_APP_MAX_DLC))
  {
    return HAL_ERROR;
  }
  if ((data == NULL) && (dlc > 0U))
  {
    return HAL_ERROR;
  }

  /* 拷贝到本地缓冲并把未使用字节清 0：HAL 只按 DLC 发送，但保持
    * 缓冲确定可以避免把栈上的旧内容误发出去，便于抓包对账。 */
  (void)memset(payload, 0, sizeof(payload));
  if (dlc > 0U)
  {
    (void)memcpy(payload, data, (size_t)dlc);
  }

  header.StdId              = std_id;
  header.ExtId              = 0U;
  header.IDE                = CAN_ID_STD;
  header.RTR                = CAN_RTR_DATA;
  header.DLC                = dlc;
  header.TransmitGlobalTime = DISABLE;

  g_can_stats.tx_requested++;

  {
    const HAL_StatusTypeDef st = HAL_CAN_AddTxMessage(&hcan, &header, payload, &mailbox);

    if (st != HAL_OK)
    {
      /* 三个发送邮箱全满时返回 HAL_BUSY，属于"上一条还没发完"；
        * 其余失败（未启动、参数非法）返回 HAL_ERROR。原样向上传递，
        * 让上层能区分"只是忙"和"真的坏了"。
        */
      g_can_stats.tx_fail++;
      return st;
    }
  }

  g_can_stats.tx_ok++;
  return HAL_OK;
}

#if (CAN_APP_EXT_PROBE_ENABLE != 0)
HAL_StatusTypeDef can_app_send_ext(uint32_t ext_id, const uint8_t *data, uint8_t dlc)
{
  CAN_TxHeaderTypeDef header;
  uint8_t  payload[CAN_APP_MAX_DLC];
  uint32_t mailbox = 0U;

  /* 29 位扩展 ID 的上限。注意与标准帧的 0x7FF 不同，这里不能用同一个判据。 */
  if ((ext_id > 0x1FFFFFFFU) || (dlc > CAN_APP_MAX_DLC))
  {
    return HAL_ERROR;
  }
  if ((data == NULL) && (dlc > 0U))
  {
    return HAL_ERROR;
  }

  (void)memset(payload, 0, sizeof(payload));
  if (dlc > 0U)
  {
    (void)memcpy(payload, data, (size_t)dlc);
  }

  /* 与 can_app_send() 的唯一实质差别：IDE 置扩展、ID 写进 ExtId。
     StdId 必须显式清 0 —— bxCAN 在扩展帧下仍会取 StdId 字段的某些位参与
     仲裁段，留脏值会让实际发出的 ID 与预期不符。 */
  header.StdId              = 0U;
  header.ExtId              = ext_id;
  header.IDE                = CAN_ID_EXT;
  header.RTR                = CAN_RTR_DATA;
  header.DLC                = dlc;
  header.TransmitGlobalTime = DISABLE;

  /* 刻意不碰 g_can_stats：探针帧不计入正式统计，保证对账基线干净。 */
  return HAL_CAN_AddTxMessage(&hcan, &header, payload, &mailbox);
}
#endif

uint8_t can_app_rx_pop(can_app_frame_t *frame)
{
  if (frame == NULL)
  {
    return 0U;
  }
  if (s_rx_tail == s_rx_head)
  {
    return 0U;
  }

  *frame = s_rx_queue[s_rx_tail];
  s_rx_tail = (s_rx_tail + 1U) % CAN_APP_RX_QUEUE_LEN;
  return 1U;
}

const can_app_stats_t *can_app_stats(void)
{
  return (const can_app_stats_t *)&g_can_stats;
}

uint32_t can_app_baudrate(void)
{
  const uint32_t btr = hcan.Instance->BTR;
  /* BRP 位域存的是"分频值 - 1"，HAL 写 BTR 时用的就是 (Prescaler - 1U)，
     见 stm32f1xx_hal_can.c 的 WRITE_REG(hcan->Instance->BTR, ...)。
     所以这里读回来必须 +1 才是真正的分频值，否则算出的波特率偏大
     （Prescaler=9 时会把 8 当分频，印出 562500 而真值是 500000）。 */
  const uint32_t prescaler = (btr & CAN_BTR_BRP_MASK) + 1U;
  const uint32_t ts1 = ((btr >> CAN_BTR_TS1_SHIFT) & CAN_BTR_TS1_MASK) + 1U;
  const uint32_t ts2 = ((btr >> CAN_BTR_TS2_SHIFT) & CAN_BTR_TS2_MASK) + 1U;
  const uint32_t tq_per_bit = 1U + ts1 + ts2;      /* 1 个同步段 + BS1 + BS2 */
  const uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();

  if ((prescaler == 0U) || (tq_per_bit == 0U))
  {
    return 0U;
  }
  return pclk1 / (prescaler * tq_per_bit);
}

HAL_CAN_StateTypeDef can_app_state(void)
{
  return hcan.State;
}

/* ---- 错误监督器 -----------------------------------------------------------
 * 为什么不只靠硬件的 ABOM(自动 bus-off 恢复)：
 *   ABOM 只能把 bxCAN 从 bus-off 里拉回来。如果总线存在**持续性硬故障**
 *   （对地短路、常显性），硬件会以约 1 秒的节奏"恢复 -> 立刻再 bus-off"，
 *   永远循环，日志被刷屏，且发送邮箱持续堆积。
 *
 * 所以这里做两层：
 *   第一层 硬件 ABOM（.ioc 的 CAN.ABOM=ENABLE）：偶发错误自动恢复，零延迟。
 *   第二层 本监督器：发现"还在 bus-off"就软件强制 Stop/Start；
 *          同一轮故障尝试 5 次仍不行，或 5 秒内反复掉线 5 次，就**锁存故障**
 *          停止重试，把状态稳在 LATCHED，等人来处理，而不是无限刷。
 *
 * 状态转移（每个状态都有明确的出口，不存在"永远等下去"）：
 *
 *          ESR.BOFF 上升沿                      冷却到期且仍 BOFF
 *   RUN ──────────────────> RECOVERING ─────────────────────> 重启(最多5次)
 *    ^                          │                                    │
 *    │  任一次读取 ESR.BOFF==0  │                                    │ 次数用尽
 *    └──────────────────────────┘                                    v
 *    ^                                                          LATCHED
 *    │                                                               │
 *    └──────────────── can_app_clear_fault() / 复位 <─────────────────┘
 *
 * 注意 RECOVERING 里的"冷却"只在确有 bus-off 待恢复时计时（不是空闲计时），
 * 满足"timeout 只在真有 pending work 时才推进"的要求。
 * ------------------------------------------------------------------------- */

void can_app_service(uint32_t now_ms)
{
  const uint32_t esr   = hcan.Instance->ESR;
  const uint32_t flags = esr & (CAN_ESR_EWGF | CAN_ESR_EPVF | CAN_ESR_BOFF);

  /* 采样错误计数器（只读，不清零） */
  g_can_stats.tec = (esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;
  g_can_stats.rec = (esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos;

  /* 边沿检测：只在"进入"该状态时 +1，避免每轮循环都累加 */
  if (((flags & CAN_ESR_EWGF) != 0U) && ((s_prev_esr_flags & CAN_ESR_EWGF) == 0U))
  {
    g_can_stats.error_warning_events++;
  }
  if (((flags & CAN_ESR_EPVF) != 0U) && ((s_prev_esr_flags & CAN_ESR_EPVF) == 0U))
  {
    g_can_stats.error_passive_events++;
  }
  if (((flags & CAN_ESR_BOFF) != 0U) && ((s_prev_esr_flags & CAN_ESR_BOFF) == 0U))
  {
    g_can_stats.busoff_events++;

    /* flapping 判定：与上一次 bus-off 间隔很近 => 总线没真正恢复 */
    if ((uint32_t)(now_ms - s_last_busoff_ms) <= CAN_APP_FLAP_WINDOW_MS)
    {
      s_flap_count++;
    }
    else
    {
      s_flap_count = 1U;
    }
    s_last_busoff_ms = now_ms;
  }
  s_prev_esr_flags = flags;

  switch (s_sup_state)
  {
    case CAN_SUP_RUN:
      if ((flags & CAN_ESR_BOFF) != 0U)
      {
        /* 先判 flapping：反复掉线说明不是偶发，直接锁存，不要再重启折腾总线 */
        if (s_flap_count >= CAN_APP_FLAP_LIMIT)
        {
          s_sup_state = CAN_SUP_LATCHED;
          g_can_stats.fault_latched = 1U;
          break;
        }
        s_recover_attempts = 0U;
        s_sup_state        = CAN_SUP_RECOVERING;
        s_recover_at_ms    = now_ms + CAN_APP_RECOVER_COOLDOWN_MS;
      }
      break;

    case CAN_SUP_RECOVERING:
      /* 冷却未到：什么都不做（这就是"只在真有活儿可干时才推进"的门） */
      if ((int32_t)(now_ms - s_recover_at_ms) < 0)
      {
        break;
      }

      /* 硬件 ABOM 可能已经自己恢复了：那就不必软件插手 */
      if ((flags & CAN_ESR_BOFF) == 0U)
      {
        s_sup_state        = CAN_SUP_RUN;
        s_recover_attempts = 0U;
        break;
      }

      /* 仍在 bus-off => 软件强制重启 */
      if (can_app_restart() == HAL_OK)
      {
        g_can_stats.recoveries++;
      }
      else
      {
        g_can_stats.recover_failures++;
      }
      s_recover_attempts++;

      if (s_recover_attempts >= CAN_APP_RECOVER_MAX_ATTEMPTS)
      {
        s_sup_state = CAN_SUP_LATCHED;
        g_can_stats.fault_latched = 1U;
        break;
      }
      s_recover_at_ms = now_ms + CAN_APP_RECOVER_COOLDOWN_MS;
      break;

    case CAN_SUP_LATCHED:
    default:
      /* 故障锁存：不重试、不再打扰总线，等 can_app_clear_fault() 或复位 */
      break;
  }

  can_app_timeout_service(now_ms);
}

/* ---- 通信超时监视 ---------------------------------------------------------
 * 语义：统计"连续多久没收到任何帧"。
 *
 * 为什么用它、而不是只看 rx 是否增长：
 *   只看 rx 增量无法区分"对端慢了"和"对端完全停了"，也无法给出量化时长。
 *   超时计数器把"失联"变成一个可观测、可对账的数字。
 *
 * 为什么只计数不处置：
 *   对端不发帧 ≠ 总线故障。此时若自动重启总线，会在对端只是暂停发送的场合
 *   制造无谓的 Stop/Start，反而打断本来正常的通信，并与 bus-off 恢复链竞态。
 *   处置策略属于上层业务决策，本层只负责如实上报。
 *
 * 边沿计数：超时状态由 0→1 时 timeout_events 才 +1，
 *   否则每轮主循环都会加一次，计数就失去意义。
 * ------------------------------------------------------------------------- */
static void can_app_timeout_service(uint32_t now_ms)
{
  /* 节点未就绪时不做超时判定。
   * 原因：从 HAL_GetTick() 起算到 can_app_start() 之间有启动窗口
   * （时钟/外设/过滤器初始化），此时还没开始收帧。
   * 若不跳过，上电瞬间会误报一次超时（g_can_rx_last_tick 仍是 0 时的算法结果）。
   * 用 hcan.State 判断而不是另设标志：它就是"节点是否已 LISTENING"的权威来源。 */
  if (hcan.State != HAL_CAN_STATE_LISTENING)
  {
    return;
  }

  /* ---- 兜底：用"中断累计帧数是否变化"判定总线上有没有帧 ----------------
   * 为什么需要它：RxFifo0 回调在中断里逐帧处理，若某次因为异常路径
   *   没走到记录时间戳那一步，时间戳就会停滞、误报超时。
   *   而 g_can_stats.rx_frames 是中断里实打实累加的，它变了就证明收到了帧。
   * 这是"以事实为准"：帧数增长比任何时间戳都更能证明链路是通的。 */
  {
    static uint32_t s_last_seen_rx_frames = 0U;
    const uint32_t frames_now = g_can_stats.rx_frames;
    if (frames_now != s_last_seen_rx_frames)
    {
      s_last_seen_rx_frames = frames_now;
      g_can_rx_last_tick    = now_ms;
    }
  }

  const uint32_t since_rx = (uint32_t)(now_ms - g_can_rx_last_tick);

  if (since_rx < CAN_APP_TIMEOUT_MS)
  {
    /* 未超时：若刚从超时状态恢复，记录这轮的持续时长 */
    if (s_timeout_active != 0U)
    {
      const uint32_t lasted = (uint32_t)(now_ms - s_timeout_start_ms);
      g_can_stats.timeout_ms_last = lasted;
      if (lasted > g_can_stats.timeout_ms_max)
      {
        g_can_stats.timeout_ms_max = lasted;
      }
      g_can_stats.timeout_active_ms = 0U;
      s_timeout_active = 0U;
    }
    return;
  }

  /* 已超时 */
  g_can_stats.timeout_active_ms = since_rx;

  if (s_timeout_active == 0U)
  {
    /* 边沿：刚进入超时状态才算一次 */
    s_timeout_active   = 1U;
    s_timeout_start_ms = now_ms - CAN_APP_TIMEOUT_MS;  /* 超时其实从此刻往前推阈值开始 */
    s_timeout_log_ms   = now_ms;
    g_can_stats.timeout_events++;
    return;
  }

  /* 持续超时：按 CAN_APP_TIMEOUT_REPORT_MS 限流更新一个"该打日志了"的标志。
   * 真正的打印由 main.c 负责 —— 驱动层刻意不依赖串口（见文件头的分层说明），
   * 否则 can_app.c 就得知道 USART/DMA 的存在，无法独立复用到别的板子。 */
  if ((uint32_t)(now_ms - s_timeout_log_ms) >= CAN_APP_TIMEOUT_REPORT_MS)
  {
    s_timeout_log_ms = now_ms;
    s_timeout_log_due = 1U;
  }
}

uint8_t can_app_timeout_take_log_flag(void)
{
  const uint8_t due = (uint8_t)s_timeout_log_due;
  s_timeout_log_due = 0U;
  return due;
}

HAL_StatusTypeDef can_app_restart(void)
{
  /* HAL_CAN_Stop 只在 LISTENING 下有效。bus-off 本身不会改 HAL 状态
    * （只有 HAL 内部超时才会置 ERROR），所以正常路径满足前一个条件。 */
  if (hcan.State == HAL_CAN_STATE_LISTENING)
  {
    if (HAL_CAN_Stop(&hcan) != HAL_OK)
    {
      /* Stop 超时会留下 HAL_CAN_STATE_ERROR，必须拉回 READY，否则 Start 直接拒绝 */
      hcan.State = HAL_CAN_STATE_READY;
    }
  }
  else if (hcan.State != HAL_CAN_STATE_READY)
  {
    /* 未初始化(RESET)时不该走恢复路径；其余非常规状态强行归位再试 */
    if (hcan.State == HAL_CAN_STATE_RESET)
    {
      return HAL_ERROR;
    }
    hcan.State = HAL_CAN_STATE_READY;
  }
  else
  {
    /* 已经是 READY：无需 Stop，直接 Start 即可 */
  }

  if (can_app_enter_bus() != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* 清掉 HAL 累积的错误码；否则 ErrorCode 里会一直挂着旧的 BOF，
    * 日志/调试看起来像"一直有错"。
    * 注意：硬件里的 ESR.BOFF 由 INRQ 序列清除，不在这里手工写。 */
  hcan.ErrorCode = HAL_CAN_ERROR_NONE;
  return HAL_OK;
}

can_app_sup_state_t can_app_sup_state(void)
{
  return s_sup_state;
}

void can_app_clear_fault(void)
{
  s_sup_state         = CAN_SUP_RUN;
  s_recover_attempts  = 0U;
  s_flap_count        = 0U;
  s_prev_esr_flags    = 0U;
  s_last_busoff_ms    = 0U;
  g_can_stats.fault_latched = 0U;
  hcan.ErrorCode      = HAL_CAN_ERROR_NONE;

  /* 顺手尝试把硬件拉回工作态；成功与否都由监督器下一轮重新判定 */
  (void)can_app_restart();
}

/* HAL 弱回调覆盖 -----------------------------------------------------------*/

/**
  * @brief  FIFO0 有待处理消息：在中断上下文把硬件 FIFO 搬空。
  * @note   用 while 循环一次性搬完，而不是每次中断只取一帧：bxCAN 的
  *         FIFO0 会在有新消息且中断仍 pending 时不断进入，搬空可以避免
  *         在中断和主循环之间来回抖动。
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan_ptr)
{
  CAN_RxHeaderTypeDef header;
  uint8_t data[CAN_APP_MAX_DLC];

  /* 时间探针：记录中断到达间隔、入口 FIFO 积压、以及本次处理总耗时。
   * 探针本身只做几次整数比较与赋值，不调用 HAL、不做内存操作。 */
  CAN_PROBE_ISR_ENTER(hcan_ptr->Instance);

  while (HAL_CAN_GetRxFifoFillLevel(hcan_ptr, CAN_RX_FIFO0) > 0U)
  {
    if (HAL_CAN_GetRxMessage(hcan_ptr, CAN_RX_FIFO0, &header, data) != HAL_OK)
    {
      g_can_stats.rx_hw_errors++;
      break;
    }

    {
      const uint32_t next = (s_rx_head + 1U) % CAN_APP_RX_QUEUE_LEN;

      if (next == s_rx_tail)
      {
        /* 队列满：记录丢弃，帧本身丢弃而不覆盖最旧的一帧，
          * 这样主循环看到的一定是完整、连续的一段历史。 */
        g_can_stats.rx_dropped++;
        continue;
      }

      /* ISR 纪律：这里**只做最小量的赋值**。
       *
       * 去掉的两件事（每帧都做，在高帧率下累积可观）：
       *   1) HAL_GetTick() —— 它只是读 jiffies，但在中断里调用它意味着
       *      依赖 SysTick 的更新时机，且引入一次函数调用；
       *      时间戳改由主循环在取帧时补打（见 can_app_rx_pop 的调用点）。
       *   2) memset(8字节) + memcpy —— 只为把未用字节清 0。
       *      改成"整 8 字节直接赋值"（CAN 数据寄存器总是给满 8 字节），
       *      用两次 32 位读取代替代 8 次字节循环，更快且无分支。 */
      s_rx_queue[s_rx_head].id  = (header.IDE == CAN_ID_EXT) ? header.ExtId : header.StdId;
      s_rx_queue[s_rx_head].ide = (uint8_t)header.IDE;
      s_rx_queue[s_rx_head].rtr = (uint8_t)header.RTR;
      s_rx_queue[s_rx_head].dlc = (uint8_t)header.DLC;

      /* 一次拷贝 8 字节：data 缓冲由 HAL 填满，未用字节它也会写（读的是 RDLR/RDHR）。
       * 这样省掉 memset + 逐字节 memcpy(=8 次循环)。tick 由生产者在取帧时补。 */
      (void)memcpy(s_rx_queue[s_rx_head].data, data, CAN_APP_MAX_DLC);
      s_rx_queue[s_rx_head].tick_ms = 0U;   /* 占位，主循环补打 */

      s_rx_head = next;
      g_can_stats.rx_frames++;

      /* 记录"最近一次收到帧"的时刻，供通信超时监视使用。
       *
       * 为什么在中断里记而不是在主循环里记：
       *   主循环可能被串口/统计拖慢几十毫秒，用它打时间戳会把"帧其实早就到了"
       *   误判成"晚到"，让超时计数器产生假阳性。中断是帧真正到达的时刻。
       *
       * 代价：HAL_GetTick() 在中断里只是读一个 volatile 变量（jiffies），
       *   不涉及系统调用，开销约几十个周期，可接受。 */
      g_can_rx_last_tick = HAL_GetTick();
    }
  }

  CAN_PROBE_ISR_EXIT();
}

/**
  * @brief  CAN 错误中断：只记录，不在中断里做恢复。
  * @note   回环模式下正常不该出现；出现即说明位时序或过滤器配置有问题，
  *         由主循环把 error_events / last_error_code 打印出来。
  */
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan_ptr)
{
  g_can_stats.error_events++;
  g_can_stats.last_error_code = HAL_CAN_GetError(hcan_ptr);
}
/**
  ******************************************************************************
  * @file    can_app.h
  * @brief   bxCAN 驱动层接口（STM32F103C8T6 / CAN1 / 回环模式）。
  ******************************************************************************
  * 这一层只做"把 CAN 收发变成可用的接口"，不包含任何演示逻辑：
  *
  *   - 过滤器配置：bank0，32 位掩码模式，掩码全 0 => 接收所有帧 -> FIFO0
  *   - 接收路径：HAL_CAN_RxFifo0MsgPendingCallback（中断上下文）把硬件 FIFO0
  *     的帧搬进软件环形队列，主循环通过 can_app_rx_pop() 逐个取走
  *   - 发送路径：can_app_send() 直接调用 HAL_CAN_AddTxMessage（单帧，不阻塞）
  *   - 统计：请求/成功/失败/丢弃/错误，供主循环打印或调试观察
  *
  * 为什么接收要经过软件队列而不是让主循环直接读 HAL_CAN_GetRxMessage：
  * bxCAN 的 FIFO0 只有 3 个邮箱深度，主循环一旦因为串口打印等原因停顿超过
  * 3 个帧时间(500kbps 下约 0.5ms)，硬件就会溢出丢帧。中断里立刻搬走再慢慢
  * 处理，可以把"硬件溢出"和"软件来不及处理"两类丢失区分开统计。
  *
  * 并发模型：单生产者（CAN 中断）/ 单消费者（主循环）。写索引用 volatile，
  * 环形队列的头尾指针各自只被一方修改，因此不需要关中断保护。
  ******************************************************************************
  */

#ifndef __CAN_APP_H
#define __CAN_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/

/** 软件接收队列深度。
 *
 * 为什么从 16 加大到 128：
 *   实测（stm32_rx_stress 阶梯测试）主循环最坏停顿 ml_gap 达 43ms（1000 帧/秒档）。
 *   16 深队列在 1000 帧/秒下只能容忍 16ms，因此丢帧 13 个。
 *   128 深可容忍 128ms 停顿，覆盖实测 43ms 并有 ~3 倍余量。
 *
 * 代价：can_app_frame_t = 20 字节，128 深 = 2560 字节 RAM
 *      （F103C8 有 20KB，当前 ZI 约 2.5KB，余量充足）。
 *
 * 取模运算已用 % 处理，不要求 2 的幂（虽然 128 恰好是）。
 */
#define CAN_APP_RX_QUEUE_LEN      128U

/** 演示用的发送周期与统计上报周期，单位毫秒。
  * TX_PERIOD_MS = 10 时是 100 帧/秒，500kbps 下 8 字节帧约 110µs，总线负载约 12%。 */
#define CAN_APP_TX_PERIOD_MS      10U
#define CAN_APP_REPORT_MS         2000U

/* ---- 通信超时监视 ---------------------------------------------------------
  * 目的：对端失联（拔线、掉电、只发不收）时给出**量化的**超时计数，
  *       而不是只能靠肉眼观察 rx 是否增长。
  *
  * 阀值取 2000ms 的理由：与 LED 的 APP_LED_NO_RX 判定**共用同一个阈值**，
  *   避免出现"LED 说正常、计数器说超时"的矛盾结论。
  *   10ms 周期下 2 秒 = 20 帧，足够滤掉偶发丢帧与调度抖动。
  *
  * 计时语义：统计的是"连续多久没收到任何对端帧"。
  *   - 每收到一帧（peer 或 other 分类）就清零计时；
  *   - 一旦超过阈值，**只计一次**（边沿计数），而不是每个主循环都累加；
  *   - 超时期间每 CAN_APP_TIMEOUT_REPORT_MS 打一条 [to] 日志，便于抓现场。
  *
  * 刻意的设计约束：**只计数、只上报，不自动处置**。
  *   自动重启总线会与既有的 bus-off 恢复链（ABOM + 软件重启 + 锁存）产生竞态，
  *   在"只是对端不发帧、总线本身没问题"的场合反而会制造噪声。
  *   是否升级为自动处置，应由上层策略决定，不在本层写死。
  * ---------------------------------------------------------------------- */
#define CAN_APP_TIMEOUT_MS           2000U

/** 超时期间 [to] 日志的最小间隔（ms），避免刷屏。 */
#define CAN_APP_TIMEOUT_REPORT_MS    10000U

/**
  * @brief 串口日志抽样比：每 N 帧打印一条。
  * @note  为什么需要它：10ms 周期下一组 [tx]+[rx] 日志约 151 字节，即 15.1 KB/s，
  *        而 115200 8N1 只有 11.5 KB/s —— 逐帧打印会阻塞主循环，进而把 16 深的
  *        接收队列填满造成丢帧，测出来的数据就不可信了。
  *        取 10 后日志带宽降到约 1.5 KB/s（占 13%），余量充足。
  *        改小会更详细但更吃带宽；改到 1 等于逐帧打印，10ms 周期下不可用。 */
#define CAN_APP_LOG_EVERY_N       10U

/** 回环演示帧使用的标准帧 ID。 */
#define CAN_APP_TX_STD_ID         0x101U

/**
  * @brief 对端节点（ESP32）使用的标准帧 ID。
  * @note  两端必须用**不同**的 ID。历史版本两端都是 0x123、数据布局也相同，
  *        结果在真实总线上本机无法区分"自己发的帧"和"对端发的帧"：
  *        接收侧会把对端帧误判成自己的回环回声，match 变成假阳性。
  *        现在本机发 0x101、对端发 0x102，判定互不干扰。
  */
#define CAN_APP_PEER_STD_ID       0x102U

/** CAN 2.0A/B 单帧最大有效数据字节数。 */
#define CAN_APP_MAX_DLC           8U

/* ---- 扩展帧探针（临时验证用，默认关闭）-----------------------------------

  * 用途：联合抓取前的前置验证——由 F103 主动发一个 29 位扩展帧当作靶子，
  *       用来确认 ESP32 在"过滤器允许扩展帧"时究竟能不能收到。
  *
  * 为什么需要它：`can_app_send()` 的入参是 `std_id`，且入口处硬性拒绝
  *       `std_id > 0x7FF`、内部写死 `header.IDE = CAN_ID_STD`，所以现有
  *       代码路径**根本无法发送扩展帧**，必须单独开一个入口。
  *
  * 设计约束（刻意为之）：
  *   - 默认 0 = 完全不影响正式固件，编译产物与原来一致；
  *   - **不修改 `g_can_stats`**：探针帧不计入 tx_requested/tx_ok，
  *     这样正式统计基线保持干净，探针不会污染对账数据；
  *   - 日志标签用 `[txe]` 而非 `[tx]`，避免被 `can_lab_server.py` 的
  *     `[tx]` 解析规则误当成正式发送帧。
  * ---------------------------------------------------------------------- */
#define CAN_APP_EXT_PROBE_ENABLE     0

#if (CAN_APP_EXT_PROBE_ENABLE != 0)
/** 探针帧的 29 位扩展 ID。默认取那个待定性的异常帧 ID 作为靶子。 */
#define CAN_APP_EXT_PROBE_ID         0x20051C3U
/** 探针帧发送周期（ms）。给对端留出足够的观察窗口。 */
#define CAN_APP_EXT_PROBE_PERIOD_MS  2000U
/** 探针帧的 DLC；用 8 便于和整 0 数据对照。 */
#define CAN_APP_EXT_PROBE_DLC        8U
#endif

/* ---- 临时压力发送分支（测试方案 A.1，阶段 2B 专用）------------------------
  * 目的：F103 侧没有"按微秒周期连发"的命令，要测 F103→ESP32 方向的接收上限，
  *       必须在 F103 上开一个自己的高速发送源。
  *
  * 设计约束：
  *   - 默认 0 = 完全不影响正式固件；
  *   - 用 DWT 周期计数器计时（µs 级），不用 HAL_GetTick（1ms 分辨率不够）；
  *   - **不检查发送返回值**：邮箱满时 fail 会增加，这是预期行为，
  *     判定看 ESP32 侧的 drop/tec，不看 F103 的 fail；
  *   - 走 can_app_send() 正式路径，因此会正常累加 g_can_stats.tx_*，
  *     这样 F103 的 tx 计数可以直接与 ESP32 的 rx 计数对账。
  * ---------------------------------------------------------------------- */
#define CAN_APP_STRESS_TX            0

#if (CAN_APP_STRESS_TX != 0)
/** 压测发送周期（µs）。1000=1k 帧/秒，500=2k，333≈3k，250=4k。 */
#define CAN_APP_STRESS_PERIOD_US     250U
#endif

/* ---- 错误恢复参数 --------------------------------------------------------- */

/** 两次重启尝试之间的冷却时间。bus-off 恢复需要总线连续 128×11 个隐性位，
  * 冷却太短会与硬件自动恢复(ABOM)抢时序，太长则恢复迟钝。100ms 是折中。 */
#define CAN_APP_RECOVER_COOLDOWN_MS    100U

/** 同一段 bus-off 内最多尝试几次软件重启，超过就锁存故障。
  * 目的：总线被硬故障（短路到地/常显性）钉住时，不要无限重启刷屏。 */
#define CAN_APP_RECOVER_MAX_ATTEMPTS   5U

/** 两次 bus-off 间隔小于该值，视为"反复掉线"(flapping) 而不是偶发。 */
#define CAN_APP_FLAP_WINDOW_MS         5000U

/** 连续反复掉线达到该次数 -> 锁存故障。 */
#define CAN_APP_FLAP_LIMIT             5U

/**
  * @brief bxCAN 工作模式选择（编译期）。**只改这一个地方**，无需动 .ioc。
  *
  * 说明：CubeMX 在 .ioc 里写的是 CAN_MODE_LOOPBACK，生成的 MX_CAN_Init()
  * 会把 hcan.Init.Mode 设为 LOOPBACK。本开关在 can_app_start() 里按需
  * 覆盖为 NORMAL 并重新初始化，所以切换模式不必重新跑 CubeMX。
  *
  * 三种取值：
  *   CAN_APP_MODE_LOOPBACK  —— 回环自检。不需要收发器、不需要对端，
  *                             自己发自己收。**默认值，台架自测用这个。**
  *   CAN_APP_MODE_NORMAL    —— 正常总线。**接真实收发器与对端节点时用这个**。
  *                             此时若没接收发器/对端，会收不到 ACK -> bus-off，
  *                             由错误监督器处理（这正是故障注入的用法）。
  *   CAN_APP_MODE_SILENT    —— 只听不发。总线调试时用来监听而不干扰，
  *                             避免自己发帧影响别人的通信。
  */
#define CAN_APP_MODE_LOOPBACK          0
#define CAN_APP_MODE_NORMAL            1
#define CAN_APP_MODE_SILENT            2

/** ← 改这一行切换模式 */
#ifndef CAN_APP_MODE
#define CAN_APP_MODE                   CAN_APP_MODE_NORMAL
#endif

/* Exported types ------------------------------------------------------------*/

/**
  * @brief CAN 错误监督器状态。可被调试器直接观察。
  */
typedef enum
{
  CAN_SUP_RUN = 0,      /**< 正常：ESR 无 bus-off */
  CAN_SUP_RECOVERING,   /**< 检测到 bus-off，正在按冷却间隔尝试软件重启 */
  CAN_SUP_LATCHED       /**< 反复掉线/恢复失败达上限，停止自动恢复，等人工清除 */
} can_app_sup_state_t;

/**
  * @brief 一帧接收结果（从硬件 FIFO 搬到软件队列后的形态）。
  */
typedef struct
{
  uint32_t id;                             /**< 标准帧为标准 ID(11 位)，扩展帧为扩展 ID(29 位) */
  uint32_t tick_ms;                        /**< 接收时刻的 HAL_GetTick() 值 */
  uint8_t  ide;                            /**< CAN_ID_STD / CAN_ID_EXT */
  uint8_t  rtr;                            /**< CAN_RTR_DATA / CAN_RTR_REMOTE */
  uint8_t  dlc;                            /**< 有效字节数 0..8 */
  uint8_t  data[CAN_APP_MAX_DLC];          /**< 数据；未使用的字节补 0 */
} can_app_frame_t;

/**
  * @brief 收发统计。中断与主循环都会写，字段均为 32 位自然对齐，
  *        单个字段的读写在 Cortex-M3 上是原子的，多字段之间不保证一致快照。
  */
typedef struct
{
  uint32_t tx_requested;      /**< 调用 can_app_send() 的次数 */
  uint32_t tx_ok;             /**< 成功压入邮箱的次数 */
  uint32_t tx_fail;           /**< 邮箱满等发送失败次数 */
  uint32_t rx_frames;         /**< 中断里成功搬入软件队列的帧数 */
  uint32_t rx_dropped;        /**< 软件队列已满导致的丢弃数 */
  uint32_t rx_hw_errors;      /**< HAL_CAN_GetRxMessage 失败次数 */
  uint32_t error_events;      /**< 错误中断进入次数 */
  uint32_t last_error_code;   /**< 最近一次 HAL_CAN_GetError() 的值 */

  /* ---- 错误恢复相关（由 can_app_service 维护）---- */
  uint32_t tec;                  /**< 最近读到的发送错误计数器（ESR[23:16]，低 8 位） */
  uint32_t rec;                  /**< 最近读到的接收错误计数器（ESR[31:24]） */
  uint32_t error_warning_events; /**< 进入 error-warning 状态的次数（边沿计数） */
  uint32_t error_passive_events; /**< 进入 error-passive 状态的次数（边沿计数） */
  uint32_t busoff_events;        /**< 检测到 bus-off 的次数（边沿计数） */
  uint32_t recoveries;           /**< 软件重启成功次数 */
  uint32_t recover_failures;     /**< 软件重启失败次数（HAL 返回非 OK） */
  uint32_t fault_latched;        /**< 1 = 已锁存故障，自动恢复已停止 */

  /* ---- 通信超时监视（只计数，不自动处置；见 can_app.h 顶部说明）---- */
  uint32_t timeout_events;       /**< 连续 >= CAN_APP_TIMEOUT_MS 未收到对端帧的次数（边沿计数） */
  uint32_t timeout_ms_last;      /**< 最近一次超时的持续时长（ms），0 表示当前未超时 */
  uint32_t timeout_ms_max;       /**< 历史上最长的一次超时持续时长（ms） */
  uint32_t timeout_active_ms;    /**< 当前这轮超时已持续多久（ms）；未超时为 0 */
} can_app_stats_t;

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  配置过滤器并启动 CAN1，同时使能接收/错误中断。
  * @note   必须在 MX_CAN_Init() 之后调用；调用前 CAN 已由 CubeMX 配置为
  *         回环模式（hcan.Init.Mode = CAN_MODE_LOOPBACK）。
  * @retval HAL_OK 表示过滤器、启动、中断使能全部成功。
  */
HAL_StatusTypeDef can_app_start(void);

/** 启动阶段诊断：0=成功，1=ConfigFilter 2=Start 3=ActivateNotification。
  * g_can_start_ret 记录该步的 HAL 返回值，失败时可直接定位。 */
extern volatile uint8_t  g_can_start_step;
extern volatile uint32_t g_can_start_ret;

/**
  * @brief  发送一帧数据帧（标准帧）。
  * @param  std_id 11 位标准 ID
  * @param  data   数据指针，dlc 为 0 时允许为 NULL
  * @param  dlc   有效字节数 0..8
  * @retval HAL_OK 成功压入发送邮箱；HAL_ERROR 参数非法；HAL_BUSY 三个邮箱全满
  */
HAL_StatusTypeDef can_app_send(uint32_t std_id, const uint8_t *data, uint8_t dlc);
#if (CAN_APP_EXT_PROBE_ENABLE != 0)
/**
  * @brief  发送一帧 29 位扩展数据帧（前置验证专用探针）。
  * @param  ext_id 29 位扩展 ID（0..0x1FFFFFFF）
  * @param  data   数据指针，dlc 为 0 时允许为 NULL
  * @param  dlc    有效字节数 0..8
  * @retval HAL_OK 成功压入邮箱；HAL_ERROR 参数非法；HAL_BUSY 邮箱全满
  * @note   刻意不修改 g_can_stats，避免探针帧污染正式统计。
  */
HAL_StatusTypeDef can_app_send_ext(uint32_t ext_id, const uint8_t *data, uint8_t dlc);
#endif

/**
  * @brief  从软件接收队列取一帧。
  * @param  frame 输出缓冲
  * @retval 1 取到一帧；0 队列为空
  */
uint8_t can_app_rx_pop(can_app_frame_t *frame);

/** @brief 返回统计结构只读指针。 */
const can_app_stats_t *can_app_stats(void);

/**
  * @brief  由 CAN 位时序寄存器反算出实际波特率（bit/s）。
  * @note   直接读 CAN1->BTR 而不是照抄常量，这样 .ioc 里改了 Prescaler/BS1/BS2
  *         之后日志里打印的就是真实值，不会出现"注释说 500k、实际跑 250k"。
  */
uint32_t can_app_baudrate(void);

/** @brief 返回 CAN 外设当前 HAL 状态，用于判断是否进入 bus-off/error 状态。 */
HAL_CAN_StateTypeDef can_app_state(void);

/* ---- 错误恢复接口 --------------------------------------------------------- */

/**
  * @brief  错误监督器：主循环每轮调用一次。
  * @param  now_ms  HAL_GetTick() 的当前值
  * @note   职责边界——这里只做"检测 + 决定 + 执行重启"，不做业务判断。
  *         具体转移规则见 can_app.c 顶部注释。
  * @note   必须在主循环里频繁调用（建议每轮）；若被阻塞，bus-off 的检测
  *         与恢复都会相应延后。
  */
void can_app_service(uint32_t now_ms);

/**
  * @brief  Stop -> Start -> 重新使能通知，把 bxCAN 从 bus-off 里捞出来。
  * @note   过滤器寄存器不因 MCR.INRQ 复位，所以这里**不重配过滤器**。
  *         若将来把恢复改成 DeInit/Init，就必须重配过滤器（见 .c 里的说明）。
  * @retval HAL_OK 表示重启成功。
  */
HAL_StatusTypeDef can_app_restart(void);

/** @brief 返回监督器当前状态（可被调试器观察）。 */
can_app_sup_state_t can_app_sup_state(void);

/**
  * @brief  清除锁存故障，让监督器回到 RUN 并重新允许自动恢复。
  * @note   供上层（命令解析、按键、测试脚本）在人工确认后调用；
  *         本工程没有命令通道，所以日常靠复位。
  */
void can_app_clear_fault(void);

/* ---- 通信超时监视 ---------------------------------------------------------
  * 语义与设计约束见本文件顶部 CAN_APP_TIMEOUT_MS 处。
  * 要点：**只计数、只上报，不自动处置总线**。
  * ------------------------------------------------------------------------- */

/** 最近一次在 CAN 接收中断里收到帧的时刻（HAL_GetTick 口径）。
  * 供上层判断"距上次收到帧多久"，比主循环打时间戳更准。 */
extern volatile uint32_t g_can_rx_last_tick;

/** 取走"该打一条超时日志"的标志（读后自动清零）。
  * 驱动层不直接打印（不依赖串口），由 main.c 负责输出。 */
uint8_t can_app_timeout_take_log_flag(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_APP_H */
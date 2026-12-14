# f103_can_loopback — STM32F103 bxCAN 通信与压力测试

> STM32F103C8T6 + bxCAN，500 kbit/s；回环自检 → 真实总线联调 → 双节点压测。

## 功能

- **CAN 收发**：位时序配置（Prescaler 9 / BS1 5tq / BS2 2tq → 500 kbit/s，采样点 75%）、验收滤波器、发送邮箱与接收 FIFO 完整链路；波特率由读回 BTR 寄存器反算校验。
- **中断 + 环形队列**：硬件 FIFO 仅 3 级，接收中断内一次性搬空入 128 深软件环形队列；队列满时丢弃新帧并单独计数，区分「硬件溢出」与「软件丢弃」。
- **回环自检**：Loopback 模式不接外部电路，先跑通整套收发路径。
- **对端互联**：经 SN65HVD230 收发器与 ESP32（`esp32_can_lab`）双向收发互通。
- **压测与优化**：阶梯压测稳定接收 4000 帧/秒（约 88.8% 总线负载）零丢帧；定位瓶颈为阻塞式串口日志，改 USART1 + DMA 双缓冲后主循环最坏停顿由 721 ms 降至 356 µs。

## 目录

| 路径 | 说明 |
|---|---|
| `Src/` `Inc/` | 应用与驱动源码（can_app / can_probe / main 等） |
| `Drivers/` `Middlewares/` | STM32 HAL 与 CMSIS（STM32CubeMX 生成） |
| `MDK-ARM/` | Keil MDK 工程（`.uvprojx`）与启动文件 |
| `tools/` | 压测与烧录脚本（PowerShell） |
| `测试方案.md` | 测试设计与验收口径 |
| `测试报告_双节点联调.md` | 双节点联调实测报告（含原始数据） |
| `过程记录.md` | 开发过程、坑与修复 |

## 相关工程

- ESP32 对端：`https://github.com/windnight123/esp32_can_lab`
- 自行车监看系统：`https://github.com/windnight123/f103_bicycle`

## 说明

本文档为仓库导览；详细设计、接线与实测数据见同目录 `说明.md` 与 `过程记录.md`。

> 实测日志（`.artifacts\` 下 2026-11-04 的多轮压测记录）未纳入本仓库。
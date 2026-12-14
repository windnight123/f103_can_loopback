# flash.ps1 — 用 ST-LINK_CLI 烧录 f103_can_loopback 并自动复位运行
#
# 为什么不用 UV4 -f：
#   `UV4.exe -f` 只做 Erase/Program/Verify，**不执行 Reset and Run**
#   （虽然 uvoptx 里 -FO7 的 bit0 已置位、sRunDeb=1，headless 的 -f 路径也不走它），
#   所以每次烧完都要手动按 RST，反复调试时很烦。
#   ST-LINK_CLI 的 -Run 能在编程+校验后直接把内核跑起来，实测可靠。
#
# 用法:
#   .\flash.ps1                    # 烧 MDK 输出的 hex，烧完自动运行
#   .\flash.ps1 -Hex <其它.hex 路径>
#   .\flash.ps1 -NoRun             # 只烧不跑（需要自己按 RST 时）
#   .\flash.ps1 -Erase             # 先全片擦除（改时钟/选项字节后建议用）
#
# 退出码 0 表示编程、校验、运行全部成功。

param(
    [string]$Hex = '',
    [switch]$NoRun,
    [switch]$Erase,
    [string]$StLinkCli = 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe'
)

$ErrorActionPreference = 'Stop'

$proj = Split-Path $PSScriptRoot -Parent
if (-not $Hex) {
    $Hex = Join-Path $proj 'MDK-ARM\f103_can_loopback\f103_can_loopback.hex'
}

if (-not (Test-Path $StLinkCli)) { throw "找不到 ST-LINK_CLI: $StLinkCli" }
if (-not (Test-Path $Hex))       { throw "找不到固件 hex: $Hex" }

$hexItem = Get-Item $Hex
$sha = (Get-FileHash $Hex -Algorithm SHA256).Hash.ToLower()
Write-Host "固件: $($hexItem.FullName)"
Write-Host "  大小: $($hexItem.Length) 字节"
Write-Host "  sha256: $sha"
Write-Host ""

# -c SWD UR : SWD 模式 + connect under reset（更可靠，避免目标在跑时连不上）
# -ME       : 全片擦除（可选）
# -P <file> : 编程
# -V        : 编程后校验
# -Rst -Run : 系统复位并运行应用
$args = @('-c', 'SWD', 'UR', '-Q')
if ($Erase) { $args += '-ME' }
$args += @('-P', $Hex, '-V')
if (-not $NoRun) { $args += @('-Rst', '-Run') }

Write-Host "执行: ST-LINK_CLI $($args -join ' ')"
Write-Host ""

& $StLinkCli @args 2>&1 | ForEach-Object { Write-Host $_ }

if ($LASTEXITCODE -ne 0) {
    Write-Host ""
    Write-Host "烧录失败。常见原因：" -ForegroundColor Yellow
    Write-Host "  - 目标未连接/供电不足：检查 SWDIO/SWCLK/GND/3V3"
    Write-Host "  - 设备被占用：关掉 Keil 调试会话或占用 ST-Link 的软件"
    Write-Host "  - 芯片处于低功耗或读保护：试 -Erase 或 -c SWD UR"
    throw "ST-LINK_CLI 失败 (exit $LASTEXITCODE)"
}

Write-Host ""
Write-Host "烧录完成$(if (-not $NoRun) { '，已复位运行' })。" -ForegroundColor Green

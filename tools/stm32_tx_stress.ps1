# stm32_tx_stress.ps1 — 测 STM32 → ESP32 方向（F103 施压，ESP32 接收）
#
# 与 stm32_rx_stress.ps1 互为镜像：那个测"F103 能收多快"，这个测"ESP32 能收多快"。
#
# 为什么需要专门的脚本：
#   F103 没有"按微秒周期连发"的串口命令（它没有命令通道，参数都是编译期宏）。
#   所以每一档都要改 CAN_APP_STRESS_PERIOD_US 宏 → 重新编译 → 烧录 → 采集，
#   手工会漏步骤（尤其"改宏后忘了 -b 重编译、只 -f 烧了旧 axf"这个经典坑）。
#
# 判定 PASS（全部满足）：
#   drop 增量 == 0、tec == 0、state == RUN、实收与目标偏差 <= 2%
#
# 用法:
#   .\stm32_tx_stress.ps1                          # 默认 1000/500/333/250 us 四档
#   .\stm32_tx_stress.ps1 -PeriodUs 1000,500 -Seconds 10

param(
    [int[]]$PeriodUs = @(1000, 500, 333, 250),
    [int]$Seconds = 10,
    [string]$EspPort = 'COM4',
    # ESP32 侧应保持的波特率。必须在每档清场后重新设置：
    # 别的脚本(如 stm32_rx_stress.ps1)收尾会把 ESP32 重置回 500k，
    # 若这里不重新设定，两端波特率不匹配 -> TEC 升到 128 -> LATCHED，
    # 四档全部收 0 帧（实测踩过）。0 表示不主动改波特率。
    [int]$EspRate = 0
)

$ErrorActionPreference = 'Stop'

$projRoot = Split-Path $PSScriptRoot -Parent
$hdr      = Join-Path $projRoot 'Inc\can_app.h'
$uv4      = 'D:\keil543\UV4\UV4.exe'
$cli      = 'C:\Program Files (x86)\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe'
$csv      = Join-Path $projRoot 'MDK-ARM\tx_stress.csv'

function Open-Port([string]$n) {
    $p = New-Object System.IO.Ports.SerialPort $n,115200,'None',8,'One'
    $p.ReadTimeout = 100; $p.Open(); $p.DiscardInBuffer(); return $p
}
function Send-Esp($port, [string]$cmd, [int]$wait = 600) {
    $port.Write("$cmd`r`n"); Start-Sleep -Milliseconds $wait; return $port.ReadExisting()
}
function KV([string]$line, [string]$key) {
    $m = [regex]::Match($line, "$key=(\d+)")
    if ($m.Success) { return [int64]$m.Groups[1].Value }
    return $null
}

# --- 设置 F103 压测周期宏并重编译烧录 -------------------------------
function Set-F103Period([int]$us) {
    $t = Get-Content $hdr -Raw
    # ⚠ 必须同时把开关打开：上一轮收尾会把 CAN_APP_STRESS_TX 置回 0，
    #   本函数若只改周期不改开关，烧进去的是"无压测分支"固件，
    #   现象是对端只收到 100 帧/秒（纯周期帧）、fifo_pk=0 —— 实测踩过。
    $t = $t -replace '(?m)^#define CAN_APP_STRESS_TX\s+\d+', '#define CAN_APP_STRESS_TX            1'
    $t = $t -replace '(?m)^#define CAN_APP_STRESS_PERIOD_US\s+\d+U', "#define CAN_APP_STRESS_PERIOD_US     ${us}U"
    Set-Content $hdr $t -NoNewline

    $log = Join-Path $projRoot ("MDK-ARM\rebuild_tx_{0}.log" -f $us)
    if (Test-Path $log) { Remove-Item $log -Force }
    Start-Process -FilePath $uv4 -Wait -ArgumentList @(
        '-b', (Join-Path $projRoot 'MDK-ARM\f103_can_loopback.uvprojx'),
        '-t','f103_can_loopback','-j0','-r','-o',$log) | Out-Null
    Start-Sleep -Milliseconds 400

    $tail = Get-Content $log -Tail 4
    if (-not ($tail -match '0 Error\(s\), 0 Warning\(s\)')) {
        throw "编译失败，见 $log`n$($tail -join "`n")"
    }
    # 烧录（flash.ps1 自动 -Rst -Run）
    & (Join-Path $PSScriptRoot 'flash.ps1') *> $null
}

Write-Host "=== STM32 → ESP32 反向压测 ===" -ForegroundColor Cyan
Write-Host "施压方: F103 (DWT 微秒周期)  接收方: ESP32"
Write-Host "档位: $(($PeriodUs | ForEach-Object { "${_}us" }) -join ', ') | 每档 ${Seconds}s"
Write-Host ""

$rows = @()

foreach ($us in $PeriodUs) {
    $fps = 1000000.0 / $us
    # ⚠ 目标帧率必须把正式 10ms 周期帧算进去：压测分支与正式发送**并存**，
    #   F103 总发送 = 压测帧 + 100 帧/秒。实测 1000us 档收 1100.1 fps
    #   （=1000+100，drop=0），若只按 1000 算会误判成"偏差 10% FAIL"。
    $fpsTotal = $fps + 100.0
    $load = $fpsTotal * 222.0 / 10000.0
    Write-Host ("--- 目标 {0:N0} 帧/秒 (压测 {1:N0} + 周期 100, 周期 {2}us, 负载约 {3:N1}%) ---" -f $fpsTotal,$fps,$us,$load) -ForegroundColor Yellow

    Set-F103Period $us
    Start-Sleep -Seconds 2          # 等 F103 起来、ESP32 从总线扰动中恢复

    $sp = Open-Port $EspPort
    [void](Send-Esp $sp 'v0' 300)   # 停掉 ESP32 自己的高速发送源
    # ⚠ 必须先确认/重设波特率再清故障：别的脚本收尾可能已把 ESP32 拉回 500k，
    #   而 F103 侧此时跑的是 1M 固件。两端不匹配 -> TEC 升到 128 -> LATCHED，
    #   现象是四档全部"收 0 帧、tec=128、state=LATCHED"（实测踩过）。
    if ($EspRate -gt 0) { [void](Send-Esp $sp "b$EspRate" 1200) }
    [void](Send-Esp $sp 'c' 700)    # 清故障锁存
    [void](Send-Esp $sp 'r' 400)    # 清统计（在 F103 已开始发之后）
    $sp.Close()

    # 采集 ESP32 侧
    $sp = Open-Port $EspPort
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $tm = ''
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        try {
            if ($sp.BytesToRead -gt 0) {
                $b = New-Object byte[] $sp.BytesToRead
                [void]$sp.Read($b,0,$b.Length)
                $tm += [Text.Encoding]::ASCII.GetString($b)
            }
        } catch {}
        Start-Sleep -Milliseconds 5
        if ($tm.Length -gt 100000) { $tm = $tm.Substring($tm.Length-60000) }
    }
    $sp.Close()

    $statLines = @(($tm -split "`r?`n") | Where-Object { $_ -match '\[stat\]' } | ForEach-Object { $_.Trim() })
    if ($statLines.Count -lt 2) {
        Write-Host "  采集失败: stat 行不足 ($($statLines.Count))" -ForegroundColor Red
        $rows += [pscustomobject]@{ PeriodUs=$us; Fps=[math]::Round($fps,0); Result='NO-STAT' }
        continue
    }

    $first = $statLines[0]; $last = $statLines[-1]
    $rx1 = KV $first 'rx';   $rx2 = KV $last 'rx'
    $dr1 = KV $first 'drop'; $dr2 = KV $last 'drop'
    $tec = KV $last 'tec'
    $fifo = KV $last 'fifo_pk'
    $isrGap = KV $last 'isr_gap'
    $isrCost = KV $last 'isr_cost'
    $state = if ($last -match 'state=(\w+)') { $matches[1] } else { '?' }

    $win = ($statLines.Count - 1) * 2
    $rxRate = ($rx2 - $rx1) / [double]$win
    $dropD  = $dr2 - $dr1
    $devPct = [math]::Abs($rxRate - $fpsTotal) / $fpsTotal * 100.0

    $pass = ($dropD -eq 0) -and ($tec -eq 0) -and ($state -eq 'RUN') -and ($devPct -le 2.0)

    $row = [pscustomobject]@{
        PeriodUs = $us
        Fps      = [math]::Round($fpsTotal,0)
        LoadPct  = [math]::Round($load,1)
        RxFps    = [math]::Round($rxRate,1)
        DevPct   = [math]::Round($devPct,2)
        FifoPk   = $fifo
        IsrGapUs = $isrGap
        IsrCostUs= $isrCost
        DropD    = $dropD
        Tec      = $tec
        State    = $state
        Result   = if ($pass) { 'PASS' } else { 'FAIL' }
    }
    $rows += $row

    $col = if ($pass) { 'Green' } else { 'Red' }
    Write-Host ("  收 {0,7:N1} 帧/秒 (目标 {1:N0}, 偏差 {2:N2}%)  fifo_pk={3} drop+{4} tec={5} {6}" -f `
        $rxRate,$fpsTotal,$devPct,$fifo,$dropD,$tec,$state) -ForegroundColor $col
    Write-Host ("  isr_gap={0}us  isr_cost={1}us  => {2}" -f $isrGap,$isrCost,$row.Result) -ForegroundColor $col
}

# --- 收尾：关闭压测分支并重烧，恢复正式固件 -------------------------
Write-Host ""
Write-Host "=== 结束：关闭压测分支，恢复正式固件 ===" -ForegroundColor Cyan
$t = Get-Content $hdr -Raw
$t = $t -replace '(?m)^#define CAN_APP_STRESS_TX\s+1', '#define CAN_APP_STRESS_TX            0'
Set-Content $hdr $t -NoNewline

$log = Join-Path $projRoot 'MDK-ARM\rebuild_tx_restore.log'
if (Test-Path $log) { Remove-Item $log -Force }
Start-Process -FilePath $uv4 -Wait -ArgumentList @(
    '-b', (Join-Path $projRoot 'MDK-ARM\f103_can_loopback.uvprojx'),
    '-t','f103_can_loopback','-j0','-r','-o',$log) | Out-Null
Start-Sleep -Milliseconds 400
$tail = Get-Content $log -Tail 3
Write-Host ($tail -join "`n")
& (Join-Path $PSScriptRoot 'flash.ps1') *> $null
Write-Host "已恢复正式固件（CAN_APP_STRESS_TX=0）" -ForegroundColor Green

Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan
$rows | Format-Table PeriodUs,Fps,LoadPct,RxFps,DevPct,FifoPk,IsrGapUs,IsrCostUs,DropD,Tec,State,Result -AutoSize
$rows | Export-Csv -Path $csv -NoTypeInformation -Encoding UTF8
Write-Host "结果: $csv"

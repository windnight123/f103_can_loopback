# stm32_rx_stress.ps1 — 测 STM32 bxCAN 的接收承受力
#
# 目的：ESP32 用 esp_timer 单向高速施压，测出 STM32 能稳定接收的最高帧率，
#       并观察崩溃形式（硬件 FIFO 溢出？软件队列溢出？）。
#
# 为什么不能只看平均帧率：
#   "平均 100 帧/秒、drop=0" 可与 "偶发 30ms 不响应、瞬间丢 5 帧" 共存。
#   所以直接测探针量：fifo_pk / ovr / isr_gap / isr_cost / ml_gap / drop
#
# 判定 PASS（全部满足）：
#   fifo_pk <= 2、ovr == 0、drop 增量 == 0、isr_gap <= 3x周期、bof == 0
#
# 用法:
#   .\stm32_rx_stress.ps1                              # 默认 10/5/2/1 ms
#   .\stm32_rx_stress.ps1 -PeriodUs 500,333,250        # 微秒档：2000/3000/4000 帧/秒
#   .\stm32_rx_stress.ps1 -Periods 10,5,2,1 -PeriodUs 500,333,250

param(
    [int[]]$Periods = @(10,5,2,1),
    [int[]]$PeriodUs = @(),
    [int]$Seconds = 15,
    [string]$EspPort = 'COM4',
    [string]$StmPort = 'COM6'
)

$ErrorActionPreference = 'Stop'

$projRoot = Split-Path $PSScriptRoot -Parent
$csv = Join-Path $projRoot 'MDK-ARM\rx_stress.csv'

function Open-Port([string]$n) {
    $p = New-Object System.IO.Ports.SerialPort $n,115200,'None',8,'One'
    $p.ReadTimeout = 100; $p.Open(); $p.DiscardInBuffer(); return $p
}
function Send-Esp($port, [string]$cmd, [int]$wait = 600) {
    $port.Write("$cmd`r`n"); Start-Sleep -Milliseconds $wait; return $port.ReadExisting()
}
function StatVal([string]$line, [string]$key) {
    $m = [regex]::Match($line, "$key=(\d+)")
    if ($m.Success) { return [int64]$m.Groups[1].Value }
    return $null
}

# 统一成"周期微秒"档位列表
$tiers = @()
foreach ($ms in $Periods)   { $tiers += [pscustomobject]@{ Us = $ms*1000; Cmd = "p$ms"; UseUs = $false } }
foreach ($us in $PeriodUs)  { $tiers += [pscustomobject]@{ Us = $us;     Cmd = "w$us"; UseUs = $true  } }

Write-Host "=== STM32 bxCAN 接收承受力测试 ===" -ForegroundColor Cyan
Write-Host "施压方: ESP32 (esp_timer 硬件周期)"
Write-Host "档位: $(($tiers | ForEach-Object { $_.Cmd }) -join ', ') | 每档 ${Seconds}s"
Write-Host "STM32 软件队列: 128 深"
Write-Host ""

$sp = Open-Port $EspPort
[void](Send-Esp $sp 'm1' 900)
Write-Host "ESP32 -> BUS 模式"
$sp.Close()

$rows = @()

foreach ($tier in $tiers) {
    $us  = $tier.Us
    $fps = 1000000.0 / $us
    $frameUs = 222.0
    $load = $fps * $frameUs / 10000.0

    Write-Host ""
    Write-Host ("--- 目标 {0:N0} 帧/秒 (周期 {1}us, {2}, 负载约 {3:N1}%) ---" -f $fps,$us,$tier.Cmd,$load) -ForegroundColor Yellow

    $sp = Open-Port $EspPort
    # 顺序关键（踩过坑）：
    #   1) v0 先停掉上一档的定时器 —— 否则上一档的 w<pus> 会继续以旧周期发送，
    #      新档位的 p<ms> 只改了 g_cfg，实际发送仍由旧定时器驱动；
    #   2) c 清故障锁存（内部会重建节点，所以要在设周期之后重新设）；
    #   3) r 清统计；
    #   4) 最后用 p<ms> 或 w<us> 启动本档的发送源。
    [void](Send-Esp $sp 'v0' 500)
    [void](Send-Esp $sp 'c' 700)
    [void](Send-Esp $sp 'r' 500)
    if (-not $tier.UseUs) {
      # 毫秒档：pp 设周期 + v1 启用 esp_timer
      [void](Send-Esp $sp ("p" + [int]($us/1000)) 400)
      $rv = Send-Esp $sp 'v1' 800
    } else {
      $rv = Send-Esp $sp $tier.Cmd 800
    }
    $sp.Close()
    $vline = ($rv -split "`n") | Where-Object { $_ -match 'txsrc' } | Select-Object -Last 1
    if ($vline) { Write-Host ("  ESP32: " + ($vline.Trim())) }
    else { Write-Host "  ESP32: !! 未收到 txsrc 回应" -ForegroundColor Red }

    # 复位 STM32：清掉上一轮累积的 bof/err 等历史计数。
    # 不做这步，bof 会一直是历史值，判定必然 FAIL，且无法区分"本轮出问题"。
    & 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe' `
        -c SWD UR -Q -Rst -Run 2>&1 | Out-Null
    Start-Sleep -Seconds 3     # 等 STM32 重新启动、CAN 节点重建、ESP32 重新对齐

    $mp = Open-Port $StmPort
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $tm = ''
    while ($sw.Elapsed.TotalSeconds -lt $Seconds) {
        try { if ($mp.BytesToRead -gt 0) { $b=New-Object byte[] $mp.BytesToRead; [void]$mp.Read($b,0,$b.Length); $tm += [Text.Encoding]::ASCII.GetString($b) } } catch {}
        Start-Sleep -Milliseconds 5
        if ($tm.Length -gt 80000) { $tm = $tm.Substring($tm.Length-40000) }
    }
    $mp.Close()

    $statLines = @(($tm -split "`n") | Where-Object { $_ -match '\[stat\]' } | ForEach-Object { $_.Trim() })
    if ($statLines.Count -lt 2) {
        Write-Host "  采集失败: stat 行不足 ($($statLines.Count))" -ForegroundColor Red
        $rows += [pscustomobject]@{ Cmd=$tier.Cmd; PeriodUs=$us; Fps=[math]::Round($fps,0); Result='NO-STAT' }
        continue
    }

    $first = $statLines[0]
    $last  = $statLines[-1]

    $rx1 = StatVal $first 'rx';   $rx2 = StatVal $last 'rx'
    $dr1 = StatVal $first 'drop'; $dr2 = StatVal $last 'drop'
    $fp      = StatVal $last 'fifo_pk'
    $ovr     = StatVal $last 'ovr'
    $isrGap  = StatVal $last 'isr_gap'
    $isrCost = StatVal $last 'isr_cost'
    $mlGap   = StatVal $last 'ml_gap'
    $err     = StatVal $last 'err'
    $bof     = StatVal $last 'bof'

    $win = ($statLines.Count - 1) * 2
    $rxRate = ($rx2 - $rx1) / [double]$win
    $dropD  = $dr2 - $dr1

    $pass = ($fp -le 2) -and ($ovr -eq 0) -and ($dropD -eq 0) -and
            ($isrGap -le ($us * 3)) -and ($bof -eq 0)

    $row = [pscustomobject]@{
        Cmd      = $tier.Cmd
        PeriodUs = $us
        Fps      = [math]::Round($fps,0)
        LoadPct  = [math]::Round($load,1)
        RxFps    = [math]::Round($rxRate,1)
        FifoPk   = $fp
        Ovf      = $ovr
        DropD    = $dropD
        IsrGapUs = $isrGap
        IsrCostUs= $isrCost
        MlGapUs  = $mlGap
        Err      = $err
        Bof      = $bof
        Result   = if ($pass) { 'PASS' } else { 'FAIL' }
    }
    $rows += $row

    $col = if ($pass) { 'Green' } else { 'Red' }
    Write-Host ("  收 {0,7:N1} 帧/秒 (目标 {1:N0})  fifo_pk={2} ovr={3} drop+{4}" -f $rxRate,$fps,$fp,$ovr,$dropD) -ForegroundColor $col
    Write-Host ("  isr_gap={0}us  isr_cost={1}us  ml_gap={2}us  err={3} bof={4}" -f $isrGap,$isrCost,$mlGap,$err,$bof) -ForegroundColor $col
    Write-Host ("  => {0}" -f $row.Result) -ForegroundColor $col
}

Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan
$rows | Format-Table Cmd,PeriodUs,Fps,LoadPct,RxFps,FifoPk,Ovf,DropD,IsrGapUs,MlGapUs,Result -AutoSize
$rows | Export-Csv -Path $csv -NoTypeInformation -Encoding UTF8
Write-Host "结果: $csv"

$sp = Open-Port $EspPort
[void](Send-Esp $sp 'v0' 500)
[void](Send-Esp $sp 'p10' 500)
$sp.Close()
Write-Host "ESP32 已恢复: 主循环驱动 + 10ms" -ForegroundColor Green

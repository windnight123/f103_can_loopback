# phase5_abnormal_frame.ps1 — 阶段 5：0x20051C3 异常帧结案
#
# 目的：判定该帧是「总线上的真实帧」（假说 A）还是「F103 本地伪帧」（假说 B）。
#
# 为什么普通 u 命令不能用于结案：
#   'u' 在突发前/后调 can_lab_drop_rx_queue()，且突发期间完全不 drain_rx()，
#   即 ESP32 的接收通道被**主动屏蔽**。于是"ESP32 日志里没有该帧"不能证明
#   总线上没有它 —— 阴性证据无效。这是过程记录里定性被撤回的根本原因。
#
# 本脚本用 'U'（burst keep）代替 'u'：不丢队列、突发期间保留 drain_rx。
# 两端同时采集，逐轮比对是否出现 ide=4 / dlc=0 / id=0x20051C3 / 数据全 0。
#
# 判据（方案 §8）：
#   两端同时出现        -> 假说 A（总线真实帧）
#   仅 F103 出现        -> 假说 B（F103 本地伪帧）
#   均不出现            -> 未复现
#
# 用法: .\phase5_abnormal_frame.ps1 -Rounds 5 -Burst 500

param(
    [int]$Rounds = 5,
    [int]$Burst  = 500,
    [string]$EspPort = 'COM4',
    [string]$StmPort = 'COM6'
)

$ErrorActionPreference = 'Stop'
$projRoot = Split-Path $PSScriptRoot -Parent
$outDir   = Join-Path $projRoot '.artifacts\2026-11-04_can-test'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null

function Open-Port([string]$n) {
    $p = New-Object System.IO.Ports.SerialPort $n,115200,'None',8,'One'
    $p.ReadTimeout = 100; $p.Open(); $p.DiscardInBuffer(); return $p
}

# 判定一帧是否为"目标异常帧"：ide=4 且 dlc=0 且 id=0x20051C3 且数据全 00
function Is-Abnormal([string]$line) {
    return ($line -match 'ide=4') -and
           ($line -match 'dlc=0') -and
           ($line -match 'id=0x20051C3|id=0x020051C3')
}

Write-Host "=== 阶段 5：0x20051C3 异常帧结案 ===" -ForegroundColor Cyan
Write-Host "轮次=$Rounds  每轮突发=$Burst 帧  手段: U (keep rx queue)"
Write-Host ""

$results = @()

for ($i = 1; $i -le $Rounds; $i++) {
    Write-Host "--- 第 $i 轮 ---" -ForegroundColor Yellow

    # 清零两端（ESP32: c->r；F103: 复位）
    $sp = Open-Port $EspPort
    $sp.Write("c`r`n"); Start-Sleep -Milliseconds 700
    $sp.Write("r`r`n"); Start-Sleep -Milliseconds 400
    $sp.Close()

    & 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe' `
        -c SWD UR -Q -Rst -Run 2>&1 | Out-Null
    Start-Sleep -Seconds 3      # 等 F103 起来、CAN 节点重建

    # 两端同时打开，先启动采集，再发 U 命令（确保捕获突发窗口）
    $pe = Open-Port $EspPort
    $pm = Open-Port $StmPort
    $bE = New-Object System.Text.StringBuilder
    $bM = New-Object System.Text.StringBuilder

    $pe.Write("U$Burst`r`n")

    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.Elapsed.TotalSeconds -lt 8) {
        try { if ($pe.BytesToRead -gt 0) { $bE.Append($pe.ReadExisting())|Out-Null } } catch {}
        try { if ($pm.BytesToRead -gt 0) { $bM.Append($pm.ReadExisting())|Out-Null } } catch {}
        Start-Sleep -Milliseconds 5
    }
    $pe.Close(); $pm.Close()

    $tE = $bE.ToString(); $tM = $bM.ToString()
    Set-Content (Join-Path $outDir "p5_round${i}_esp32.txt") $tE -Encoding UTF8
    Set-Content (Join-Path $outDir "p5_round${i}_f103.txt")  $tM -Encoding UTF8

    $eAbn = @(($tE -split "`r?`n") | Where-Object { Is-Abnormal $_ })
    $mAbn = @(($tM -split "`r?`n") | Where-Object { Is-Abnormal $_ })

    $eMism = 0; if ($tE -match '\[stat\].*mismatch=(\d+)') { $eMism = [int]$matches[1] }
    $mMism = 0; if ($tM -match '\[stat\].*mismatch=(\d+)') { $mMism = [int]$matches[1] }
    $eDrop = 0; if ($tE -match '\[stat\].*drop=(\d+)')     { $eDrop = [int]$matches[1] }

    Write-Host ("  F103 异常帧={0}  ESP32 异常帧={1}  |  F103 mismatch={2}  ESP32 mismatch={3} drop={4}" -f `
        $mAbn.Count, $eAbn.Count, $mMism, $eMism, $eDrop)

    if ($mAbn.Count -gt 0) { Write-Host "  F103 原始行: $($mAbn[0])" -ForegroundColor Magenta }
    if ($eAbn.Count -gt 0) { Write-Host "  ESP32 原始行: $($eAbn[0])" -ForegroundColor Magenta }

    $results += [pscustomobject]@{
        Round       = $i
        F103_abn    = $mAbn.Count
        ESP32_abn   = $eAbn.Count
        F103_mism   = $mMism
        ESP32_mism  = $eMism
        ESP32_drop  = $eDrop
        Verdict     = if (($mAbn.Count -gt 0) -and ($eAbn.Count -gt 0)) { 'A(bus)' }
                      elseif ($mAbn.Count -gt 0) { 'B(local)' }
                      elseif ($eAbn.Count -gt 0) { 'A?(esp only)' }
                      else { 'not-reproduced' }
    }
}

Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan
$results | Format-Table -AutoSize
$csv = Join-Path $outDir 'phase5_results.csv'
$results | Export-Csv $csv -NoTypeInformation -Encoding UTF8
Write-Host "CSV: $csv"

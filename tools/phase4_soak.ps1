# phase4_soak.ps1 — 阶段 4：长时间稳定性（默认 2 小时）
#
# 目的：确认 500k 双向 100 帧/秒持续运行下，tec/rec 无单调上升、drop 不累积、
#       err/bof 不增长、全程 state=RUN / latched=0。
#
# ⚠ 与方案原文的一处偏差（并说明原因）：
#   方案写"每 10 min 一次 u 200（ESP32 侧）"作为注入。但阶段 5 的实测已证明
#   **ESP32 的 u 命令会触发 TWAI 驱动崩溃**
#   （Guru Meditation / LoadProhibited，崩溃栈 twai_ll_format_frame_buffer
#   <- _node_start_trans <- _node_isr_main；回退到改动前的原始固件同样崩溃）。
#   在 2 小时长稳里周期性触发一个已知崩溃，只会污染数据、无法区分
#   "长稳失败" 与 "注入导致崩溃"。因此本脚本**不做 u 注入**，
#   改为纯持续观测；注入项留待 ESP32 崩溃修复后单独补测。
#
# 采集：每 30 s 一条两端 stat，追加写入 CSV + 原始日志
# 用法: .\phase4_soak.ps1 -Hours 2

param(
    [double]$Hours = 2,
    [int]$SampleSec = 30,
    [string]$EspPort = 'COM4',
    [string]$StmPort = 'COM6'
)

$ErrorActionPreference = 'Stop'
$projRoot = Split-Path $PSScriptRoot -Parent
$outDir   = Join-Path $projRoot '.artifacts\2026-11-04_can-test'
New-Item -ItemType Directory -Force -Path $outDir | Out-Null
$csv  = Join-Path $outDir 'phase4_soak.csv'
$rawM = Join-Path $outDir 'phase4_f103_raw.txt'
$rawE = Join-Path $outDir 'phase4_esp32_raw.txt'

function KV([string]$line, [string]$key) {
    $m = [regex]::Match($line, "(?:^|\s|\|)$key=(\d+)")
    if ($m.Success) { return [int64]$m.Groups[1].Value }
    return $null
}

$totalSec = [int]($Hours * 3600)
Write-Host "=== 阶段 4：长时间稳定性 ${Hours}h ===" -ForegroundColor Cyan
Write-Host "采样间隔 ${SampleSec}s，共约 $([math]::Ceiling($totalSec / $SampleSec)) 条"
Write-Host "不做 u 注入（原因见脚本头部说明）"
Write-Host ""

if (Test-Path $csv) { Remove-Item $csv -Force }
if (Test-Path $rawM) { Remove-Item $rawM -Force }
if (Test-Path $rawE) { Remove-Item $rawE -Force }

$rows = @()
$t0 = Get-Date
$sw = [System.Diagnostics.Stopwatch]::StartNew()

while ($sw.Elapsed.TotalSeconds -lt $totalSec) {
    $elapsedMin = [math]::Round($sw.Elapsed.TotalMinutes, 1)

    $pe = $null; $pm = $null
    try {
        $pe = New-Object System.IO.Ports.SerialPort $EspPort,115200,'None',8,'One'
        $pm = New-Object System.IO.Ports.SerialPort $StmPort,115200,'None',8,'One'
        $pe.ReadTimeout = 200; $pm.ReadTimeout = 200
        $pe.Open(); $pm.Open(); $pe.DiscardInBuffer(); $pm.DiscardInBuffer()

        # 采集一个采样窗口（略小于采样间隔，留出打开端口的时间）
        $winSec = [math]::Min($SampleSec - 3, 10)
        $bE = New-Object System.Text.StringBuilder
        $bM = New-Object System.Text.StringBuilder
        $wsw = [System.Diagnostics.Stopwatch]::StartNew()
        while ($wsw.Elapsed.TotalSeconds -lt $winSec) {
            try { if ($pe.BytesToRead -gt 0) { $bE.Append($pe.ReadExisting()) | Out-Null } } catch {}
            try { if ($pm.BytesToRead -gt 0) { $bM.Append($pm.ReadExisting()) | Out-Null } } catch {}
            Start-Sleep -Milliseconds 20
        }

        $tE = $bE.ToString(); $tM = $bM.ToString()
        Add-Content $rawM "=== t=${elapsedMin}min ===" -Encoding UTF8
        Add-Content $rawM $tM -Encoding UTF8
        Add-Content $rawE "=== t=${elapsedMin}min ===" -Encoding UTF8
        Add-Content $rawE $tE -Encoding UTF8

        $lastM = @(($tM -split "`r?`n") | Where-Object { $_ -match '\[stat\]' } | Select-Object -Last 1)
        $lastE = @(($tE -split "`r?`n") | Where-Object { $_ -match '\[stat\]' } | Select-Object -Last 1)

        if ($lastM.Count -eq 0 -or $lastE.Count -eq 0) {
            Write-Host ("t={0,6}min  !! 未取到 stat (F103={1} ESP32={2})" -f $elapsedMin,$lastM.Count,$lastE.Count) -ForegroundColor Red
            $rows += [pscustomobject]@{ Min=$elapsedMin; Ok=$false }
        } else {
            $mS = $lastM[0]; $eS = $lastE[0]
            $row = [pscustomobject]@{
                Min        = $elapsedMin
                Ok         = $true
                M_tx       = KV $mS 'tx'
                M_peer     = KV $mS 'peer'
                M_mismatch = KV $mS 'mismatch'
                M_drop     = KV $mS 'drop'
                M_err      = KV $mS 'err'
                M_bof      = KV $mS 'bof'
                M_latched  = KV $mS 'latched'
                M_tec      = if ($mS -match 'ec=(\d+)/') { [int64]$matches[1] } else { $null }
                M_rec      = if ($mS -match 'ec=\d+/(\d+)') { [int64]$matches[1] } else { $null }
                E_tx       = KV $eS 'tx'
                E_peer     = KV $eS 'peer'
                E_mismatch = KV $eS 'mismatch'
                E_drop     = KV $eS 'drop'
                E_tec      = KV $eS 'tec'
                E_rec      = KV $eS 'rec'
                E_state    = if ($eS -match 'state=(\w+)') { $matches[1] } else { '?' }
            }
            $rows += $row

            $col = if (($row.M_latched -eq 0) -and ($row.E_state -eq 'RUN') -and ($row.M_tec -eq 0) -and ($row.E_tec -eq 0)) { 'Green' } else { 'Red' }
            Write-Host ("t={0,6}min  F103 tx={1} peer={2} tec={3} rec={4} drop={5} err={6} bof={7} latched={8} | ESP32 tx={9} peer={10} tec={11} state={12} drop={13}" -f `
                $elapsedMin,$row.M_tx,$row.M_peer,$row.M_tec,$row.M_rec,$row.M_drop,$row.M_err,$row.M_bof,$row.M_latched,
                $row.E_tx,$row.E_peer,$row.E_tec,$row.E_state,$row.E_drop) -ForegroundColor $col
        }
    } catch {
        Write-Host ("t={0,6}min  !! 采集异常: {1}" -f $elapsedMin, $_.Exception.Message) -ForegroundColor Red
    } finally {
        if ($pe -and $pe.IsOpen) { $pe.Close() }
        if ($pm -and $pm.IsOpen) { $pm.Close() }
    }

    # 追加写 CSV（每轮都落盘，中途中断也不丢已完成的数据）
    if ($rows.Count -gt 0) { $rows | Export-Csv $csv -NoTypeInformation -Encoding UTF8 }

    # 等到下一个采样点
    $nextAt = [math]::Ceiling($sw.Elapsed.TotalSeconds / $SampleSec) * $SampleSec
    while ($sw.Elapsed.TotalSeconds -lt $nextAt -and $sw.Elapsed.TotalSeconds -lt $totalSec) {
        Start-Sleep -Milliseconds 500
    }
}

Write-Host ""
Write-Host "=== 阶段 4 完成 ===" -ForegroundColor Cyan
$ok = @($rows | Where-Object { $_.Ok })
if ($ok.Count -gt 0) {
    $first = $ok[0]; $last = $ok[-1]
    $tecTrend = @($ok | ForEach-Object { $_.M_tec }) | Sort-Object -Unique
    $dropDelta = $last.M_drop - $first.M_drop
    $errDelta  = $last.M_err - $first.M_err
    $bofDelta  = $last.M_bof - $first.M_bof
    $anyLatched = @($ok | Where-Object { $_.M_latched -ne 0 }).Count
    $anyNotRun  = @($ok | Where-Object { $_.E_state -ne 'RUN' }).Count

    Write-Host ("采样条数: {0}" -f $ok.Count)
    Write-Host ("F103 tec 出现过的取值: {0}" -f ($tecTrend -join ','))
    Write-Host ("F103 drop 增量: {0}   err 增量: {1}   bof 增量: {2}" -f $dropDelta,$errDelta,$bofDelta)
    Write-Host ("出现 latched!=0 的次数: {0}" -f $anyLatched)
    Write-Host ("ESP32 出现 state!=RUN 的次数: {0}" -f $anyNotRun)
    $verdict = if ($anyLatched -eq 0 -and $anyNotRun -eq 0 -and $errDelta -eq 0 -and $bofDelta -eq 0) { 'PASS' } else { 'ATTENTION' }
    Write-Host ("判定: {0}" -f $verdict) -ForegroundColor $(if ($verdict -eq 'PASS') { 'Green' } else { 'Yellow' })
}
Write-Host "CSV: $csv"

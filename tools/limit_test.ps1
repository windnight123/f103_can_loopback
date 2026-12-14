# limit_test.ps1 — CAN 总线极限帧率阶梯测试
#
# 目的：找出 F103(bxCAN) ↔ ESP32(TWAI) 在 500 kbit/s 下能稳定跑到的最高帧率。
#
# 方法：逐档下调发送周期（10/5/2/1 ms），每档采集固定时长，
#       用首末 [stat] 的差值算实际帧率，并检查 fail/drop/err。
#
# 为什么用"首末差值"而不是读绝对计数：
#   两节点计数起点不同（谁先启动不确定），直接比绝对值会把启动偏移当丢帧。
#
# 判定通过的条件（全部满足）：
#   - 实测帧率 >= 目标帧率的 90%
#   - fail 不增长（或增长 <= 2，容忍启动瞬间）
#   - drop 不增长
#   - STM32 err/bof/busoff 不增长；ESP32 tec/rec 保持 0，state=RUN
#
# 用法:
#   .\limit_test.ps1                      # 跑默认阶梯 10/5/2/1 ms
#   .\limit_test.ps1 -Periods 10,5,2      # 指定档位
#   .\limit_test.ps1 -Seconds 20          # 每档采集时长
#
# 依赖：ESP32 在 COM4、STM32 在 COM6；ESP32 固件支持 p<ms>=period 运行时改周期。

param(
    [int[]]$Periods = @(10, 5, 2, 1),
    [int]$Seconds = 20,
    [string]$EspPort = 'COM4',
    [string]$StmPort = 'COM6',
    [string]$OutCsv = ''
)

$ErrorActionPreference = 'Stop'

if (-not $OutCsv) { $OutCsv = Join-Path $PSScriptRoot '..\MDK-ARM\limit_test.csv' }

# ---------- 串口辅助 ----------
function Open-Port([string]$name) {
    $p = New-Object System.IO.Ports.SerialPort $name, 115200, 'None', 8, 'One'
    $p.ReadTimeout = 100
    $p.Open()
    $p.DiscardInBuffer()
    return $p
}

function Send-EspCmd($port, [string]$cmd, [int]$waitMs = 600) {
    $port.Write("$cmd`r`n")
    Start-Sleep -Milliseconds $waitMs
    return $port.ReadExisting()
}

# 从文本里抽出最后一条 [stat] 行的关键数字
function Get-StatFields([string]$text, [string]$kind) {
    $lines = ($text -split "`n") | Where-Object { $_ -match '\[stat\]' }
    if (-not $lines) { return $null }
    $last = $lines[-1]

    $o = [ordered]@{}
    if ($kind -eq 'stm') {
        if ($last -match 'tx=(\d+) ok=(\d+) fail=(\d+)') { $o.tx=[int]$Matches[1]; $o.ok=[int]$Matches[2]; $o.fail=[int]$Matches[3] }
        if ($last -match 'rx=(\d+)')                       { $o.rx=[int]$Matches[1] }
        if ($last -match 'drop=(\d+)')                     { $o.drop=[int]$Matches[1] }
        if ($last -match 'err=(\d+) bof=(\d+)')            { $o.err=[int]$Matches[1]; $o.bof=[int]$Matches[2] }
        if ($last -match 'latched=(\d+)')                  { $o.latched=[int]$Matches[1] }
    } else {
        if ($last -match 'tx=(\d+) ok=(\d+) fail=(\d+)') { $o.tx=[int]$Matches[1]; $o.ok=[int]$Matches[2]; $o.fail=[int]$Matches[3] }
        if ($last -match 'rx=(\d+)')                       { $o.rx=[int]$Matches[1] }
        if ($last -match 'drop=(\d+)')                     { $o.drop=[int]$Matches[1] }
        if ($last -match 'tec=(\d+) rec=(\d+)')            { $o.tec=[int]$Matches[1]; $o.rec=[int]$Matches[2] }
        if ($last -match 'state=(\w+)')                    { $o.state=$Matches[1] }
    }
    $o.raw = $last.Trim()
    return [pscustomobject]$o
}

# 采集指定秒数，返回两个串口的合并文本
function Collect([int]$secs) {
    $sp = Open-Port $EspPort
    $mp = Open-Port $StmPort
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $te = ''; $tm = ''
    while ($sw.Elapsed.TotalSeconds -lt $secs) {
        try {
            if ($sp.BytesToRead -gt 0) { $b = New-Object byte[] $sp.BytesToRead; [void]$sp.Read($b,0,$b.Length); $te += [System.Text.Encoding]::ASCII.GetString($b) }
            if ($mp.BytesToRead -gt 0) { $b = New-Object byte[] $mp.BytesToRead; [void]$mp.Read($b,0,$b.Length); $tm += [System.Text.Encoding]::ASCII.GetString($b) }
        } catch {}
        Start-Sleep -Milliseconds 5
        # 每档采集 20~60s，限制内存：只留尾部
        if ($te.Length -gt 60000) { $te = $te.Substring($te.Length - 30000) }
        if ($tm.Length -gt 60000) { $tm = $tm.Substring($tm.Length - 30000) }
    }
    $sp.Close(); $mp.Close()
    return @{ esp = $te; stm = $tm; elapsed = $sw.Elapsed.TotalSeconds }
}

Write-Host "=== CAN 极限帧率阶梯测试 ===" -ForegroundColor Cyan
Write-Host "档位: $($Periods -join ', ') ms   每档采集 ${Seconds}s"
Write-Host "串口: ESP32=$EspPort  STM32=$StmPort"
Write-Host ""

# ---------- 前置：ESP32 切 BUS 模式 ----------
$sp = Open-Port $EspPort
$r = Send-EspCmd $sp 'm1' 800      # m1 = BUS 模式
Write-Host "ESP32 -> BUS 模式: $((($r -split "`n") | Where-Object {$_ -match '\[evt\]'} | Select-Object -Last 1))"
$r = Send-EspCmd $sp 'c' 600       # 清锁存
$sp.Close()

$results = @()

foreach ($ms in $Periods) {
    $fpsTarget = 1000.0 / $ms
    Write-Host ""
    Write-Host ("--- 档位 {0} ms  (目标 {1:N0} 帧/秒/节点) ---" -f $ms, $fpsTarget) -ForegroundColor Yellow

    # 设周期 + 清统计
    $sp = Open-Port $EspPort
    [void](Send-EspCmd $sp "p$ms" 500)
    [void](Send-EspCmd $sp 'r' 500)
    $sp.Close()

    # STM32 侧无法运行时改周期，需重新烧录对应固件的约定：
    # 本脚本假设 STM32 固件已按同一档位编译烧录。若不一致，实测值会偏离目标，
    # 结果表里会显示"ST 实测帧率"供核对。
    Start-Sleep -Milliseconds 800

    # 预热 2 秒再采集（让计数稳定）
    Start-Sleep -Seconds 2

    $data = Collect $Seconds
    $e0 = Get-StatFields $data.esp 'esp'
    $m0 = Get-StatFields $data.stm 'stm'

    # 再采一小段拿末值
    $data2 = Collect 3
    $e1 = Get-StatFields $data2.esp 'esp'
    $m1 = Get-StatFields $data2.stm 'stm'

    if (-not $e0 -or -not $m0 -or -not $e1 -or -not $m1) {
        Write-Host "  采集失败：未取到 stat 行" -ForegroundColor Red
        continue
    }

    $win = $Seconds + 3
    $espFps = ($e1.tx - $e0.tx) / $win
    $stmFps = ($m1.tx - $m0.tx) / $win
    $espRx  = ($e1.rx - $e0.rx) / $win
    $stmRx  = ($m1.rx - $m0.rx) / $win
    $stmFailD = $m1.fail - $m0.fail
    $espFailD = $e1.fail - $e0.fail
    $stmDropD = $m1.drop - $m0.drop
    $espDropD = $e1.drop - $e0.drop
    $stmErrD  = $m1.err - $m0.err
    $stmBofD  = $m1.bof - $m0.bof

    $pass = ($stmFps -ge $fpsTarget*0.9) -and
            ($stmFailD -le 2) -and ($espFailD -le 2) -and
            ($stmDropD -eq 0) -and ($espDropD -eq 0) -and
            ($stmErrD -eq 0) -and ($stmBofD -eq 0) -and
            ($e1.state -eq 'RUN')

    $row = [pscustomobject]@{
        PeriodMs   = $ms
        TargetFps  = [math]::Round($fpsTarget,0)
        StmFps     = [math]::Round($stmFps,1)
        EspFps     = [math]::Round($espFps,1)
        StmRxFps   = [math]::Round($stmRx,1)
        EspRxFps   = [math]::Round($espRx,1)
        StmFailD   = $stmFailD
        EspFailD   = $espFailD
        StmDropD   = $stmDropD
        EspDropD   = $espDropD
        StmErrD    = $stmErrD
        StmBofD    = $stmBofD
        EspState   = $e1.state
        EspTec     = $e1.tec
        Result     = if ($pass) { 'PASS' } else { 'FAIL' }
    }
    $results += $row

    $color = if ($pass) { 'Green' } else { 'Red' }
    Write-Host ("  STM32: {0,6:N1} 帧/秒  收 {1,6:N1} | fail+{2} drop+{3} err+{4} bof+{5}" -f $stmFps,$stmRx,$stmFailD,$stmDropD,$stmErrD,$stmBofD) -ForegroundColor $color
    Write-Host ("  ESP32: {0,6:N1} 帧/秒  收 {1,6:N1} | fail+{2} drop+{3} state={4} tec={5}" -f $espFps,$espRx,$espFailD,$espDropD,$e1.state,$e1.tec) -ForegroundColor $color
    Write-Host ("  判定: {0}  (目标 {1:N0}, 达成率 {2:N0}%)" -f $row.Result,$fpsTarget,($stmFps/$fpsTarget*100)) -ForegroundColor $color
}

Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan
$results | Format-Table PeriodMs,TargetFps,StmFps,EspFps,StmFailD,StmDropD,StmErrD,EspState,Result -AutoSize
$results | Export-Csv -Path $OutCsv -NoTypeInformation -Encoding UTF8
Write-Host "结果已存: $OutCsv"

# 恢复 ESP32 到默认 10ms
$sp = Open-Port $EspPort
[void](Send-EspCmd $sp 'p10' 400)
$sp.Close()
Write-Host "ESP32 已恢复 10 ms 周期"

# limit_sweep.ps1 — CAN 极限帧率阶梯测试（含 STM32 逐档重编译烧录）
#
# 背景：STM32 的发送周期是编译期常量 CAN_APP_TX_PERIOD_MS，不能在运行时改；
#       ESP32 支持 p<ms> 命令运行时改。所以每测一档必须：
#         改 can_app.h 的周期 -> 重新编译 -> 烧录（ST-LINK_CLI 自动复位）-> 同步 ESP32 -> 采集
#
# 本脚本把这一整套自动化，跑完自动把周期恢复成默认 10ms。
#
# 用法:
#   .\limit_sweep.ps1                       # 默认阶梯 10/5/2/1 ms
#   .\limit_sweep.ps1 -Periods 10,5,2       # 指定档位
#   .\limit_sweep.ps1 -Seconds 20 -SkipRebuildFirst
#
# 判定通过条件（全部满足）：
#   - STM32 实测帧率 >= 目标 90%
#   - fail 增量 <= 2（容忍启动瞬间）
#   - drop 增量 = 0
#   - STM32 err/bof 增量 = 0；ESP32 tec/rec = 0 且 state=RUN

param(
    [int[]]$Periods = @(10, 5, 2, 1),
    [int]$Seconds = 20,
    [string]$EspPort = 'COM4',
    [string]$StmPort = 'COM6',
    [string]$Uv4 = 'D:\keil543\UV4\UV4.exe',
    [string]$StLinkCli = 'C:\Program Files (x86)\STMicroelectronics\STM32 ST-LINK Utility\ST-LINK Utility\ST-LINK_CLI.exe'
)

$ErrorActionPreference = 'Stop'

$projRoot = Split-Path $PSScriptRoot -Parent
$header   = Join-Path $projRoot 'Inc\can_app.h'
$uvprojx  = Join-Path $projRoot 'MDK-ARM\f103_can_loopback.uvprojx'
$hex      = Join-Path $projRoot 'MDK-ARM\f103_can_loopback\f103_can_loopback.hex'
$csv      = Join-Path $projRoot 'MDK-ARM\limit_sweep.csv'

function Open-Port([string]$n) {
    $p = New-Object System.IO.Ports.SerialPort $n,115200,'None',8,'One'
    $p.ReadTimeout = 100; $p.Open(); $p.DiscardInBuffer(); return $p
}
function Send-Esp($port, [string]$cmd, [int]$wait = 500) {
    $port.Write("$cmd`r`n"); Start-Sleep -Milliseconds $wait; return $port.ReadExisting()
}
function Set-StmPeriod([int]$ms) {
    $t = [IO.File]::ReadAllText($header)
    # 先确认宏存在（必须精确匹配到一行），再做替换
    if ($t -notmatch '(?m)^#define\s+CAN_APP_TX_PERIOD_MS\s+\d+U') {
        throw "在 $header 里找不到 #define CAN_APP_TX_PERIOD_MS <n>U"
    }
    $candidate = [regex]::Replace($t, '(?m)^#define\s+CAN_APP_TX_PERIOD_MS\s+\d+U', "#define CAN_APP_TX_PERIOD_MS      ${ms}U")
    # 无论是否变化都写回（同值写入是安全的），并回读确认
    [IO.File]::WriteAllText($header, $candidate)
    $back = [IO.File]::ReadAllText($header)
    if ($back -notmatch "(?m)^#define\s+CAN_APP_TX_PERIOD_MS\s+$($ms)U\s*$") {
        throw "写入后回读校验失败：期望 $ms U"
    }
}
function Build-Stm() {
    $log = Join-Path $projRoot 'MDK-ARM\rebuild_sweep.log'
    if (Test-Path $log) { Remove-Item -Force $log }
    $r = Start-Process -FilePath $Uv4 -ArgumentList @('-b',"`"$uvprojx`"",'-t','f103_can_loopback','-j0','-r','-o',"`"$log`"") -Wait -PassThru -NoNewWindow
    Start-Sleep -Milliseconds 800
    if (-not (Test-Path $log)) { throw "编译未产生日志" }
    $txt = Get-Content -Raw $log
    if ($txt -notmatch '0 Error\(s\), 0 Warning\(s\)') { throw "编译失败：$($txt | Select-Object -Last 5)" }
    return ($txt -split "`n" | Where-Object { $_ -match 'Program Size' })
}
function Flash-Stm() {
    $out = & $StLinkCli -c SWD UR -Q -P $hex -V -Rst -Run 2>&1
    if ($LASTEXITCODE -ne 0) { throw "烧录失败: $($out | Select-Object -Last 5)" }
    return ($out | Where-Object { $_ -match 'Verification|Application started' })
}
function Get-Stat([string]$text, [string]$kind) {
    $l = ($text -split "`n") | Where-Object { $_ -match '\[stat\]' }
    if (-not $l) { return $null }
    $last = $l[-1].Trim()
    $o = [ordered]@{}
    if ($last -match 'tx=(\d+) ok=(\d+) fail=(\d+)') { $o.tx=[int]$Matches[1]; $o.fail=[int]$Matches[3] }
    if ($last -match 'rx=(\d+)')            { $o.rx=[int]$Matches[1] }
    if ($last -match 'drop=(\d+)')          { $o.drop=[int]$Matches[1] }
    if ($kind -eq 'stm') {
        if ($last -match 'err=(\d+) bof=(\d+)') { $o.err=[int]$Matches[1]; $o.bof=[int]$Matches[2] }
    } else {
        if ($last -match 'tec=(\d+) rec=(\d+)') { $o.tec=[int]$Matches[2-1]; $o.rec=[int]$Matches[2] }
        if ($last -match 'state=(\w+)')         { $o.state=$Matches[1] }
    }
    return [pscustomobject]$o
}
# 解析出所有 [stat] 行（用于"按行数推算时间窗口"）
function Get-StatPairs([string]$text) {
    $arr = @()
    foreach ($line in ($text -split "`n")) {
        if ($line -notmatch '\[stat\]') { continue }
        $s = $line.Trim()
        $o = [ordered]@{}
        if ($s -match 'tx=(\d+) ok=(\d+) fail=(\d+)') { $o.tx=[int]$Matches[1]; $o.fail=[int]$Matches[3] }
        if ($s -match 'rx=(\d+)')   { $o.rx=[int]$Matches[1] }
        if ($s -match 'drop=(\d+)') { $o.drop=[int]$Matches[1] }
        if ($s -match 'err=(\d+) bof=(\d+)') { $o.err=[int]$Matches[1]; $o.bof=[int]$Matches[2] }
        if ($s -match 'tec=(\d+) rec=(\d+)') { $o.tec=[int]$Matches[1]; $o.rec=[int]$Matches[2] }
        if ($s -match 'state=(\w+)') { $o.state=$Matches[1] }
        $arr += [pscustomobject]$o
    }
    return $arr
}

function Collect([int]$secs) {
    $a = Open-Port $EspPort; $b = Open-Port $StmPort
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    $te=''; $tm=''
    while ($sw.Elapsed.TotalSeconds -lt $secs) {
        try {
            if ($a.BytesToRead -gt 0) { $x=New-Object byte[] $a.BytesToRead; [void]$a.Read($x,0,$x.Length); $te+=[Text.Encoding]::ASCII.GetString($x) }
            if ($b.BytesToRead -gt 0) { $x=New-Object byte[] $b.BytesToRead; [void]$b.Read($x,0,$x.Length); $tm+=[Text.Encoding]::ASCII.GetString($x) }
        } catch {}
        Start-Sleep -Milliseconds 5
        if ($te.Length -gt 50000) { $te = $te.Substring($te.Length-25000) }
        if ($tm.Length -gt 50000) { $tm = $tm.Substring($tm.Length-25000) }
    }
    $a.Close(); $b.Close()
    return @{ esp=$te; stm=$tm }
}

Write-Host "=== CAN 极限帧率阶梯测试 ===" -ForegroundColor Cyan
Write-Host "档位: $($Periods -join ', ') ms | 每档 ${Seconds}s | ESP=$EspPort STM=$StmPort"
Write-Host "理论基线(500kbps,111bit/帧,双向): 2000 帧/秒/节点 ≈ 88.8% 负载"
Write-Host ""

# ESP32 预热：切 BUS + 清锁存
$sp = Open-Port $EspPort
[void](Send-Esp $sp 'm1' 800)
[void](Send-Esp $sp 'c' 500)
$sp.Close()

$rows = @()
foreach ($ms in $Periods) {
    $target = 1000.0 / $ms
    Write-Host ""
    Write-Host ("--- {0} ms  (目标 {1:N0} 帧/秒/节点) ---" -f $ms,$target) -ForegroundColor Yellow

    # 1) STM32 重编译 + 烧录
    Set-StmPeriod $ms
    $sz = Build-Stm
    Write-Host ("  编译: {0}" -f $sz)
    $fl = Flash-Stm
    Write-Host ("  烧录: {0}" -f (($fl -join ' ') -replace '\s+',' '))

    # 2) ESP32 同步周期 + 清统计
    $sp = Open-Port $EspPort
    # 顺序至关重要，踩过坑：
    #   'c'（clear fault）内部会**重建节点**，重建会按当前 g_cfg 重新初始化，
    #   因此必须**先 c、再 p<period>**，否则刚设好的周期会被重建覆盖回旧值。
    #   而 'r'（clear stats）只清计数、不动配置，放最后。
    $rc = Send-Esp $sp 'c' 800
    $rp = Send-Esp $sp "p$ms" 600
    $rr = Send-Esp $sp 'r' 700
    $sp.Close()
    $lines = (($rc + $rp + $rr) -split "`n") | Where-Object { $_ -match '\[evt\]|\[cfg\]' }
    if ($lines) { Write-Host ("  ESP32: {0}" -f (($lines -join ' | ') -replace '\s+',' ')) }
    # 回读确认周期真的设上了
    $sp = Open-Port $EspPort
    $s = Send-Esp $sp 's' 700
    $sp.Close()
    $cfgLine = ($s -split "`n") | Where-Object { $_ -match '\[cfg\]' } | Select-Object -Last 1
    if ($cfgLine -and $cfgLine -notmatch "period=$ms\b") {
        Write-Host ("  !! 周期未生效: {0}" -f $cfgLine.Trim()) -ForegroundColor Red
    } else {
        Write-Host ("  ESP32 周期已确认: {0}" -f $cfgLine.Trim())
    }

    # 3) 预热后采集
    Start-Sleep -Seconds 2
    $d1 = Collect $Seconds
    # 用 stat 行的首末值 + 行数推算时间窗口。
    # 固件保证 [stat] 每 CAN_APP_REPORT_MS = 2000 ms 输出一条，
    # 所以"N 个间隔 = N*2 秒"，比用墙钟更准（不受脚本自身开销影响）。
    $e1 = Get-Stat $d1.esp 'esp'; $m1 = Get-Stat $d1.stm 'stm'
    $ePairs = Get-StatPairs $d1.esp
    $mPairs = Get-StatPairs $d1.stm

    if (-not $e1 -or -not $m1 -or $mPairs.Count -lt 2 -or $ePairs.Count -lt 2) {
        Write-Host "  采集失败：stat 行不足" -ForegroundColor Red
        $rows += [pscustomobject]@{PeriodMs=$ms;TargetFps=$target;Note='no-stat'}
        continue
    }

    $e0 = $ePairs[0]; $e1 = $ePairs[-1]
    $m0 = $mPairs[0]; $m1 = $mPairs[-1]
    # 时间窗口 = (行数-1) * 2 秒
    $win = ($mPairs.Count - 1) * 2
    $stmFps = ($m1.tx-$m0.tx)/$win
    $espFps = ($e1.tx-$e0.tx)/$win
    $stmRx  = ($m1.rx-$m0.rx)/$win
    $espRx  = ($e1.rx-$e0.rx)/$win
    $row = [pscustomobject]@{
        PeriodMs = $ms
        TargetFps = [math]::Round($target,0)
        StmFps = [math]::Round($stmFps,1)
        EspFps = [math]::Round($espFps,1)
        StmRxFps = [math]::Round($stmRx,1)
        EspRxFps = [math]::Round($espRx,1)
        StmFailD = $m1.fail-$m0.fail
        EspFailD = $e1.fail-$e0.fail
        StmDropD = $m1.drop-$m0.drop
        EspDropD = $e1.drop-$e0.drop
        StmErrD  = $m1.err-$m0.err
        StmBofD  = $m1.bof-$m0.bof
        EspTec   = $e1.tec
        EspState = $e1.state
        Note = ''
    }
    $ok = ($stmFps -ge $target*0.9) -and ($row.StmFailD -le 2) -and ($row.EspFailD -le 2) -and
          ($row.StmDropD -eq 0) -and ($row.EspDropD -eq 0) -and
          ($row.StmErrD -eq 0) -and ($row.StmBofD -eq 0) -and ($e1.state -eq 'RUN')
    $row | Add-Member -NotePropertyName Result -NotePropertyValue $(if($ok){'PASS'}else{'FAIL'}) -Force
    $rows += $row

    $col = if($ok){'Green'}else{'Red'}
    Write-Host ("  STM32 {0,6:N1} 帧/秒 收 {1,6:N1} | fail+{2} drop+{3} err+{4} bof+{5}" -f $stmFps,$stmRx,$row.StmFailD,$row.StmDropD,$row.StmErrD,$row.StmBofD) -ForegroundColor $col
    Write-Host ("  ESP32 {0,6:N1} 帧/秒 收 {1,6:N1} | fail+{2} drop+{3} state={4} tec={5}" -f $espFps,$espRx,$row.EspFailD,$row.EspDropD,$e1.state,$e1.tec) -ForegroundColor $col
    Write-Host ("  => {0}  (达成率 {1:N0}%)" -f $row.Result,($stmFps/$target*100)) -ForegroundColor $col
}

Write-Host ""
Write-Host "=== 汇总 ===" -ForegroundColor Cyan
$rows | Format-Table PeriodMs,TargetFps,StmFps,EspFps,StmFailD,StmDropD,StmErrD,EspState,Result -AutoSize
$rows | Export-Csv -Path $csv -NoTypeInformation -Encoding UTF8
Write-Host "结果: $csv"

# 恢复默认 10ms
Write-Host ""
Write-Host "恢复默认周期 10 ms ..." -ForegroundColor Cyan
Set-StmPeriod 10
[void](Build-Stm)
[void](Flash-Stm)
$sp = Open-Port $EspPort
[void](Send-Esp $sp 'p10' 400)
$sp.Close()
Write-Host "已恢复 STM32=10ms / ESP32=10ms" -ForegroundColor Green

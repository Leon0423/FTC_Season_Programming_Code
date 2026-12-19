<#
.SYNOPSIS
    FTC Velocity PIDF Auto-Tuner CLI (via Bylazar Panels WebSocket)
.DESCRIPTION
    Connects to a Control Hub running Bylazar Panels over Wi-Fi, automatically identifies
    feedforward (kF), sweeps proportional gain (kP) with fine refinement, optionally tests kI,
    and prints the ready-to-paste PIDFCoefficients line (or optionally updates Config.java).
.EXAMPLE
    .\auto_tune_pidf.ps1
    .\auto_tune_pidf.ps1 -LowRpm 2500 -HighRpm 3800 -AutoWriteConfig
#>
param(
    [string]$HostIp = "192.168.43.1",
    [int]$WsPort = 8002,
    [string]$OpModeName = "Flywheel PIDF Tuner (Panels)",
    [string]$ConfigClass = "FlywheelPIDFTuner",
    [double]$InitKf = 12.0,
    [double]$LowRpm = 2500.0,
    [double]$HighRpm = 3800.0,
    [double]$BaseRpm = 2000.0,
    [double]$MaxOvershootPct = 3.0,
    [double]$SettleTolRpm = 50.0,
    [double[]]$KpCandidates = @(15, 30, 50, 75, 100, 130),
    [switch]$TestKi,
    [switch]$AutoWriteConfig
)

$ErrorActionPreference = "Stop"

Add-Type -TypeDefinition @"
using System;
using System.Collections.Concurrent;
using System.IO;
using System.Net.WebSockets;
using System.Text;
using System.Threading;
using System.Threading.Tasks;

public class PanelsAutoTuneWs : IDisposable {
    private ClientWebSocket ws = new ClientWebSocket();
    private CancellationTokenSource cts = new CancellationTokenSource();
    public ConcurrentQueue<string> Incoming = new ConcurrentQueue<string>();
    private Task recvTask;

    public void Connect(string url) {
        ws.ConnectAsync(new Uri(url), cts.Token).GetAwaiter().GetResult();
        recvTask = Task.Run((Func<Task>)ReceiveLoop);
    }

    private async Task ReceiveLoop() {
        byte[] buf = new byte[65536];
        while (!cts.IsCancellationRequested && ws.State == WebSocketState.Open) {
            try {
                using (var ms = new MemoryStream()) {
                    WebSocketReceiveResult res;
                    do {
                        res = await ws.ReceiveAsync(new ArraySegment<byte>(buf), cts.Token);
                        if (res.MessageType == WebSocketMessageType.Close) return;
                        ms.Write(buf, 0, res.Count);
                    } while (!res.EndOfMessage);
                    Incoming.Enqueue(Encoding.UTF8.GetString(ms.ToArray()));
                }
            } catch {
                return;
            }
        }
    }

    public void Send(string text) {
        byte[] bytes = Encoding.UTF8.GetBytes(text);
        ws.SendAsync(new ArraySegment<byte>(bytes), WebSocketMessageType.Text, true, cts.Token).GetAwaiter().GetResult();
    }

    public bool TryDequeue(out string msg) { return Incoming.TryDequeue(out msg); }

    public void Dispose() {
        try { cts.Cancel(); } catch {}
        try { ws.Abort(); } catch {}
        try { ws.Dispose(); } catch {}
    }
}
"@

$client = New-Object PanelsAutoTuneWs
$client.Connect("ws://${HostIp}:${WsPort}/")
Write-Host "[OK] Connected to Panels ws://${HostIp}:${WsPort}/" -ForegroundColor Green

function Send-WsJson($obj) {
    $client.Send(($obj | ConvertTo-Json -Depth 10 -Compress))
}

$fieldIds = @{}
Start-Sleep -Milliseconds 1200
$rawMsg = $null
while ($client.TryDequeue([ref]$rawMsg)) {
    try {
        $m = $rawMsg | ConvertFrom-Json
        if ($m.pluginID -eq "com.bylazar.configurables" -and ($m.messageID -eq "initialConfigurables" -or $m.messageID -eq "configurables")) {
            $items = $m.data.$ConfigClass
            if ($null -ne $items) {
                foreach ($it in $items) { $fieldIds[$it.fieldName] = $it.id }
            }
        }
    } catch {}
}

if ($fieldIds.Count -lt 5) {
    $client.Dispose()
    throw "Could not find required @Configurable fields in '$ConfigClass'. Found: $($fieldIds.Keys -join ', ')"
}

function Set-Fields([hashtable]$map) {
    $items = New-Object System.Collections.ArrayList
    foreach ($k in $map.Keys) {
        [void]$items.Add("{`"id`":`"$($fieldIds[$k])`",`"newValueString`":`"$($map[$k])`"}")
    }
    $arrJson = "[" + ($items -join ",") + "]"
    $client.Send("{`"pluginID`":`"com.bylazar.configurables`",`"messageID`":`"updatedConfigurable`",`"data`":$arrJson}")
}

function Collect-Samples([double]$durationSec) {
    $tmp = $null
    while ($client.TryDequeue([ref]$tmp)) {}
    $samples = New-Object System.Collections.ArrayList
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    while ($sw.Elapsed.TotalSeconds -lt $durationSec) {
        $raw = $null
        $gotAny = $false
        while ($client.TryDequeue([ref]$raw)) {
            $gotAny = $true
            try {
                $m = $raw | ConvertFrom-Json
                if ($m.pluginID -eq "com.bylazar.telemetry" -and $m.data -is [System.Array]) {
                    $tRpm = $null; $cRpm = $null
                    foreach ($line in $m.data) {
                        $s = "$line"
                        if ($s -match 'targetRPM\s*[:=]\s*([-0-9.]+)') { $tRpm = [double]$Matches[1] }
                        elseif ($s -match 'currentRPM\s*[:=]\s*([-0-9.]+)') { $cRpm = [double]$Matches[1] }
                    }
                    if ($null -ne $cRpm) {
                        [void]$samples.Add([PSCustomObject]@{ t = $sw.Elapsed.TotalSeconds; target = $tRpm; current = $cRpm })
                    }
                }
            } catch {}
        }
        if (-not $gotAny) { Start-Sleep -Milliseconds 10 }
    }
    return $samples
}

function Analyze-Step($samples, [double]$startRpm, [double]$targetRpm) {
    $step = $targetRpm - $startRpm
    $thresh90 = $startRpm + 0.90 * $step
    $rise90 = $null; $maxRpm = -1e9; $settle = 0.0
    foreach ($p in $samples) {
        if ($null -eq $rise90 -and $step -gt 0 -and $p.current -ge $thresh90) { $rise90 = $p.t }
        if ($p.current -gt $maxRpm) { $maxRpm = $p.current }
        if ([Math]::Abs($targetRpm - $p.current) -gt $SettleTolRpm) { $settle = $p.t }
    }
    $overshoot = [Math]::Max(0.0, $maxRpm - $targetRpm)
    $overshootPct = if ($step -gt 0) { $overshoot / $step * 100.0 } else { 0.0 }
    $maxT = $samples[$samples.Count - 1].t
    $tail = $samples | Where-Object { $_.t -ge ($maxT - 0.9) }
    $mean = ($tail | Measure-Object -Property current -Average).Average
    $var = 0.0
    foreach ($p in $tail) { $var += [Math]::Pow($p.current - $mean, 2) }
    $std = if ($tail.Count -gt 1) { [Math]::Sqrt($var / $tail.Count) } else { 0.0 }
    $ssErr = $targetRpm - $mean
    $osPenalty = if ($overshootPct -gt $MaxOvershootPct) { 50.0 + ($overshootPct - $MaxOvershootPct) * 25.0 } else { $overshootPct * 1.5 }
    $riseVal = if ($null -ne $rise90) { $rise90 } else { 9.99 }
    $score = $settle * 10.0 + $riseVal * 6.0 + $osPenalty + [Math]::Abs($ssErr) * 0.12 + $std * 0.15
    return [PSCustomObject]@{
        rise90 = $riseVal; maxRpm = $maxRpm; overshoot = $overshoot; overshootPct = $overshootPct
        settle = $settle; ssMean = $mean; ssErr = $ssErr; ssStd = $std; score = $score
    }
}

$best = $null
try {
    Set-Fields @{ targetRPM = 0; kp = 15; ki = 0; kd = 0; kf = $InitKf }
    Start-Sleep -Milliseconds 150
    Send-WsJson @{ pluginID = "com.bylazar.opmodecontrol"; messageID = "initOpMode"; data = $OpModeName }
    Start-Sleep -Milliseconds 1100
    Send-WsJson @{ pluginID = "com.bylazar.opmodecontrol"; messageID = "startActiveOpMode"; data = "" }
    Start-Sleep -Milliseconds 400

    Write-Host "`n[Stage 0] Safety check (1500 RPM)..." -ForegroundColor Cyan
    Set-Fields @{ kp = 15; ki = 0; kd = 0; kf = $InitKf; targetRPM = 1500 }
    $s0 = Collect-Samples 2.0
    if ($s0.Count -lt 3) { throw "No telemetry received! Aborting safely." }
    $avg0 = ($s0 | Select-Object -Last 5 | Measure-Object -Property current -Average).Average
    if ($avg0 -lt 200) { throw "Flywheel RPM too low ($avg0). Check motor/encoder direction!" }
    Write-Host ("  OK: {0:F1} RPM ({1} samples)" -f $avg0, $s0.Count)

    Write-Host "`n[Stage 1] Feedforward kF Identification..." -ForegroundColor Cyan
    Set-Fields @{ kp = 30; ki = 0; kd = 0; kf = $InitKf; targetRPM = $LowRpm }
    $null = Collect-Samples 1.6
    Set-Fields @{ kp = 0; kf = $InitKf; targetRPM = $LowRpm }
    $sFF1 = Collect-Samples 2.8
    $avg1 = ($sFF1 | Where-Object { $_.t -ge 1.8 } | Measure-Object -Property current -Average).Average
    $kfLow = $InitKf * ($LowRpm / [Math]::Max(100.0, $avg1))
    Write-Host ("  Low  {0} RPM (kF={1:F2}) -> {2:F1} RPM => kF={3:F3}" -f $LowRpm, $InitKf, $avg1, $kfLow)

    $kfTest = [Math]::Round($kfLow, 2)
    Set-Fields @{ kp = 30; kf = $kfTest; targetRPM = $HighRpm }
    $null = Collect-Samples 1.5
    Set-Fields @{ kp = 0; kf = $kfTest; targetRPM = $HighRpm }
    $sFF2 = Collect-Samples 2.8
    $avg2 = ($sFF2 | Where-Object { $_.t -ge 1.8 } | Measure-Object -Property current -Average).Average
    $kfHigh = $kfTest * ($HighRpm / [Math]::Max(100.0, $avg2))
    $kfOpt = [Math]::Round(($kfLow + $kfHigh) / 2.0, 2)
    Write-Host ("  High {0} RPM (kF={1:F2}) -> {2:F1} RPM => kF={3:F3}" -f $HighRpm, $kfTest, $avg2, $kfHigh)
    Write-Host ("  ==> Optimal kF = {0:F2}" -f $kfOpt) -ForegroundColor Green

    Write-Host "`n[Stage 2] kP Sweep ($BaseRpm -> $HighRpm RPM)..." -ForegroundColor Cyan
    $trials = New-Object System.Collections.ArrayList
    foreach ($kpVal in $KpCandidates) {
        Set-Fields @{ kp = 40; ki = 0; kd = 0; kf = $kfOpt; targetRPM = $BaseRpm }
        $sBase = Collect-Samples 1.8
        $baseActual = ($sBase | Select-Object -Last 3 | Measure-Object -Property current -Average).Average

        Set-Fields @{ kp = $kpVal; ki = 0; kd = 0; kf = $kfOpt; targetRPM = $HighRpm }
        $sStep = Collect-Samples 2.6
        $r = Analyze-Step $sStep $baseActual $HighRpm
        [void]$trials.Add([PSCustomObject]@{ p = $kpVal; i = 0.0; d = 0.0; f = $kfOpt; r = $r })
        Write-Host ("  P={0,5:F1} I=0.00 F={1,5:F2} | t90={2:F3}s | OS={3,5:F1} ({4,4:F1}%) | settle={5:F3}s | err={6,5:F1} | std={7,4:F1} | score={8,5:F1}" -f $kpVal, $kfOpt, $r.rise90, $r.overshoot, $r.overshootPct, $r.settle, $r.ssErr, $r.ssStd, $r.score)
        if ($r.overshootPct -gt 15.0 -or $r.ssStd -gt 130.0) { break }
    }

    $best = ($trials | Sort-Object { $_.r.score } | Select-Object -First 1)

    if ($TestKi) {
        Write-Host "`n[Stage 3] Testing kI around best P=$($best.p)..." -ForegroundColor Cyan
        foreach ($kiVal in @(0.25, 0.6)) {
            Set-Fields @{ kp = 40; ki = 0; kd = 0; kf = $kfOpt; targetRPM = $BaseRpm }
            $sBase = Collect-Samples 1.8
            $baseActual = ($sBase | Select-Object -Last 3 | Measure-Object -Property current -Average).Average
            Set-Fields @{ kp = $best.p; ki = $kiVal; kd = 0; kf = $kfOpt; targetRPM = $HighRpm }
            $sStep = Collect-Samples 2.6
            $r = Analyze-Step $sStep $baseActual $HighRpm
            [void]$trials.Add([PSCustomObject]@{ p = $best.p; i = $kiVal; d = 0.0; f = $kfOpt; r = $r })
            Write-Host ("  P={0,5:F1} I={1,4:F2} F={2,5:F2} | t90={3:F3}s | OS={4,5:F1} ({5,4:F1}%) | settle={6:F3}s | err={7,5:F1} | score={8,5:F1}" -f $best.p, $kiVal, $kfOpt, $r.rise90, $r.overshoot, $r.overshootPct, $r.settle, $r.ssErr, $r.score)
        }
        $best = ($trials | Sort-Object { $_.r.score } | Select-Object -First 1)
    }

    $javaLine = "public static PIDFCoefficients flywheelPIDF = new PIDFCoefficients({0:F1}, {1:F2}, {2:F2}, {3:F2});" -f $best.p, $best.i, $best.d, $best.f
    Write-Host "`n============================================" -ForegroundColor Green
    Write-Host "BEST PIDF:" -ForegroundColor Green
    Write-Host "  $javaLine" -ForegroundColor Yellow
    Write-Host "============================================" -ForegroundColor Green

    if ($AutoWriteConfig) {
        $configPath = Join-Path (Split-Path (Split-Path $PSScriptRoot -Parent) -Parent) "TeamCode\src\main\java\org\firstinspires\ftc\teamcode\config\Config.java"
        if (Test-Path $configPath) {
            $content = Get-Content $configPath -Raw
            $updated = [regex]::Replace($content, 'public\s+static\s+PIDFCoefficients\s+flywheelPIDF\s*=\s*new\s+PIDFCoefficients\([^)]*\);', $javaLine)
            Set-Content -Path $configPath -Value $updated -NoNewline
            Write-Host "[OK] Updated $configPath" -ForegroundColor Green
        }
    }
} finally {
    try { Set-Fields @{ targetRPM = 0 } } catch {}
    if ($null -ne $best) {
        try { Set-Fields @{ kp = $best.p; ki = $best.i; kd = $best.d; kf = $best.f; targetRPM = 0 } } catch {}
    }
    Start-Sleep -Milliseconds 200
    try { Send-WsJson @{ pluginID = "com.bylazar.opmodecontrol"; messageID = "stopActiveOpMode"; data = "" } } catch {}
    Start-Sleep -Milliseconds 250
    $client.Dispose()
}

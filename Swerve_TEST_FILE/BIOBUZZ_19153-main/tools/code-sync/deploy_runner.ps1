param(
    [Parameter(Mandatory = $true)][string]$ProjectRoot,
    [Parameter(Mandatory = $true)][string]$StatusPath,
    [Parameter(Mandatory = $true)][string]$LogPath,
    [string]$Mode = "install",          # install | compile
    [string]$AdbTarget = "192.168.43.1:5555",
    [string]$AutoConnectWifi = "true",
    [string]$RestartApp = "true",
    [string]$JavaHome = "",
    [string]$AdbExe = ""
)

$ErrorActionPreference = "Continue"
$utf8NoBom = New-Object System.Text.UTF8Encoding($false)
$startedAt = (Get-Date).ToString("HH:mm:ss")

function Write-Log([string]$msg) {
    $ts = (Get-Date).ToString("HH:mm:ss")
    $line = "[$ts] $msg`r`n"
    [System.IO.File]::AppendAllText($LogPath, $line, $utf8NoBom)
}

function Save-Status([string]$state, [string]$phase, [int]$exitCode) {
    $obj = @{
        state       = $state
        phase       = $phase
        mode        = $Mode
        exitCode    = $exitCode
        pid         = $PID
        projectRoot = $ProjectRoot
        startedAt   = $startedAt
        finishedAt  = if ($state -eq "running") { "" } else { (Get-Date).ToString("HH:mm:ss") }
    }
    $json = $obj | ConvertTo-Json -Compress
    [System.IO.File]::WriteAllText($StatusPath, $json, $utf8NoBom)
}

function Run-ProcessLogged([string]$filePath, [string]$arguments, [string]$workDir) {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = $filePath
    $psi.Arguments = $arguments
    $psi.WorkingDirectory = $workDir
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true
    $psi.StandardOutputEncoding = [System.Text.Encoding]::UTF8
    $psi.StandardErrorEncoding = [System.Text.Encoding]::UTF8

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    [void]$proc.Start()

    $outTask = $proc.StandardOutput.ReadToEndAsync()
    $errTask = $proc.StandardError.ReadToEndAsync()

    while (-not $proc.HasExited) {
        Start-Sleep -Milliseconds 150
    }
    $proc.WaitForExit()
    $outTxt = $outTask.Result
    $errTxt = $errTask.Result
    if (-not [string]::IsNullOrWhiteSpace($outTxt)) {
        [System.IO.File]::AppendAllText($LogPath, ($outTxt.TrimEnd() + "`r`n"), $utf8NoBom)
    }
    if (-not [string]::IsNullOrWhiteSpace($errTxt)) {
        [System.IO.File]::AppendAllText($LogPath, ($errTxt.TrimEnd() + "`r`n"), $utf8NoBom)
    }
    return $proc.ExitCode
}

function Run-GradleStreaming([string]$gradlewPath, [string]$gradleArgs, [string]$workDir) {
    $psi = New-Object System.Diagnostics.ProcessStartInfo
    $psi.FileName = "cmd.exe"
    $psi.Arguments = "/c `"`"$gradlewPath`" $gradleArgs`""
    $psi.WorkingDirectory = $workDir
    $psi.UseShellExecute = $false
    $psi.RedirectStandardOutput = $true
    $psi.RedirectStandardError = $true
    $psi.CreateNoWindow = $true

    $proc = New-Object System.Diagnostics.Process
    $proc.StartInfo = $psi
    [void]$proc.Start()

    # Stream stdout line-by-line so the browser sees live Gradle progress
    $errTask = $proc.StandardError.ReadToEndAsync()
    while ($null -ne ($line = $proc.StandardOutput.ReadLine())) {
        [System.IO.File]::AppendAllText($LogPath, ($line + "`r`n"), $utf8NoBom)
    }
    $proc.WaitForExit()
    $errTxt = $errTask.Result
    if (-not [string]::IsNullOrWhiteSpace($errTxt)) {
        [System.IO.File]::AppendAllText($LogPath, ($errTxt.TrimEnd() + "`r`n"), $utf8NoBom)
    }
    return $proc.ExitCode
}

function Get-OnlineAdbDevices([string]$adb) {
    $out = & $adb devices 2>&1
    $online = @()
    foreach ($line in $out) {
        $s = [string]$line
        if ($s -match '^([^\s]+)\s+device\b') {
            $online += $matches[1]
        }
    }
    return $online
}

try {
    [System.IO.File]::WriteAllText($LogPath, "", $utf8NoBom)
    Save-Status "running" "檢查建置環境..." -1

    Write-Log "=== FTC #19153 程式建置與載入服務 ==="
    Write-Log "專案目錄：$ProjectRoot"
    Write-Log "執行模式：$Mode"

    if (-not [string]::IsNullOrWhiteSpace($JavaHome)) {
        $env:JAVA_HOME = $JavaHome
        $env:PATH = "$JavaHome\bin;$env:PATH"
        Write-Log "JAVA_HOME：$JavaHome"
    } else {
        Write-Log "[警告] 未偵測到 JAVA_HOME，將嘗試使用系統預設 java"
    }

    $gradlew = Join-Path $ProjectRoot "gradlew.bat"
    if (-not (Test-Path $gradlew)) {
        Write-Log "[錯誤] 找不到 gradlew.bat：$gradlew"
        Save-Status "failed" "找不到 gradlew.bat" 1
        exit 1
    }

    if ($Mode -eq "install") {
        Save-Status "running" "偵測 Control Hub 連線..." -1
        if ([string]::IsNullOrWhiteSpace($AdbExe) -or -not (Test-Path $AdbExe)) {
            Write-Log "[錯誤] 找不到 adb.exe，請確認 Android SDK (local.properties) 已安裝"
            Save-Status "failed" "找不到 adb.exe" 1
            exit 1
        }
        Write-Log "ADB：$AdbExe"
        $devices = Get-OnlineAdbDevices $AdbExe

        if ($devices.Count -eq 0 -and $AutoConnectWifi -eq "true" -and -not [string]::IsNullOrWhiteSpace($AdbTarget)) {
            Write-Log "尚未偵測到 USB 裝置，嘗試透過 Wi-Fi ADB 連線至 $AdbTarget ..."
            [void](Run-ProcessLogged $AdbExe "connect $AdbTarget" $ProjectRoot)
            Start-Sleep -Milliseconds 400
            $devices = Get-OnlineAdbDevices $AdbExe
        }

        if ($devices.Count -eq 0) {
            Write-Log "[失敗] 未偵測到任何在線的 Control Hub 裝置！"
            Write-Log "請確認：(1) 已接上 USB-C 傳輸線，或 (2) 電腦已連上 Control Hub Wi-Fi (192.168.43.1) 並點「連線 Wi-Fi ADB」。"
            Save-Status "failed" "未偵測到 Control Hub" 2
            exit 2
        }
        Write-Log ("已連線裝置：" + ($devices -join ", "))
    }

    $gradleTask = if ($Mode -eq "compile") { ":TeamCode:compileDebugJavaWithJavac" } else { ":TeamCode:installDebug" }
    $phaseName = if ($Mode -eq "compile") { "Gradle 編譯檢查中..." } else { "Gradle 編譯並安裝至機器..." }
    Save-Status "running" $phaseName -1
    Write-Log "執行：gradlew.bat $gradleTask --console=plain"

    $code = Run-GradleStreaming $gradlew "$gradleTask --console=plain" $ProjectRoot
    if ($code -ne 0) {
        Write-Log "[失敗] Gradle 結束代碼：$code"
        Save-Status "failed" "建置或安裝失敗 (代碼 $code)" $code
        exit $code
    }

    if ($Mode -eq "install" -and $RestartApp -eq "true" -and -not [string]::IsNullOrWhiteSpace($AdbExe) -and (Test-Path $AdbExe)) {
        Save-Status "running" "重啟 Robot Controller App..." -1
        Write-Log "正在重啟 Control Hub 上的 FTC Robot Controller..."
        [void](Run-ProcessLogged $AdbExe "shell am force-stop com.qualcomm.ftcrobotcontroller" $ProjectRoot)
        Start-Sleep -Milliseconds 300
        [void](Run-ProcessLogged $AdbExe "shell am start -n com.qualcomm.ftcrobotcontroller/org.firstinspires.ftc.robotcontroller.internal.FtcRobotControllerActivity" $ProjectRoot)
    }

    Write-Log ("✓ 完成！程式已成功" + $(if ($Mode -eq "compile") { "通過編譯驗證。" } else { "載入至機器（Control Hub）！" }))
    Save-Status "success" $(if ($Mode -eq "compile") { "編譯驗證通過" } else { "已載入程式到機器" }) 0
    exit 0
} catch {
    Write-Log ("[例外錯誤] " + $_.Exception.Message)
    Save-Status "failed" "執行發生例外" 99
    exit 99
}

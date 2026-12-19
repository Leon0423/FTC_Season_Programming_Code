<#
.SYNOPSIS
    FTC Control Hub 一鍵診斷與管理中心
#>
param(
    [string]$ProjectDir = "C:\Users\yaoqi\Desktop\Quickstart-master",
    [string]$HubIp = "192.168.43.1",
    [string]$JavaHome = "C:\Program Files\Java\jdk-25"
)

$adb = Get-Command adb -ErrorAction SilentlyContinue | Select-Object -ExpandProperty Source
if (-not $adb) { $adb = "$env:LOCALAPPDATA\Android\Sdk\platform-tools\adb.exe" }

function Get-TargetDevice {
    $lines = & $adb devices | Select-String -Pattern "\tdevice$"
    if (-not $lines) { return $null }
    return ($lines[0].ToString() -split "\s+")[0]
}

function Show-Header {
    Clear-Host
    Write-Host "==========================================================" -ForegroundColor Cyan
    Write-Host "          FTC Control Hub 一鍵診斷與管理工具箱            " -ForegroundColor Cyan
    Write-Host "==========================================================" -ForegroundColor Cyan
    $dev = Get-TargetDevice
    if ($dev) {
        Write-Host " 目前 ADB 裝置：$dev" -ForegroundColor Green
    } else {
        Write-Host " 目前 ADB 裝置：未連線（請插 USB 或選 [1] 連線 Wi-Fi）" -ForegroundColor Yellow
    }
    Write-Host " 專案目錄：$ProjectDir" -ForegroundColor DarkGray
    Write-Host "----------------------------------------------------------" -ForegroundColor DarkGray
    Write-Host " [1] 一鍵無線 ADB 連線 + 檢查 Panels / RC 網路狀態"
    Write-Host " [2] 一鍵無線編譯並部署最新 TeamCode APK"
    Write-Host " [3] 一鍵清除殘留 OnBotJava（修復 Sloth ClassNotFoundException）"
    Write-Host " [4] 即時錯誤日誌監控（Live Error / Crash Logcat）"
    Write-Host " [5] 匯出目前 Robot Controller 錯誤日誌到桌面"
    Write-Host " [6] 重啟 Robot Controller App"
    Write-Host " [7] 在瀏覽器開啟 Panels (http://${HubIp}:8001)"
    Write-Host " [0] 離開"
    Write-Host "==========================================================" -ForegroundColor Cyan
}

while ($true) {
    Show-Header
    $choice = Read-Host "請選擇功能編號"

    switch ($choice) {
        "1" {
            Write-Host "`n正在連線 ${HubIp}:5555 ..." -ForegroundColor Cyan
            & $adb connect "${HubIp}:5555"
            foreach ($p in @(8001, 8002, 8080)) {
                $t = Test-NetConnection -ComputerName $HubIp -Port $p -WarningAction SilentlyContinue
                $st = if ($t.TcpTestSucceeded) { "開啟 (OK)" } else { "無回應" }
                $col = if ($t.TcpTestSucceeded) { "Green" } else { "Yellow" }
                Write-Host ("  Port {0}: {1}" -f $p, $st) -ForegroundColor $col
            }
            Pause
        }
        "2" {
            $dev = Get-TargetDevice
            if (-not $dev) {
                & $adb connect "${HubIp}:5555" | Out-Null
                $dev = Get-TargetDevice
            }
            if (-not $dev) {
                Write-Host "找不到已連線的 Control Hub！" -ForegroundColor Red
                Pause; continue
            }
            Write-Host "`n[1/3] 編譯 TeamCode Debug APK..." -ForegroundColor Cyan
            Push-Location $ProjectDir
            try {
                if (Test-Path $JavaHome) { $env:JAVA_HOME = $JavaHome }
                & .\gradlew.bat :TeamCode:assembleDebug --offline
                if ($LASTEXITCODE -ne 0) {
                    Write-Host "編譯失敗！嘗試改用連線模式編譯..." -ForegroundColor Yellow
                    & .\gradlew.bat :TeamCode:assembleDebug
                }
                if ($LASTEXITCODE -eq 0) {
                    $apk = Join-Path $ProjectDir "TeamCode\build\outputs\apk\debug\TeamCode-debug.apk"
                    Write-Host "`n[2/3] 安裝 APK 至 $dev ..." -ForegroundColor Cyan
                    & $adb -s $dev install -r $apk
                    if ($LASTEXITCODE -eq 0) {
                        Write-Host "`n[3/3] 重啟 Robot Controller..." -ForegroundColor Cyan
                        & $adb -s $dev shell "monkey -p com.qualcomm.ftcrobotcontroller -c android.intent.category.LAUNCHER 1" | Out-Null
                        Write-Host "[完成] 部署成功！" -ForegroundColor Green
                    }
                }
            } finally { Pop-Location }
            Pause
        }
        "3" {
            $dev = Get-TargetDevice
            if (-not $dev) { Write-Host "尚未連線 Control Hub！" -ForegroundColor Red; Pause; continue }
            Write-Host "`n正在刪除 /sdcard/FIRST/java/build 與 /sdcard/FIRST/java/src ..." -ForegroundColor Yellow
            & $adb -s $dev shell "rm -rf /sdcard/FIRST/java/build /sdcard/FIRST/java/src"
            & $adb -s $dev shell "am force-stop com.qualcomm.ftcrobotcontroller"
            Start-Sleep -Seconds 1
            & $adb -s $dev shell "monkey -p com.qualcomm.ftcrobotcontroller -c android.intent.category.LAUNCHER 1" | Out-Null
            Write-Host "[完成] 已清除舊 OnBotJava 並重啟 Robot Controller！" -ForegroundColor Green
            Pause
        }
        "4" {
            $dev = Get-TargetDevice
            if (-not $dev) { Write-Host "尚未連線 Control Hub！" -ForegroundColor Red; Pause; continue }
            Write-Host "`n開始即時監控錯誤與 Crash（按 Ctrl+C 結束返回選單）..." -ForegroundColor Cyan
            & $adb -s $dev logcat -v time *:E OpModeManager:W RobotCore:W Sinister:W AndroidRuntime:E
            Pause
        }
        "5" {
            $dev = Get-TargetDevice
            if (-not $dev) { Write-Host "尚未連線 Control Hub！" -ForegroundColor Red; Pause; continue }
            $outFile = Join-Path ([Environment]::GetFolderPath("Desktop")) ("ftc_log_" + (Get-Date -Format "yyyyMMdd_HHmmss") + ".txt")
            & $adb -s $dev logcat -d -v time | Out-File -FilePath $outFile -Encoding UTF8
            Write-Host "[完成] 日誌已匯出至：$outFile" -ForegroundColor Green
            Pause
        }
        "6" {
            $dev = Get-TargetDevice
            if (-not $dev) { Write-Host "尚未連線 Control Hub！" -ForegroundColor Red; Pause; continue }
            & $adb -s $dev shell "am force-stop com.qualcomm.ftcrobotcontroller"
            Start-Sleep -Seconds 1
            & $adb -s $dev shell "monkey -p com.qualcomm.ftcrobotcontroller -c android.intent.category.LAUNCHER 1" | Out-Null
            Write-Host "[完成] 已重啟 Robot Controller App。" -ForegroundColor Green
            Pause
        }
        "7" {
            Start-Process "http://${HubIp}:8001"
        }
        "0" { break }
        default { Write-Host "無效的選項" -ForegroundColor Yellow; Start-Sleep -Milliseconds 600 }
    }
}

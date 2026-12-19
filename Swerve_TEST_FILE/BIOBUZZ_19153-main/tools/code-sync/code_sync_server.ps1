param(
    [int]$Port = 8765,
    [string]$DefaultProject = "",
    [switch]$NoOpenBrowser
)

$ErrorActionPreference = "Stop"
$toolsRoot = Split-Path -Parent $PSScriptRoot
$bundleRoot = Split-Path -Parent $toolsRoot
$utf8NoBom = New-Object System.Text.UTF8Encoding($false)

# 自動註冊 / 更新 Windows 自訂協定 ftc-codesync://，讓瀏覽器右上角「綁定程式碼」可直接啟動本機 .bat（搬移資料夾亦自動更新路徑）
function Register-CodeSyncProtocol([string]$scriptDir) {
    try {
        $batPath = Join-Path $scriptDir "啟動程式碼自動更新.bat"
        if (-not (Test-Path $batPath)) { return }
        $baseKey = "HKCU:\Software\Classes\ftc-codesync"
        $cmdKey = "$baseKey\shell\open\command"
        New-Item -Path $cmdKey -Force | Out-Null
        Set-ItemProperty -Path $baseKey -Name "(default)" -Value "URL:FTC CodeSync Launcher"
        Set-ItemProperty -Path $baseKey -Name "URL Protocol" -Value ""
        $cmdVal = "cmd.exe /c `"`"$batPath`" -NoOpenBrowser`""
        Set-ItemProperty -Path $cmdKey -Name "(default)" -Value $cmdVal
    } catch {}
}
Register-CodeSyncProtocol $PSScriptRoot

function Find-FtcProjectRoot([string]$baseDir) {
    $marker = "TeamCode\src\main\java\org\firstinspires\ftc\teamcode"
    # 1. 若 tools 直接放在專案根目錄底下
    if (Test-Path (Join-Path $baseDir $marker)) {
        return $baseDir
    }
    # 2. 優先檢查同層的 SingleSwerve 資料夾
    $preferred = Join-Path $baseDir "SingleSwerve"
    if (Test-Path (Join-Path $preferred $marker)) {
        return $preferred
    }
    # 3. 自動掃描同層所有子資料夾（就算專案資料夾改名也能找到）
    foreach ($dir in (Get-ChildItem -Path $baseDir -Directory -ErrorAction SilentlyContinue)) {
        if (Test-Path (Join-Path $dir.FullName $marker)) {
            return $dir.FullName
        }
    }
    return $preferred
}

if ([string]::IsNullOrWhiteSpace($DefaultProject)) {
    $DefaultProject = Find-FtcProjectRoot $bundleRoot
}

$listener = New-Object System.Net.HttpListener
$prefix = "http://127.0.0.1:$Port/"
$listener.Prefixes.Add($prefix)
try {
    $listener.Start()
} catch {
    Write-Host "[ERROR] 無法綁定 $prefix ：$($_.Exception.Message)" -ForegroundColor Red
    Write-Host "可能已經有一個程式碼自動更新服務正在執行。" -ForegroundColor Yellow
    if (-not $NoOpenBrowser) {
        Start-Process "http://127.0.0.1:$Port/code-sync/index.html"
    }
    exit 0
}

Write-Host "==========================================================" -ForegroundColor Cyan
Write-Host " FTC #19153 程式碼自動更新本機服務已啟動" -ForegroundColor Green
Write-Host " 網址：$prefix`code-sync/index.html" -ForegroundColor White
Write-Host " 預設專案：$DefaultProject" -ForegroundColor Gray
Write-Host " （保持此視窗開啟即可一鍵寫入專案；關閉即停止服務）" -ForegroundColor Yellow
Write-Host "==========================================================" -ForegroundColor Cyan

if (-not $NoOpenBrowser) {
    Start-Process "http://127.0.0.1:$Port/code-sync/index.html"
}

function Send-Json($response, [int]$status, $obj) {
    $json = $obj | ConvertTo-Json -Depth 6 -Compress
    $bytes = $utf8NoBom.GetBytes($json)
    $response.StatusCode = $status
    $response.ContentType = "application/json; charset=utf-8"
    $response.Headers.Add("Access-Control-Allow-Origin", "*")
    $response.Headers.Add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
    $response.Headers.Add("Access-Control-Allow-Headers", "Content-Type")
    $response.Headers.Add("Cache-Control", "no-store")
    $response.ContentLength64 = $bytes.Length
    $response.OutputStream.Write($bytes, 0, $bytes.Length)
    $response.OutputStream.Close()
}

function Get-MimeType([string]$path) {
    switch ([System.IO.Path]::GetExtension($path).ToLowerInvariant()) {
        ".html" { return "text/html; charset=utf-8" }
        ".css"  { return "text/css; charset=utf-8" }
        ".js"   { return "application/javascript; charset=utf-8" }
        ".jpg"  { return "image/jpeg" }
        ".jpeg" { return "image/jpeg" }
        ".png"  { return "image/png" }
        ".webp" { return "image/webp" }
        ".svg"  { return "image/svg+xml" }
        ".json" { return "application/json; charset=utf-8" }
        default { return "application/octet-stream" }
    }
}

function Resolve-SafeJavaPath([string]$projectRoot, [string]$relPath) {
    if ([string]::IsNullOrWhiteSpace($projectRoot) -or [string]::IsNullOrWhiteSpace($relPath)) {
        throw "projectRoot 與 relPath 不可為空"
    }
    $fullRoot = [System.IO.Path]::GetFullPath($projectRoot).TrimEnd('\')
    $combined = [System.IO.Path]::GetFullPath((Join-Path $fullRoot ($relPath -replace '/', '\')))
    if (-not $combined.StartsWith($fullRoot + '\', [System.StringComparison]::OrdinalIgnoreCase)) {
        throw "路徑超出專案目錄範圍：$relPath"
    }
    if (-not $combined.EndsWith(".java", [System.StringComparison]::OrdinalIgnoreCase)) {
        throw "僅允許讀寫 .java 檔案：$relPath"
    }
    return $combined
}

function Find-JavaHome() {
    if (-not [string]::IsNullOrWhiteSpace($env:JAVA_HOME) -and (Test-Path (Join-Path $env:JAVA_HOME "bin\java.exe"))) {
        return $env:JAVA_HOME
    }
    $preferred = @()
    $fallback = @()
    $allDirs = @()
    if (Test-Path "C:\Program Files\Java") {
        $allDirs += Get-ChildItem "C:\Program Files\Java" -Directory -ErrorAction SilentlyContinue | Select-Object -ExpandProperty FullName
    }
    $allDirs += @(
        "C:\Program Files\Android\Android Studio\jbr",
        "C:\Program Files\Eclipse Adoptium\jdk-21",
        "C:\Program Files\Eclipse Adoptium\jdk-17"
    )
    foreach ($dir in $allDirs) {
        if (-not (Test-Path (Join-Path $dir "bin\java.exe"))) { continue }
        $name = Split-Path -Leaf $dir
        if ($name -match '(\d+)') {
            $ver = [int]$matches[1]
            # Gradle 9.1.0 最高穩定支援至 JDK 25；優先挑選 17~25
            if ($ver -ge 17 -and $ver -le 25) {
                $preferred += @{ ver = $ver; dir = $dir }
            } else {
                $fallback += @{ ver = $ver; dir = $dir }
            }
        } else {
            $preferred += @{ ver = 21; dir = $dir }
        }
    }
    if ($preferred.Count -gt 0) {
        return ($preferred | Sort-Object { $_.ver } -Descending | Select-Object -First 1).dir
    }
    if ($fallback.Count -gt 0) {
        return ($fallback | Sort-Object { $_.ver } -Descending | Select-Object -First 1).dir
    }
    return ""
}

function Find-AdbExe([string]$projectRoot) {
    $localProps = Join-Path $projectRoot "local.properties"
    if (Test-Path $localProps) {
        $lines = [System.IO.File]::ReadAllLines($localProps)
        foreach ($ln in $lines) {
            if ($ln -match '^\s*sdk\.dir\s*=\s*(.+)$') {
                $sdkDir = $matches[1].Trim() -replace '\\\\', '\' -replace '\\:', ':'
                $adb = Join-Path $sdkDir "platform-tools\adb.exe"
                if (Test-Path $adb) { return $adb }
            }
        }
    }
    $fallback = Join-Path $env:LOCALAPPDATA "Android\Sdk\platform-tools\adb.exe"
    if (Test-Path $fallback) { return $fallback }
    $cmd = Get-Command "adb.exe" -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return ""
}

$deployStatusPath = Join-Path $PSScriptRoot ".deploy_status.json"
$deployLogPath = Join-Path $PSScriptRoot ".deploy_status.log"
$deployRunnerScript = Join-Path $PSScriptRoot "deploy_runner.ps1"
$deployProc = $null

function Get-DeployStateObj() {
    $isAlive = ($null -ne $deployProc -and -not $deployProc.HasExited)
    $st = @{ state = "idle"; phase = "待機"; mode = "install"; exitCode = 0; startedAt = ""; finishedAt = ""; projectRoot = $DefaultProject }
    if (Test-Path $deployStatusPath) {
        try {
            $loaded = [System.IO.File]::ReadAllText($deployStatusPath, $utf8NoBom) | ConvertFrom-Json
            if ($loaded) {
                $st.state = [string]$loaded.state
                $st.phase = [string]$loaded.phase
                $st.mode = [string]$loaded.mode
                $st.exitCode = [int]$loaded.exitCode
                $st.startedAt = [string]$loaded.startedAt
                $st.finishedAt = [string]$loaded.finishedAt
                if (-not [string]::IsNullOrWhiteSpace([string]$loaded.projectRoot)) {
                    $st.projectRoot = [string]$loaded.projectRoot
                }
            }
        } catch {}
    }
    if ($st.state -eq "running" -and -not $isAlive) {
        # Runner exited unexpectedly before updating status
        $st.state = "failed"
        $st.phase = "部署程序已中止"
    }
    $logTxt = ""
    if (Test-Path $deployLogPath) {
        try {
            $logTxt = [System.IO.File]::ReadAllText($deployLogPath, $utf8NoBom)
            if ($logTxt.Length -gt 24000) {
                $logTxt = "...（較早記錄已省略）...`r`n" + $logTxt.Substring($logTxt.Length - 24000)
            }
        } catch {}
    }
    $st.log = $logTxt
    $st.running = $isAlive
    return $st
}

$lastBackups = @()

while ($listener.IsListening) {
    try {
        $ctx = $listener.GetContext()
        $req = $ctx.Request
        $res = $ctx.Response
        $path = $req.Url.AbsolutePath

        if ($req.HttpMethod -eq "OPTIONS") {
            $res.StatusCode = 204
            $res.Headers.Add("Access-Control-Allow-Origin", "*")
            $res.Headers.Add("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            $res.Headers.Add("Access-Control-Allow-Headers", "Content-Type")
            $res.OutputStream.Close()
            continue
        }

        if ($path -eq "/api/ping") {
            $detected = Find-FtcProjectRoot $bundleRoot
            if (-not [string]::IsNullOrWhiteSpace($detected)) {
                $DefaultProject = $detected
            }
            Send-Json $res 200 @{
                ok = $true
                defaultProject = $DefaultProject
                bundleRoot = $bundleRoot
                canUndo = ($lastBackups.Count -gt 0)
            }
            continue
        }

        if ($path -eq "/api/launch-hub" -and ($req.HttpMethod -eq "GET" -or $req.HttpMethod -eq "POST")) {
            $hubDir = Join-Path $toolsRoot "hub-manager"
            $hubBat = Join-Path $hubDir "啟動Hub工具箱.bat"
            if (-not (Test-Path -LiteralPath $hubBat)) {
                Send-Json $res 404 @{ ok = $false; error = "找不到 $hubBat" }
                continue
            }
            Start-Process -FilePath "cmd.exe" -ArgumentList @("/c", "start", """Control Hub 工具箱""", "`"$hubBat`"") -WorkingDirectory $hubDir
            Send-Json $res 200 @{ ok = $true; launched = $hubBat }
            continue
        }

        if ($path -eq "/api/opmodes/list" -and ($req.HttpMethod -eq "GET" -or $req.HttpMethod -eq "POST")) {
            $testsDir = Join-Path $DefaultProject "TeamCode\src\main\java\org\firstinspires\ftc\teamcode\tests"
            $items = @()
            if (Test-Path -LiteralPath $testsDir) {
                $files = Get-ChildItem -LiteralPath $testsDir -Filter "*.java" | Sort-Object Name
                foreach ($f in $files) {
                    $raw = Get-Content -LiteralPath $f.FullName -Raw -Encoding UTF8
                    if ($raw -match "@(?:TeleOp|Autonomous)\b") {
                        $opName = $f.BaseName
                        if ($raw -match '@(?:TeleOp|Autonomous)\s*\([^)]*name\s*=\s*"([^"]+)"') { $opName = $Matches[1] }
                        $kind = if ($raw -match "@Autonomous\b") { "Autonomous" } else { "TeleOp" }
                        $isDisabled = [bool]($raw -match "(?m)^\s*@Disabled\b")
                        $items += @{
                            file = $f.Name
                            relPath = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/tests/" + $f.Name
                            opName = $opName
                            kind = $kind
                            disabled = $isDisabled
                        }
                    }
                }
            }
            Send-Json $res 200 @{ ok = $true; items = $items; projectRoot = $DefaultProject }
            continue
        }

        if ($path -eq "/api/opmodes/set-disabled" -and $req.HttpMethod -eq "POST") {
            $reader = [System.IO.StreamReader]::new($req.InputStream, [System.Text.Encoding]::UTF8)
            $rawBody = $reader.ReadToEnd()
            $reader.Close()
            $body = $rawBody | ConvertFrom-Json
            $targets = $body.files
            $disable = [bool]$body.disabled
            $updated = @()
            foreach ($fileName in $targets) {
                $full = Join-Path $DefaultProject ("TeamCode\src\main\java\org\firstinspires\ftc\teamcode\tests\" + $fileName)
                if (-not (Test-Path -LiteralPath $full)) { continue }
                $raw = Get-Content -LiteralPath $full -Raw -Encoding UTF8
                if ($disable) {
                    if ($raw -notmatch "import\s+com\.qualcomm\.robotcore\.eventloop\.opmode\.Disabled;") {
                        $raw = $raw -replace "(package\s+[^;]+;\s*\r?\n)", "`$1import com.qualcomm.robotcore.eventloop.opmode.Disabled;`r`n"
                    }
                    if ($raw -notmatch "(?m)^\s*@Disabled\b") {
                        $raw = $raw -replace "(?m)^(\s*@(?:TeleOp|Autonomous)\b)", "@Disabled`r`n`$1"
                    }
                } else {
                    $raw = [regex]::Replace($raw, "(?m)^\s*@Disabled\s*\r?\n", "")
                }
                [System.IO.File]::WriteAllText($full, $raw, [System.Text.UTF8Encoding]::new($false))
                $updated += $fileName
            }
            Send-Json $res 200 @{ ok = $true; updated = $updated; disabled = $disable }
            continue
        }

        if ($path -eq "/api/scan-states" -and ($req.HttpMethod -eq "GET" -or $req.HttpMethod -eq "POST")) {
            $projectRoot = $DefaultProject
            if ($req.HttpMethod -eq "POST") {
                $reader = New-Object System.IO.StreamReader($req.InputStream, $utf8NoBom)
                $rawBody = $reader.ReadToEnd()
                if (-not [string]::IsNullOrWhiteSpace($rawBody)) {
                    $body = $rawBody | ConvertFrom-Json
                    if ($body -and -not [string]::IsNullOrWhiteSpace([string]$body.projectRoot)) {
                        $projectRoot = [string]$body.projectRoot
                    }
                }
            }
            $detected = Find-FtcProjectRoot $bundleRoot
            if ([string]::IsNullOrWhiteSpace($projectRoot) -or -not (Test-Path $projectRoot)) {
                $projectRoot = $detected
            }

            $srcDir = Join-Path $projectRoot "TeamCode\src\main\java\org\firstinspires\ftc\teamcode"
            if (-not (Test-Path $srcDir)) {
                Send-Json $res 404 @{ ok = $false; error = "找不到 TeamCode Java 目錄：$srcDir" }
                continue
            }

            $allJava = Get-ChildItem -Path $srcDir -Recurse -Filter "*.java" -ErrorAction SilentlyContinue
            $parsed = @()
            $stateNames = New-Object 'System.Collections.Generic.HashSet[string]'
            [void]$stateNames.Add("StateObject")

            foreach ($f in $allJava) {
                $txt = [System.IO.File]::ReadAllText($f.FullName, $utf8NoBom)
                $rel = $f.FullName.Substring($projectRoot.TrimEnd('\').Length + 1) -replace '\\', '/'
                $parsed += @{ relPath = $rel; content = $txt }
            }

            # Multi-pass: support subclasses of StateObject and subclasses of those subclasses
            $changed = $true
            while ($changed) {
                $changed = $false
                foreach ($item in $parsed) {
                    $m = [regex]::Match($item.content, '\bclass\s+([A-Za-z_][A-Za-z0-9_]*)\s+extends\s+([A-Za-z_][A-Za-z0-9_]*)')
                    if ($m.Success) {
                        $cls = $m.Groups[1].Value
                        $sup = $m.Groups[2].Value
                        if ($stateNames.Contains($sup) -and -not $stateNames.Contains($cls)) {
                            [void]$stateNames.Add($cls)
                            $changed = $true
                        }
                    }
                }
            }

            $stateFiles = @()
            $enumFiles = @()
            foreach ($item in $parsed) {
                $m = [regex]::Match($item.content, '\bclass\s+([A-Za-z_][A-Za-z0-9_]*)\s+extends\s+([A-Za-z_][A-Za-z0-9_]*)')
                if ($m.Success -and $stateNames.Contains($m.Groups[2].Value)) {
                    $stateFiles += $item
                }
                if ([regex]::IsMatch($item.content, '\benum\s+[A-Za-z_][A-Za-z0-9_]*\s*\{')) {
                    $enumFiles += $item
                }
            }

            Send-Json $res 200 @{
                ok = $true
                projectRoot = $projectRoot
                scannedCount = $parsed.Count
                stateFiles = $stateFiles
                enumFiles = $enumFiles
            }
            continue
        }

        if ($path -eq "/api/deploy/status") {
            $st = Get-DeployStateObj
            Send-Json $res 200 @{
                ok = $true
                state = $st.state
                phase = $st.phase
                mode = $st.mode
                running = $st.running
                exitCode = $st.exitCode
                startedAt = $st.startedAt
                finishedAt = $st.finishedAt
                projectRoot = $st.projectRoot
                log = $st.log
            }
            continue
        }

        if ($path -eq "/api/deploy/adb-devices" -and ($req.HttpMethod -eq "GET" -or $req.HttpMethod -eq "POST")) {
            $projectRoot = Find-FtcProjectRoot $bundleRoot
            $connectTarget = ""
            if ($req.HttpMethod -eq "POST") {
                $reader = New-Object System.IO.StreamReader($req.InputStream, $utf8NoBom)
                $rawBody = $reader.ReadToEnd()
                if (-not [string]::IsNullOrWhiteSpace($rawBody)) {
                    $body = $rawBody | ConvertFrom-Json
                    if ($body -and -not [string]::IsNullOrWhiteSpace([string]$body.connectTarget)) {
                        $connectTarget = [string]$body.connectTarget
                    }
                }
            }
            $adb = Find-AdbExe $projectRoot
            if ([string]::IsNullOrWhiteSpace($adb)) {
                Send-Json $res 200 @{ ok = $false; error = "找不到 adb.exe"; devices = @(); adbOutput = "" }
                continue
            }
            $connectMsg = ""
            if (-not [string]::IsNullOrWhiteSpace($connectTarget)) {
                $connectMsg = ((& $adb connect $connectTarget 2>&1) -join "`n").Trim()
            }
            $rawLines = & $adb devices 2>&1
            $devices = @()
            foreach ($ln in $rawLines) {
                $s = [string]$ln
                if ($s -match '^([^\s]+)\s+(device|offline|unauthorized)\b') {
                    $devices += @{ id = $matches[1]; status = $matches[2] }
                }
            }
            Send-Json $res 200 @{
                ok = $true
                adbPath = $adb
                connectMessage = $connectMsg
                devices = $devices
            }
            continue
        }

        if ($path -eq "/api/deploy/start" -and $req.HttpMethod -eq "POST") {
            if ($null -ne $deployProc -and -not $deployProc.HasExited) {
                Send-Json $res 409 @{ ok = $false; error = "已有載入任務正在執行中" }
                continue
            }
            $reader = New-Object System.IO.StreamReader($req.InputStream, $utf8NoBom)
            $rawBody = $reader.ReadToEnd()
            $body = if (-not [string]::IsNullOrWhiteSpace($rawBody)) { $rawBody | ConvertFrom-Json } else { $null }

            $mode = if ($body -and -not [string]::IsNullOrWhiteSpace([string]$body.mode)) { [string]$body.mode } else { "install" }
            $adbTarget = if ($body -and -not [string]::IsNullOrWhiteSpace([string]$body.adbTarget)) { [string]$body.adbTarget } else { "192.168.43.1:5555" }
            $autoWifi = if ($body -and $null -ne $body.autoConnectWifi) { ([bool]$body.autoConnectWifi).ToString().ToLowerInvariant() } else { "true" }
            $restartApp = if ($body -and $null -ne $body.restartApp) { ([bool]$body.restartApp).ToString().ToLowerInvariant() } else { "true" }
            $projectRoot = if ($body -and -not [string]::IsNullOrWhiteSpace([string]$body.projectRoot)) { [string]$body.projectRoot } else { Find-FtcProjectRoot $bundleRoot }
            if ([string]::IsNullOrWhiteSpace($projectRoot) -or -not (Test-Path $projectRoot)) {
                $projectRoot = $DefaultProject
            }

            $javaHome = Find-JavaHome
            $adbExe = Find-AdbExe $projectRoot
            [System.IO.File]::WriteAllText($deployLogPath, "正在啟動建置程序...`r`n", $utf8NoBom)
            $initJson = (@{ state = "running"; phase = "啟動中..."; mode = $mode; exitCode = -1; projectRoot = $projectRoot; startedAt = (Get-Date).ToString("HH:mm:ss"); finishedAt = "" } | ConvertTo-Json -Compress)
            [System.IO.File]::WriteAllText($deployStatusPath, $initJson, $utf8NoBom)

            $argList = @(
                "-NoProfile", "-ExecutionPolicy", "Bypass",
                "-File", "`"$deployRunnerScript`"",
                "-ProjectRoot", "`"$projectRoot`"",
                "-StatusPath", "`"$deployStatusPath`"",
                "-LogPath", "`"$deployLogPath`"",
                "-Mode", $mode,
                "-AdbTarget", "`"$adbTarget`"",
                "-AutoConnectWifi", $autoWifi,
                "-RestartApp", $restartApp,
                "-JavaHome", "`"$javaHome`"",
                "-AdbExe", "`"$adbExe`""
            )
            $deployProc = Start-Process -FilePath "powershell.exe" -ArgumentList $argList -WindowStyle Hidden -PassThru
            Write-Host "[DEPLOY] Started ($mode) PID=$($deployProc.Id) -> $projectRoot" -ForegroundColor Cyan
            Send-Json $res 200 @{ ok = $true; pid = $deployProc.Id; projectRoot = $projectRoot; javaHome = $javaHome; adbPath = $adbExe }
            continue
        }

        if ($path -eq "/api/deploy/cancel" -and $req.HttpMethod -eq "POST") {
            if ($null -ne $deployProc -and -not $deployProc.HasExited) {
                try { & taskkill /PID $deployProc.Id /T /F | Out-Null } catch {}
                $deployProc = $null
                $cancelJson = (@{ state = "failed"; phase = "使用者已取消載入"; mode = "install"; exitCode = -2; projectRoot = $DefaultProject; startedAt = ""; finishedAt = (Get-Date).ToString("HH:mm:ss") } | ConvertTo-Json -Compress)
                [System.IO.File]::WriteAllText($deployStatusPath, $cancelJson, $utf8NoBom)
            }
            Send-Json $res 200 @{ ok = $true }
            continue
        }

        if ($path -eq "/api/read" -and $req.HttpMethod -eq "POST") {
            $reader = New-Object System.IO.StreamReader($req.InputStream, $utf8NoBom)
            $body = $reader.ReadToEnd() | ConvertFrom-Json
            $fullPath = Resolve-SafeJavaPath $body.projectRoot $body.relPath
            if (-not (Test-Path $fullPath)) {
                Send-Json $res 404 @{ ok = $false; error = "找不到檔案：$fullPath" }
                continue
            }
            $content = [System.IO.File]::ReadAllText($fullPath, $utf8NoBom)
            Send-Json $res 200 @{ ok = $true; path = $fullPath; content = $content }
            continue
        }

        if ($path -eq "/api/write-batch" -and $req.HttpMethod -eq "POST") {
            $reader = New-Object System.IO.StreamReader($req.InputStream, $utf8NoBom)
            $body = $reader.ReadToEnd() | ConvertFrom-Json
            $projectRoot = [string]$body.projectRoot
            $backupDir = Join-Path $projectRoot ".code_sync_backup"
            if (-not (Test-Path $backupDir)) {
                New-Item -ItemType Directory -Path $backupDir -Force | Out-Null
            }
            $stamp = Get-Date -Format "yyyyMMdd_HHmmss"
            $batchBackups = @()
            $written = @()

            foreach ($f in $body.files) {
                $fullPath = Resolve-SafeJavaPath $projectRoot ([string]$f.relPath)
                if (Test-Path $fullPath) {
                    $safeName = (([string]$f.relPath) -replace '[\\/:\*\?"<>\|]', '_')
                    $bakPath = Join-Path $backupDir "${stamp}_${safeName}.bak"
                    Copy-Item -Path $fullPath -Destination $bakPath -Force
                    $batchBackups += @{ target = $fullPath; backup = $bakPath }
                }
                [System.IO.File]::WriteAllText($fullPath, [string]$f.content, $utf8NoBom)
                $written += [string]$f.relPath
                Write-Host "[UPDATED] $fullPath" -ForegroundColor Green
            }

            if ($batchBackups.Count -gt 0) {
                $lastBackups = $batchBackups
            }
            Send-Json $res 200 @{ ok = $true; written = $written; canUndo = ($lastBackups.Count -gt 0) }
            continue
        }

        if ($path -eq "/api/undo" -and $req.HttpMethod -eq "POST") {
            if ($lastBackups.Count -eq 0) {
                Send-Json $res 400 @{ ok = $false; error = "沒有可還原的備份紀錄" }
                continue
            }
            $restored = @()
            foreach ($b in $lastBackups) {
                if (Test-Path $b.backup) {
                    Copy-Item -Path $b.backup -Destination $b.target -Force
                    $restored += $b.target
                    Write-Host "[RESTORED] $($b.target)" -ForegroundColor Yellow
                }
            }
            $lastBackups = @()
            Send-Json $res 200 @{ ok = $true; restored = $restored; canUndo = $false }
            continue
        }

        # Static file serving for tools/
        $relStatic = $path.TrimStart('/')
        if ([string]::IsNullOrEmpty($relStatic)) { $relStatic = "index.html" }
        $relStatic = [System.Uri]::UnescapeDataString($relStatic) -replace '/', '\'
        $fullTools = [System.IO.Path]::GetFullPath($toolsRoot).TrimEnd('\')
        $staticFile = [System.IO.Path]::GetFullPath((Join-Path $fullTools $relStatic))
        if ($staticFile.StartsWith($fullTools + '\', [System.StringComparison]::OrdinalIgnoreCase) -and (Test-Path $staticFile -PathType Leaf)) {
            $bytes = [System.IO.File]::ReadAllBytes($staticFile)
            $res.StatusCode = 200
            $res.ContentType = Get-MimeType $staticFile
            $res.ContentLength64 = $bytes.Length
            $res.OutputStream.Write($bytes, 0, $bytes.Length)
            $res.OutputStream.Close()
        } else {
            Send-Json $res 404 @{ ok = $false; error = "Not found: $path" }
        }
    } catch {
        try { Send-Json $ctx.Response 500 @{ ok = $false; error = $_.Exception.Message } } catch {}
    }
}

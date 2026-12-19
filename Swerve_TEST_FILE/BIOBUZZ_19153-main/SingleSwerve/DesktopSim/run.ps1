# =====================================================================
# Swerve 電腦模擬器：編譯 + 啟動
#   用法：在這個資料夾執行  .\run.ps1
#   然後用 Chrome / Edge 打開 http://localhost:8765
# =====================================================================

$ErrorActionPreference = 'Stop'
$here = $PSScriptRoot
$jdk = 'C:\Program Files\Android\Android Studio\jbr\bin'
$teamCodeSrc = Join-Path $here '..\TeamCode\src\main\java'
$out = Join-Path $here 'out'
$cache = Join-Path $env:USERPROFILE '.gradle\caches'

# 1. 從 Gradle 快取找 FTC SDK 的 jar（AngleUnit、ElapsedTime 等會用到）
function Find-Jar([string]$pattern) {
    $f = Get-ChildItem -Path $cache -Recurse -Filter 'classes.jar' -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -match $pattern } | Select-Object -First 1
    if (-not $f) { throw "找不到 $pattern 的 jar，請先用 Android Studio 編譯過一次專案" }
    return $f.FullName
}
$robotCore = Find-Jar 'RobotCore-12\.0\.0\\jars\\classes\.jar'
$hardware = Find-Jar 'Hardware-12\.0\.0\\jars\\classes\.jar'
$androidxCore = Find-Jar '\\core-1\.\d+\.\d+\\jars\\classes\.jar'
$cp = "$robotCore;$hardware;$androidxCore"

# 2. 編譯：-sourcepath 只會編譯被用到的 TeamCode 類別（Constants、SolversLib…）
if (Test-Path $out) { Remove-Item -Recurse -Force $out }
New-Item -ItemType Directory -Force $out | Out-Null
& "$jdk\javac.exe" -encoding UTF-8 -nowarn -proc:none -implicit:class `
    -cp $cp -sourcepath "$teamCodeSrc" -d $out `
    (Join-Path $here 'src\desktopsim\SwerveDesktopSim.java')
if ($LASTEXITCODE -ne 0) { throw '編譯失敗' }

# 3. 啟動
Write-Host '編譯完成，啟動模擬器（Ctrl+C 結束）'
& "$jdk\java.exe" -cp "$out;$cp" desktopsim.SwerveDesktopSim (Join-Path $here 'web')

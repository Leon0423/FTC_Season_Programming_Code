# =====================================================================
# Swerve 電腦模擬器：編譯 + 執行（跑的是 TeamCode 裡真正的 Swerve 程式）
#
# 在 Android Studio 裡：上方的執行選單選「DesktopSim」按 ▶；「DesktopSim 檢查」= 下面的 check
# （兩個選項的設定檔在專案最外層的 .run 資料夾）
#
#   .\run.ps1              一次全開（跟點兩下 run.bat 一樣）→ http://localhost:8099，網頁會問要練習還是接機器
#   .\run.ps1 web 8790     只開遙控模擬器，8790 = port，不寫是 8780 → http://localhost:8790
#   .\run.ps1 tuner        只開調參練習，沒有「問 AI」→ http://localhost:8099
#   .\run.ps1 check        不開網頁，每台車各跑一遍數值檢查（改完 Swerve 程式後跑這個）
#                           全部通過 → 結束代碼 0；有不通過 → 1
#   .\run.ps1 -Robot twoShooter   換一台車（檔名 robot\<車名>_Constants.java）；不寫 = 上次那台，check 不寫 = 每台
#
# 不用 Gradle；第一次用之前，要先用 Android Studio 編譯過一次專案（jar 才會在快取裡）
# =====================================================================

param(
    [ValidateSet('all', 'web', 'tuner', 'check')] [string]$Mode = 'all',
    [int]$Port = 8780,
    [string]$Robot = '',
    [switch]$Quiet,            # all：不要自動打開瀏覽器
    [double]$Speed = 1         # all、tuner：練習模式的時間加快幾倍（檢查程式用）
)

$ErrorActionPreference = 'Stop'
[Console]::OutputEncoding = [System.Text.Encoding]::UTF8   # 中文才不會變亂碼
$here = $PSScriptRoot
# 這個資料夾在 <專案>\tools\DesktopSim，機器人的程式在 <專案>\TeamCode
$main = [IO.Path]::GetFullPath((Join-Path $here '..\..\TeamCode\src\main'))
if (-not (Test-Path (Join-Path $main 'java'))) { throw "找不到 $main\java：DesktopSim 要放在專案的 tools 資料夾裡面" }
# 哪一台車：模擬器跟真的機器一樣讀 robot.txt
$robots = @(Get-ChildItem (Join-Path $main 'java\org\firstinspires\ftc\teamcode\robot') -Filter '*_Constants.java' |
    ForEach-Object { $_.Name -replace '_Constants\.java$' })
if (-not $robots) { throw 'robot 資料夾裡沒有 <車名>_Constants.java' }
if ($Robot -and $robots -cnotcontains $Robot) { throw "沒有這台車：$Robot（有 $($robots -join '、')）" }
$studio = 'C:\Program Files\Android\Android Studio'
$jdk = "$studio\jbr\bin"
$out = Join-Path $here "out\$Mode"                         # 分開放：檢查時不會動到開著的模擬器
$mainClasses = @{ all = 'Hub', 'TunerSim', 'SwerveDesktopSim'; web = 'SwerveDesktopSim', 'Hub', 'TunerSim'; tuner = , 'TunerSim'; check = , 'PhysicsCheck' }[$Mode]

# 1. 從 Gradle 快取找 FTC SDK 的 jar（只掃一次，之後在清單裡找）
$jars = Get-ChildItem -Path (Join-Path $env:USERPROFILE '.gradle\caches') -Recurse -Filter 'classes.jar' -ErrorAction SilentlyContinue |
    ForEach-Object { $_.FullName }
function Find-Jar([string]$pattern) {
    $jar = $jars | Where-Object { $_ -match $pattern } | Select-Object -First 1
    if (-not $jar) { throw "找不到 $pattern 的 jar，請先用 Android Studio 編譯過一次專案" }
    return $jar
}
$classPath = @(
    (Find-Jar 'RobotCore-12\.0\.0\\jars\\classes\.jar'),
    (Find-Jar 'Hardware-12\.0\.0\\jars\\classes\.jar'),
    (Find-Jar '\\core-1\.\d+\.\d+\\jars\\classes\.jar')
)
# Pedro 自動與調參程式另外用到 Pedro 與 org.json（手機內建 org.json，電腦上借用 Android Studio 附的那一份）
$pedroCore = Get-ChildItem -Path (Join-Path $env:USERPROFILE '.gradle\caches\modules-2\files-2.1\com.pedropathing\core') `
    -Recurse -Filter 'core-*.jar' -ErrorAction SilentlyContinue | Where-Object { $_.Name -notmatch 'sources|javadoc' } |
    Sort-Object Name | Select-Object -Last 1
$orgJson = Get-ChildItem -Path "$studio\plugins", "$studio\lib" -Recurse -Filter '*org.json*.jar' -ErrorAction SilentlyContinue |
    Select-Object -First 1
if (-not $pedroCore) { throw '找不到 Pedro 的 jar，請先用 Android Studio 編譯過一次專案' }
if (-not $orgJson) { throw '找不到 org.json 的 jar（Android Studio 的 plugins 資料夾）' }
$classPath += (Find-Jar 'revhub-3\.\d+\.\d+\\jars\\classes\.jar'), $pedroCore.FullName, $orgJson.FullName
$classPath = $classPath -join ';'

if ($Mode -eq 'all') {
    $open = Get-NetTCPConnection -LocalPort 8099 -State Listen -ErrorAction SilentlyContinue
    if ($open) {
        $old = Get-CimInstance Win32_Process -Filter "ProcessId=$($open[0].OwningProcess)"
        if ($Quiet -or $old.CommandLine -notmatch 'desktopsim\.Hub ') {
            Write-Host '8099 已經開著了，這次不重開'
            if (-not $Quiet) { Start-Process 'http://localhost:8099' }
            exit 0
        }
        # * 再按一次 ▶ = 換成新的；以前是開了網頁就結束，看起來像「一打開就關閉」，跑的還是舊程式
        # ! 強制結束時 Hub 來不及關它開的兩個程式，要一起關，不然 port 會被占住
        Write-Host '關掉之前開著的模擬器，換成新的'
        $children = @(Get-CimInstance Win32_Process -Filter "ParentProcessId=$($old.ProcessId) AND Name='java.exe'")
        $oldIds = @($old.ProcessId) + @($children | ForEach-Object { $_.ProcessId })
        Stop-Process -Id $oldIds -Force -ErrorAction SilentlyContinue
        Wait-Process -Id $oldIds -Timeout 10 -ErrorAction SilentlyContinue
    }
    # * 單獨開著的遙控模擬器（run.ps1 web）會占住 8780，新的那一份開不起來，網頁看到的就一直是舊的
    $lone = if (-not $Quiet) { Get-NetTCPConnection -LocalPort 8780 -State Listen -ErrorAction SilentlyContinue }
    if ($lone -and (Get-CimInstance Win32_Process -Filter "ProcessId=$($lone[0].OwningProcess)").CommandLine -match 'desktopsim\.SwerveDesktopSim ') {
        Write-Host '關掉單獨開著的遙控模擬器，換成新的'
        Stop-Process -Id $lone[0].OwningProcess -Force -ErrorAction SilentlyContinue
        Wait-Process -Id $lone[0].OwningProcess -Timeout 10 -ErrorAction SilentlyContinue
    }
    Write-Host '編譯中，約 10 秒…'
}

# 2. 編譯：-sourcepath 只會編譯用到的 TeamCode 類別；stub = 電腦上沒有的 Android 類別的替身
if (Test-Path $out) { Remove-Item -Recurse -Force $out }
New-Item -ItemType Directory -Force $out | Out-Null
# 車的清單：跟 TeamCode/build.gradle 一樣，照 robot 資料夾裡的檔案寫出 robot/config/RobotList.java
$news = ($robots | ForEach-Object { "new org.firstinspires.ftc.teamcode.robot.${_}_Constants()" }) -join ', '
$robotList = Join-Path $main 'java\org\firstinspires\ftc\teamcode\robot\config\RobotList.java'
$robotCode = @(
    'package org.firstinspires.ftc.teamcode.robot.config;', '',
    '// ! 自動產生，不要手改：照 robot/ 裡的 <車名>_Constants.java 寫出來',
    'final class RobotList {', '    static RobotConfig[] create() {',
    "        return new RobotConfig[]{$news};", '    }', '}', '') -join "`n"
if (-not (Test-Path $robotList) -or [IO.File]::ReadAllText($robotList).Replace("`r", '') -cne $robotCode) { [IO.File]::WriteAllText($robotList, $robotCode) }
$sources = (Join-Path $here 'src'), (Join-Path $here 'stub'), (Join-Path $main 'java')
# 替身要全部明白列出來：有些只有 SDK 的 jar 會用到，javac 自己找不到
$programs = @(Get-ChildItem -Path (Join-Path $here 'stub') -Recurse -Filter '*.java' | ForEach-Object { $_.FullName }) +
    ($mainClasses | ForEach-Object { Join-Path $here "src\desktopsim\$_.java" })
# Driver Hub 分頁：TeamCode 裡全部的 OpMode 與全域機構（新寫的會自動出現在選單）
$opModes = @(Get-ChildItem -Path (Join-Path $main 'java') -Recurse -Filter '*.java' |
    Select-String -Pattern '^\s*(@TeleOp|@Autonomous|.*RegisterGlobalBehavior\(new )' -List | ForEach-Object { $_.Path })
function Invoke-Javac([string[]]$files) {
    & "$jdk\javac.exe" -encoding UTF-8 -nowarn -proc:none -implicit:class `
        -cp $classPath -sourcepath ($sources -join ';') -d $out $files
}
Invoke-Javac ($programs + $opModes)
if ($LASTEXITCODE -ne 0 -and $Mode -ne 'check') {
    # * 有 OpMode 用到電腦上沒有的東西（例如相機）時，其他功能照樣能開
    Write-Host '! 有 OpMode 編譯不過（見上面），Driver Hub 分頁這次只會列出一部分，其他功能不受影響'
    Invoke-Javac $programs
}
if ($LASTEXITCODE -ne 0) { throw '編譯失敗，請看上面的錯誤訊息' }

# 3. 執行
# 3-1 選車
$checkRobots = if ($Robot) { @($Robot) } else { $robots }
if ($Mode -ne 'check') {
    $data = Join-Path $here 'data'
    $savedFile = Join-Path $data 'robot.txt'
    if (-not $Robot -and (Test-Path $savedFile)) { $Robot = "$(Get-Content $savedFile -TotalCount 1)".Trim() }
    if ($robots -cnotcontains $Robot) { $Robot = $robots[0] }
    # ! 兩個資料夾都要寫：調參練習用暫存資料夾，不一樣的話兩邊會是不同台車，數字會寫錯檔
    foreach ($folder in $data, (Join-Path ([IO.Path]::GetTempPath()) 'desktopsim')) {
        New-Item -ItemType Directory -Force $folder | Out-Null
        [IO.File]::WriteAllText((Join-Path $folder 'robot.txt'), $Robot)
    }
    Write-Host "這次模擬的車：$Robot（換車：網頁上方直接選，或加 -Robot 車名）"
}
$javaArgs = @('--enable-native-access=ALL-UNNAMED', '-Dstdout.encoding=UTF-8', '-Dstderr.encoding=UTF-8', '-cp', "$out;$classPath", "desktopsim.$($mainClasses[0])")
$assets = Join-Path $main 'assets'
# 實測記錄存在這裡；檢查時不指定，才不會動到使用者的記錄
if ($Mode -in 'web', 'all') { $javaArgs = @("-Dsim.data=$(Join-Path $here 'data')") + $javaArgs }
if ($Mode -eq 'web') {
    Write-Host '編譯完成，啟動模擬器（Ctrl+C 結束）'
    $javaArgs += (Join-Path $here 'web'), $Port
} elseif ($Mode -eq 'all') {
    $javaArgs = @("-Dsim.speed=$Speed") + $javaArgs + @($assets, (Join-Path $here 'web'))
    if ($Quiet) { $javaArgs += '--quiet' }
} elseif ($Mode -eq 'check') {
    $failed = @()
    # 每台車各開一個程式一起跑，跑完再照順序印
    $runs = foreach ($name in $checkRobots) {
        $log = Join-Path $out "$name.txt"
        $quoted = @("-Dsim.robot=$name") + $javaArgs + $assets | ForEach-Object { "`"$_`"" }
        $process = Start-Process "$jdk\java.exe" $quoted -NoNewWindow -PassThru -RedirectStandardOutput $log -RedirectStandardError "$log.err"
        $null = $process.Handle   # ! 不先讀一次，結束後拿不到 ExitCode
        [pscustomobject]@{ Name = $name; Log = $log; Process = $process }
    }
    Write-Host '檢查中，約 1 分鐘…'
    foreach ($run in $runs) {
        $run.Process.WaitForExit()
        Write-Host "`n########## 車 $($run.Name) ##########"
        Get-Content $run.Log, "$($run.Log).err" -Encoding UTF8 | Write-Host
        if ($run.Process.ExitCode -ne 0) { $failed += $run.Name }
    }
    if ($failed) { Write-Host "有不通過的車：$($failed -join '、')"; exit 1 }
    exit 0
} elseif ($Mode -eq 'tuner') {
    Write-Host '編譯完成，啟動調參練習模式'
    $javaArgs = @("-Dsim.assets=$assets", "-Dsim.speed=$Speed") + $javaArgs
}
# 75 = 網頁或 Swerve_選車 換了車（AppUtil.kRestartExitCode），再開一次
do { & "$jdk\java.exe" @javaArgs } while ($LASTEXITCODE -eq 75)
exit $LASTEXITCODE

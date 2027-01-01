# 啟動 Noodle：只在這次執行把 claude 和 sh 的位置加進 PATH
$env:PATH = "$env:USERPROFILE\.local\bin;C:\Program Files\Git\bin;$env:PATH"
Push-Location $PSScriptRoot
try { noodle start } finally { Pop-Location }
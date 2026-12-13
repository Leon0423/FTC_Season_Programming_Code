@echo off
rem Swerve desktop simulator: compile + start (double-click or run "run.bat")
rem ExecutionPolicy Bypass applies to this run only; system settings are not changed
rem Port 8780 (8765 is used by tools/pidf_tuner dashboard)

rem Background: wait until port 8780 is up (max 120 s), then open the browser
start "" /b powershell -NoProfile -ExecutionPolicy Bypass -Command "for($i=0;$i -lt 240;$i++){try{$c=New-Object Net.Sockets.TcpClient('127.0.0.1',8780);$c.Close();Start-Process 'http://localhost:8780';break}catch{Start-Sleep -Milliseconds 500}}"

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run.ps1"
pause

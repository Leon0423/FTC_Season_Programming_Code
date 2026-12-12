@echo off
rem Swerve desktop simulator: compile + start (double-click or run "run.bat")
rem ExecutionPolicy Bypass applies to this run only; system settings are not changed
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run.ps1"
pause

@echo off
rem Double-click to start everything, then the browser opens http://localhost:8099
rem The page asks: practice (simulated robot) or real robot (USB cable or Wi-Fi). Close this window to stop everything.
rem ExecutionPolicy Bypass applies to this run only; system settings are not changed
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0run.ps1" all
if errorlevel 1 pause

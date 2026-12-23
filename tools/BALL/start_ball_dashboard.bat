@echo off
start "CAR26 Ball Q3 Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0ball_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

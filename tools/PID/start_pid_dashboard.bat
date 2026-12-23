@echo off
start "CAR26 PID Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0pid_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

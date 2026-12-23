@echo off
start "CAR26 Pendulum Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0pendulum_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

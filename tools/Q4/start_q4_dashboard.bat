@echo off
start "CAR26 Q4 Balance Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0q4_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

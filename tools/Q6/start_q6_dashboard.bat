@echo off
start "CAR26 Q6 Any-Position Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0q6_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

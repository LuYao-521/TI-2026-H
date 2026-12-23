@echo off
start "CAR26 IMU Dashboard" powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0imu_dashboard.ps1" -LogDirectory "%~dp0logs"
exit /b 0

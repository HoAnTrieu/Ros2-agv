@echo off
title BNO055 IMU Calibration Studio
echo ========================================================
echo   KHOI DONG GIAO DIEN HIEU CHUAN BNO055 IMU
echo ========================================================
if exist "%~dp0bno055_calibration_gui.py" (
    start python "%~dp0bno055_calibration_gui.py"
) else (
    echo [ERROR] bno055_calibration_gui.py not found next to this script.
    pause
)
exit

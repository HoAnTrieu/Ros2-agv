@echo off
title AGV 4-Wheel Mecanum Calibration Studio
echo ========================================================
echo   KHOI DONG GIAO DIEN CALIBRATION VA DIEU KHIEN BANH XE
echo ========================================================
if exist "%~dp0wheel_calibration_gui.py" (
    start python "%~dp0wheel_calibration_gui.py" %*
) else (
    echo [ERROR] wheel_calibration_gui.py not found next to this script.
    pause
)
exit

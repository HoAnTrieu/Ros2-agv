@echo off
title BNO055 IMU Calibration Studio
echo ========================================================
echo   KHOI DONG GIAO DIEN HIEU CHUAN BNO055 IMU
echo ========================================================
echo Dang kiem tra moi truong Python...

python -c "import tkinter, serial" 2>nul
if errorlevel 1 (
    echo [CANH BAO] Thieu thu vien pyserial! Dang tu dong cai dat...
    python -m pip install pyserial
)

echo Dang mo giao dien...
start python "%~dp0bno055_calibration_gui.py"
exit

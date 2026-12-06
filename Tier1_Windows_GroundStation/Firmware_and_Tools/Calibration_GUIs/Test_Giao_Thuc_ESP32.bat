@echo off
title Kiem Thu Toan Dien Giao Thuc ESP32 - 4-Wheel Mecanum
cls
echo ===================================================================
echo   CHUONG TRINH KIEM THU TOAN DIEN GIAO THUC UART ESP32 (COM3)
echo ===================================================================
echo.
echo [*] Dang khoi dong cong cu Python test giao thuc...
echo.

cd /d "%~dp0"
python test_esp32_protocol.py %*

echo.
echo ===================================================================
echo Chuong trinh kiem thu da ket thuc.
echo ===================================================================
pause

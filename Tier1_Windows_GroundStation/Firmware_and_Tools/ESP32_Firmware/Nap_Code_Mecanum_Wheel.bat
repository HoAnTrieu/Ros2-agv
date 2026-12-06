@echo off
title Nap Firmware ESP32 - 4-Wheel Mecanum
cls
echo ===================================================================
echo   NAP FIRMWARE CALIBRATION MECANUM + BNO055 CHO ESP32
echo ===================================================================
echo.
echo [LUU Y QUAN TRONG KHI NAP]:
echo   - Khi man hinh hien: "Connecting........____"
echo   - Hay NHAN VA GIU NUT [BOOT] (hoac nut [IO0]) tren mach ESP32
echo     khoang 1-2 giay cho den khi thay "Writing at 0x00001000..."
echo     thi THA TAY RA!
echo.
echo ===================================================================
echo Nhan phim bat ky de BAT DAU nap code...
pause >nul
echo.

set "CLI="
if exist "%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "CLI=%LOCALAPPDATA%\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if exist "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" set "CLI=C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe"
if exist "C:\Program Files\Arduino IDE\arduino-cli.exe" set "CLI=C:\Program Files\Arduino IDE\arduino-cli.exe"
if "%CLI%"=="" where arduino-cli.exe >nul 2>&1 && set "CLI=arduino-cli.exe"

if "%CLI%"=="" (
    echo.
    echo ===================================================================
    echo   [!] KHONG TIM THAY ARDUINO CLI:
    echo   Vui long kiem tra Arduino IDE hoac bo sung arduino-cli vao PATH.
    echo ===================================================================
    echo.
    pause
    exit /b 1
)

set "PORT=%~1"
if "%PORT%"=="" set "PORT=COM3"

set "SKETCH=%~dp0robot_wheel_calibration"

echo [*] Dang nap firmware xuong ESP32 tai cong %PORT%...
echo.

"%CLI%" upload -p %PORT% --fqbn esp32:esp32:esp32 "%SKETCH%"

if %ERRORLEVEL% EQU 0 (
    echo.
    echo ===================================================================
    echo   NAP CODE THANH CONG 100%!
    echo   Bay gio ban co the mo file "Calib_Banh_Xe.bat" de su dung!
    echo ===================================================================
) else (
    echo.
    echo ===================================================================
    echo   NAP THAT BAI:
    echo   1. Hay giu nut [BOOT] tren ESP32 ngay khi thay "Connecting..."
    echo   2. Kiem tra xem dung cong %PORT% khong hoac co phan mem nao chiem cong khong.
    echo ===================================================================
)

echo.
pause

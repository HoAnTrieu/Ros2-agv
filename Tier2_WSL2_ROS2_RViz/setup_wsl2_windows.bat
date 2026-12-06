@echo off
title SET UP WSL2 UBUNTU-22.04 ROS 2 HUMBLE FOR THE MECANUM AGV
echo ========================================================================
echo   WSL2 SETUP (DISTRO "Ubuntu-22.04") - RUN AS YOUR NORMAL WSL USER
echo ========================================================================
echo.
echo Prerequisite: install ROS 2 Humble first using the official instructions:
echo   https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
echo.
echo Step 1: Check that WSL2 is installed:
wsl --status
echo.
echo Step 2: If the Ubuntu-22.04 distro is missing:
echo        wsl --install -d Ubuntu-22.04
echo.
echo Step 3: Run the setup script as your normal account:
echo        wsl -d Ubuntu-22.04 -- bash /mnt/c/.../Tier2_WSL2_ROS2_RViz/setup_wsl2_ros2.sh
echo.
echo If the distro already exists, run setup from this folder:
set "SCRIPT_DIR=%~dp0"
set "SCRIPT_DIR=%SCRIPT_DIR:\=/%"
for /f "delims=" %%I in ('wsl -d Ubuntu-22.04 -- wslpath -u "%SCRIPT_DIR%setup_wsl2_ros2.sh"') do set "WSL_SCRIPT=%%I"
echo [+] Executing: %WSL_SCRIPT% in WSL as the default user...
wsl -d Ubuntu-22.04 -- bash "%WSL_SCRIPT%"
echo.
echo ========================================================================
pause

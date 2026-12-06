# Tier 1 - Windows Ground Station (ESP32 calibration)

Windows-side tools and the canonical ESP32 firmware for the 4-wheel Mecanum AGV.
This directory is intentionally limited to authored source and safe examples; it
does not contain SSH material, credentials, build output, or captured maps.

## Contents

```
Tier1_Windows_GroundStation/
├── requirements.txt
└── Firmware_and_Tools/
    ├── ESP32_Firmware/
    │   ├── robot_wheel_calibration/robot_wheel_calibration.ino   <- canonical sketch
    │   ├── bno055_calibration/bno055_calibration.ino              <- optional IMU sketch
    │   ├── UART_COMMUNICATION_PROTOCOL.md
    │   ├── Nap_Code_Mecanum_Wheel.bat                             <- arduino-cli upload
    │   └── Nap_Code_ESP32.bat
    ├── Calibration_GUIs/
    │   ├── wheel_calibration_gui.py
    │   ├── bno055_calibration_gui.py
    │   ├── test_esp32_protocol.py
    │   ├── Calib_Banh_Xe.bat / Calib_IMU_BNO055.bat / run_bno055_gui.bat
    │   └── Test_Giao_Thuc_ESP32.bat
    └── CAD_3D_Models/
        ├── AGV_Chassis_ROS2.stl
        └── AGV_Chassis_SolidWorks.stl
```

## Provenance

Extracted from `THE_3_DAY_SOURCE/AGV_MECANUM_PACKAGE/Tier1_Windows_GroundStation`.
The nested `ESP32_Firmware/robot_wheel_calibration/robot_wheel_calibration.ino`
was already the canonical Arduino sketch folder in the source package. The flat
copy at `ESP32_Firmware/robot_wheel_calibration.ino` was byte-identical
(SHA-256 `2ECBCF22F7068E37DC5180938911FBE44DC72C26F3651FCD9EFD99FCE091448F`),
so only the nested sketch is kept here - Arduino IDE requires the `.ino` file
name to match its parent folder, and a flat duplicate next to the folder would
be ambiguous.

The three copies of `bno055_calibration.ino` were byte-identical
(SHA-256 `97039092A2791DCC6D5BC4E451E3160BE367EAB9BDAB60B39D4EE35D61DFFB76`);
only `ESP32_Firmware/bno055_calibration/` is kept. The duplicate
`wheel_calibration_gui.py` copies in `Calibration_GUIs/` and
`ESP32_Firmware/` were byte-identical, so each tool exists once.

## Protocol (ROS contract)

Only the wheel calibration sketch speaks the ROS 2 serial contract at
**115200 baud, 8-N-1**. There is no CRC or checksum layer.

- ROS -> ESP32: `MOTORS,fl,fr,rl,rr` with each value in `-100..+100`
- ESP32 -> ROS: `TELEM,fl,fr,rl,rr,heading,roll,pitch,mode` at 20 Hz

This matches `Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/mecanum_base/mecanum_base_node.py`
(parameter `baudrate: 115200`, `MOTORS,` writer, `TELEM,` parser).

The standalone `bno055_calibration.ino` is an **alternative** firmware, not an
extra image to flash on top of the wheel sketch. It uses its own ASCII command
set (`PING`, `INFO`, `STATUS`, `TELEM,1/0`, `GET_CALIB`, `SET_CALIB,...`,
`SAVE_TO_NVS`, `CLEAR_NVS`) and reports `BNO,...` / `CALIB_DATA,...`. It does
not implement `MOTORS` or the ROS `TELEM` line. The wheel sketch already reads
the same BNO055 over I2C and includes heading/roll/pitch in its `TELEM` output,
so use one firmware per ESP32: the wheel sketch for the robot + ROS, or the
standalone BNO sketch for bench IMU calibration with the BNO055 GUI.

**CRC check:** both GUIs use plain ASCII with no CRC, so they are compatible
with their matching sketch. If a custom/older GUI expects a CRC field, it will
not work with this firmware and must be updated.

## Run

Run these commands from this directory (`Tier1_Windows_GroundStation`).

Python dependencies:

```powershell
py -3 -m pip install -r requirements.txt
```

Flash the wheel calibration firmware. This is the normal robot firmware and
already includes BNO055 support:

```powershell
arduino-cli core install esp32:esp32
arduino-cli compile --fqbn esp32:esp32:esp32 Firmware_and_Tools\ESP32_Firmware\robot_wheel_calibration
arduino-cli upload  -p COM3 --fqbn esp32:esp32:esp32 Firmware_and_Tools\ESP32_Firmware\robot_wheel_calibration
```

The BNO055 folder is a separate, standalone bench-calibration firmware. Do not
flash it over the wheel firmware on the robot board; use a spare board, or
re-flash the wheel firmware afterwards. The shipped BNO055 sketch is standalone
(`Wire` + `Preferences`) and does not include Adafruit headers. If you also use
Adafruit's BNO055 examples, install the library:

```powershell
arduino-cli lib install "Adafruit BNO055" "Adafruit Unified Sensor"
```

Separate BNO055 compile/upload:

```powershell
arduino-cli compile --fqbn esp32:esp32:esp32 Firmware_and_Tools\ESP32_Firmware\bno055_calibration
arduino-cli upload  -p COM3 --fqbn esp32:esp32:esp32 Firmware_and_Tools\ESP32_Firmware\bno055_calibration
```

The two `.bat` upload helpers default to `COM3`; pass another port as the first
argument, e.g. `Nap_Code_Mecanum_Wheel.bat COM5` or `Nap_Code_ESP32.bat COM5`.

Launch the tools:

```powershell
Firmware_and_Tools\Calibration_GUIs\Calib_Banh_Xe.bat
Firmware_and_Tools\Calibration_GUIs\run_bno055_gui.bat
Firmware_and_Tools\Calibration_GUIs\Test_Giao_Thuc_ESP32.bat
```

## Safety note

The ESP32 firmware has a command watchdog and a software STOP path, but **these
are not a physical E-stop**. Nav2 (including goals sent from RViz) and the
wheel-calibration GUI can command motor motion immediately. Before running
either, lift the wheels off the floor or remove motor power, and keep a
physical power disconnect / hardware E-stop within reach. The watchdog only
helps when the serial stream stops; it cannot prevent a bad command, a stuck
motor driver, or a runaway.

## What was intentionally omitted

- `scada_web/` - duplicate of the SCADA web app; the canonical copy lives
  elsewhere in this repository.
- `raspi-ssh/` - legacy SSH runtime dump. It contained a private key,
  `known_hosts`, a `.venv`, hard-coded host/user/IP values, and launchers that
  pointed at those values. None of that is needed for calibration.
- `ESP32_Firmware/build/` and `Calibration_GUIs/build/` - Arduino/ESP-IDF build
  output (`.bin`, `.elf`, `.map`, `sdkconfig`) plus absolute build paths.
- `__pycache__/`, `*.pyc`, `.venv/` - generated or environment-specific files.
- `Research_and_Docs/` - internal notes that contained machine-specific absolute
  paths and host identifiers. The usable protocol reference is kept as
  `UART_COMMUNICATION_PROTOCOL.md`.
- Sample BNO055 offset JSON files - device-specific calibration values are not
  shipped; generate your own with `bno055_calibration_gui.py`.

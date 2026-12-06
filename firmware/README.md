# Firmware and embedded helpers

ESP32 firmware sketches and their laptop-side helpers for the 4-wheel Mecanum
AGV. This directory is a **source snapshot for review**, not a validated
firmware release: nothing here has been compiled, flashed, or run on hardware
as part of publishing it.

## Provenance

| Item | Value |
| --- | --- |
| Import base | `e8d6995` |
| Source folders | `Encoder YES/`, `4banhKOencoder/` |
| Import date | 2026-12-06 |

Files were copied byte-for-byte except for the redactions and edits listed below.

## Layout

| Path | Source | What it is |
| --- | --- | --- |
| `encoder/PROJECT-NOTES.md` | `Encoder YES/README.md` | Original project overview: pin tables, PWM/encoder assumptions, known gaps. |
| `encoder/robot_4wheel_calibration_tcp/` | `Encoder YES/robot_4wheel_calibration_tcp/` | TCP-client sketch, CRC-8/MAXIM ASCII protocol, CSV capture, Tkinter control/calibration/calculator GUIs, unit tests. |
| `encoder/robot_4wheel_uart_debug/` | `Encoder YES/robot_4wheel_uart_debug/` | Per-wheel motor and raw encoder diagnostic sketch plus GUI and contract test. |
| `encoder/robot_4wheel_uart_transport/` | `Encoder YES/robot_4wheel_uart_transport/` | Minimal UART transport with CRC/ACK/sequence/watchdog, GUI, protocol test. |
| `encoder/robot_uart_calibration/` | `Encoder YES/robot_uart_calibration/robot_uart_calibration/` | UART calibration sketch (direction, encoder signs, wheel vector, CPR, geometry) and GUI. |
| `encoder/robot_4wheel_bt_tkinter/` | `Encoder YES/robot_4wheel_bt_tkinter/robot_4wheel_bt_tkinter/` | Bluetooth Classic SPP sketch and Tkinter controller. |
| `encoder/bno055_test/` | `Encoder YES/bno055_test/` | BNO055 I2C and UART sketches, sketch-verification script. |
| `encoder/i2c_scan/`, `encoder/INA219-0x40/` | same names in `Encoder YES/` | I2C address scan and INA219 voltage/current probe sketches. |
| `legacy-no-encoder/` | `4banhKOencoder/` (flattened by one level) | Older no-encoder firmware, MPU6050 UART/API contract, live serial test GUI, test sketches. |

Each sketch directory keeps its Arduino folder name so `.ino` files still open
in the Arduino IDE; `firmware/legacy-no-encoder/TEST/` keeps the four
`TEST-*` / `RX-TX-test` sketches as separate directories.

### Deliberately excluded

| Excluded | Reason |
| --- | --- |
| `Encoder YES/docs/superpowers/**` | Internal design plans/specs and review notes; not runtime code. |
| `Encoder YES/robot_4wheel_calibration_tcp/*.csv`, `Di thang 1m.csv`, `lui 1m lan 2.csv`, `LUI 1m.csv` | Raw calibration run records: deployment/device measurements, not source. |
| `Encoder YES/**/__pycache__/**`, `*.pyc` | Build caches. |
| `Encoder YES/robot_uart_calibration/robot_uart_calibration/venv/**`, `4banhKOencoder/venv/**` | Vendored virtualenvs (pip, pyserial, bytecode). |
| `Encoder YES/**/.vscode/**`, `4banhKOencoder/**/.vscode/**` | Editor config with machine-local include paths. |
| `Encoder YES/robot_4wheel_bt_tkinter.rar` | Unopened archive that duplicates the extracted source; never compared. |
| `4banhKOencoder/HUONG_DANSUDUNG.png` | 1.8 MB usage-guide image whose provenance and embedded device labels could not be verified. Mentioned here so it can be added deliberately later. |
| `1dot3inchOled-bzzzer-ups/xample-code/**` | Third-party U8glib library and vendor demos, not authored here. |

## Redactions and edits

Only deployment values were changed; control logic, pin assignments, protocol
handling, and timing were left untouched.

- `encoder/robot_4wheel_calibration_tcp/robot_4wheel_calibration_tcp.ino`:
  the hard-coded Wi-Fi SSID, Wi-Fi password and laptop IP were replaced with
  declared placeholders — `WIFI_SSID "REPLACE_WITH_SSID"`,
  `WIFI_PASSWORD "REPLACE_WITH_PASSWORD"`, and `LAPTOP_HOST "192.0.2.10"`
   (TEST-NET-1, reserved for documentation). There is **no usable default
   credential or host**. Configure real values in a private build copy; do not
   put the password in a shell command or commit that copy.
- `encoder/robot_4wheel_calibration_tcp/README.md`: replaced the concrete
  example laptop IP with a note that the IP is a build-time deployment value,
  and documented the build-flag requirement.
- `encoder/robot_4wheel_calibration_tcp/mecanum_control_gui.py`: the hard-coded
  default serial port is now an empty string, so the operator must choose the
  port instead of inheriting one machine's device.
- `legacy-no-encoder/README_UART_API_MPU6050.md`: the Python example port value
  is now `"<serial-port>"` with Windows/Linux examples.
- `encoder/PROJECT-NOTES.md`: provenance header added; the rows pointing at
  internal `docs/superpowers/` notes and the unverified `.rar` were removed.
- `firmware/README.md`, `encoder/PROJECT-NOTES.md`, `../hardware/README.md`:
  absolute paths that embedded the author's Windows home directory were
  replaced with a neutral description. No source content changed.

All other selected files were scanned for SSID/password/token/key literals,
private IPv4 addresses, and local device identifiers; none were found beyond
the values above. `legacy-no-encoder/i2c-addr.txt` records an I2C address
(`0x68`, MPU6050), which is a hardware fact rather than a secret, and is kept.
The Bluetooth device name `ROBOT-4WHEEL-BT` in the BT sketch is a generic
advertised name, not a private identifier.

## Compatibility with the ROS 2 stack

For ROS 2 use the integrated `robot_wheel_calibration` sketch in
[`Tier1_Windows_GroundStation/`](../Tier1_Windows_GroundStation/). It matches
the `mecanum_base` serial contract. The exploratory sketches in **this**
directory do **not**:

| Layer | Port / baud | Host → board | Board → host |
| --- | --- | --- | --- |
| `Tier3_RaspberryPi_Robot/ros2_ws/.../mecanum_base_node.py` | `/dev/esp32`, 115200 | `MOTORS,fl,fr,rl,rr` (plain ASCII, newline) | `TELEM,fl,fr,rl,rr,heading,roll,pitch,mode` |
| `encoder/robot_4wheel_calibration_tcp` | TCP 5000 (USB 115200) | `@TYPE,key=value*HH\n`, CRC-8/MAXIM | `@TYPE,...,*HH` frames |
| `encoder/robot_4wheel_uart_*`, `robot_uart_calibration` | USB 115200 / 230400 | CRC-8/MAXIM framing or `KEY,value` text | CRC-framed telemetry |
| `legacy-no-encoder/RobotESP32_RPi_Final_v2` | USB 230400 | `VEL,vx,vy,wz`, `STOP`, `MOTOR,...` | `TELEM,hz`-rate text + `ACK`/`INFO` |

Do not substitute these calibration and legacy sketches for the ROS 2 sketch.
Confirm encoder signs, motor directions and the physical harness before use.

Other unresolved items carried over from the source notes:

- **Conflicting motor pin maps.** `Encoder YES` uses FL 25/26 and FR 32/33
  (`PROJECT-NOTES.md`, section 4), while
  `legacy-no-encoder/RobotESP32_RPi_Final_v2` uses FL 32/33 and FR 25/26.
  The two branches disagree about which physical side FL/FR are. Do not trust
  either table until it is checked against the harness.
- **RR/RL relabeling.** Some sketches keep an established RR/RL remap in the
  wire labels; `PROJECT-NOTES.md` flags this as a data-matching risk.
- **No physical stop in software.** Every branch relies on a command watchdog
  (300 ms class) plus motor-output release. That is not a brake, not a power
  cutoff, and not a substitute for the physical motor cutoff switch. Wheels
  must be lifted for any bench test.
- **No odometry/ROS integration in firmware.** No `/odom`, TF, PID wheel-speed
  loop, or Nav2 interface exists on this side.

## Checks run for this import

- File inventory and a scoped secret scan (see parent report); no test suite,
  build, flash, or hardware run was performed here.
- The Python helpers were not executed in this lane: they need Tkinter and
  `pyserial`, and the only hardware-free assertions live in
  `robot_4wheel_calibration_tcp/test_*.py` and
  `robot_4wheel_uart_transport/test_protocol.py`, which the integrating owner
  can run with `python -m unittest discover` in those directories.

## Licensing

No license header, SPDX tag, or `LICENSE` file was found in any selected
sketch, helper, or document. The repository-root `LICENSE` (MIT) covers the
published ROS 2/UI release and is **not** asserted here; these firmware files
are republished without a new license until the author states one. Do not add
a blanket license without that decision.

# Hướng dẫn UART/API – ESP32 Mecanum + MPU6050

> **Phạm vi:** tài liệu này mô tả giao thức đang dùng cho ESP32 điều khiển 4 bánh mecanum + MPU6050.<br>
> **Firmware:** `robot-esp32-1.0`<br>
> **Mục tiêu:** PC, Raspberry Pi hoặc controller khác chỉ cần tuân theo giao thức này để điều khiển robot và đọc telemetry.

![Kiến trúc hệ thống](images/01_architecture.svg)

---

## 1. Kiến trúc hệ thống

ESP32 trên robot là **low-level controller**:

- nhận lệnh chuyển động qua UART/USB-UART;
- tính mecanum mixer;
- điều khiển 4 motor bằng PWM open-drain;
- đọc MPU6050 qua I²C;
- chạy watchdog;
- gửi telemetry về host.

Host **không cần điều khiển từng chân motor**. Host chỉ cần gửi lệnh như:

```text
VEL,0.40,0.00,0.00
STOP
STATUS
```

```mermaid
flowchart LR
    H[PC / Raspberry Pi / Controller] <-->|ASCII UART 230400| E[ESP32 Robot]
    E --> M[4 motor mecanum]
    I[MPU6050] <-->|I2C 400 kHz| E
    E -->|TEL / ACK / ERR / EVT| H
```

---

## 2. Phần cứng và pin đã chốt

![Sơ đồ chân](images/02_wiring.svg)

### 2.1 Motor

| Bánh vật lý | GPIO A | GPIO B |
|---|---:|---:|
| **FL** – Front Left | 32 | 33 |
| **FR** – Front Right | 25 | 26 |
| **RL** – Rear Left | 18 | 19 |
| **RR** – Rear Right | 16 | 17 |

XY-160D:

- `ENA / ENB → 5 V` cố định.
- GND tín hiệu XY-160D phải chung GND với ESP32.
- Logic đang dùng là **open-drain**:
  - `LOW` = ESP32 kéo xuống GND.
  - `HIGH` = ESP32 nhả chân, driver tự kéo lên.

> Không đổi cách lái chân này sang HIGH/LOW push-pull nếu chưa kiểm tra lại phần cứng.

### 2.2 MPU6050

| MPU6050 | ESP32 |
|---|---|
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

Thông số firmware:

- I²C: `400 kHz`
- địa chỉ dò tự động: `0x68` hoặc `0x69`
- gyro: `±250 °/s`
- accelerometer: `±2 g`
- chu kỳ đọc: `100 Hz`

---

## 3. UART đang dùng

### 3.1 Thông số

| Tham số | Giá trị |
|---|---|
| Baudrate | **230400** |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 |
| Flow control | None |
| Encoding | ASCII |
| Kết thúc lệnh | `LF` = `\n` |

Firmware dùng:

```cpp
Serial.begin(230400);
```

Tức là API hiện tại chạy trên **`Serial` / UART0**, thường đi qua chip USB-UART onboard của board ESP32.

### 3.2 Cách kết nối khuyến nghị hiện tại

**PC / Raspberry Pi → cáp USB → ESP32**

Ưu điểm:

- không cần thêm dây TX/RX;
- serial qua một cáp USB;
- Python dùng `/dev/ttyUSBx`, `/dev/ttyACMx` hoặc `COMx`.

### 3.3 Nếu đấu UART0 trực tiếp

ESP32 classic thường dùng:

- TX0 = GPIO1
- RX0 = GPIO3

```text
HOST TX  ----> ESP32 RX0
HOST RX  <---- ESP32 TX0
HOST GND ----- ESP32 GND
```

**Không đưa 5 V logic vào RX ESP32.** Mức logic ESP32 là 3.3 V.

> UART0 cũng dùng cho nạp code/debug. Khi dùng TX0/RX0 trực tiếp, tránh để thiết bị ngoài phát dữ liệu lúc upload hoặc boot.

---

## 4. Quy tắc đóng gói lệnh

Mỗi command là một dòng ASCII:

```text
COMMAND,param1,param2,...\n
```

Ví dụ:

```text
VEL,0.4,0.0,0.0\n
```

- Không có checksum/CRC trong protocol hiện tại.
- Firmware xử lý command khi nhận `\n`.
- `\r` bị bỏ qua, nên `\n` và `\r\n` đều dùng được.

---

## 5. Hệ tọa độ chuyển động

```text
                 +VX
              FORWARD
                 ↑
                 |
     -VY  ←  ROBOT  →  +VY
      LEFT               RIGHT

              +WZ = quay phải / CW
              -WZ = quay trái / CCW
```

| Giá trị | Ý nghĩa |
|---|---|
| `vx > 0` | tiến |
| `vx < 0` | lùi |
| `vy > 0` | ngang phải |
| `vy < 0` | ngang trái |
| `wz > 0` | quay phải / clockwise |
| `wz < 0` | quay trái / counter-clockwise |

Mỗi giá trị được giới hạn trong `-1.0 ... +1.0`.

---

# 6. API điều khiển

## 6.1 `HELLO`

Gửi:

```text
HELLO
```

ESP32 trả:

```text
HELLO,robot-esp32-1.0,PROTO=1
```

Dùng để handshake và xác nhận version.

---

## 6.2 `PING`

```text
PING
```

Trả:

```text
PONG,123456
```

Số phía sau là `millis()` của ESP32.

---

## 6.3 `STOP`

```text
STOP
```

Trả:

```text
ACK,STOP
```

Firmware hủy timed move, xóa velocity, đưa target/current về 0 và brake cả 4 motor.

**Host nên gửi STOP khi nhả điều khiển hoặc thoát chương trình.**

---

## 6.4 `VEL,vx,vy,wz`

Command chính cho điều khiển robot.

```text
VEL,0.5,0,0      # tiến
VEL,-0.5,0,0     # lùi
VEL,0,-0.5,0     # ngang trái
VEL,0,0.5,0      # ngang phải
VEL,0,0,-0.4     # quay trái
VEL,0,0,0.4      # quay phải
VEL,0.6,0.3,-0.2 # vừa tiến, ngang phải, quay trái
```

Firmware normalize mixer nếu vector tổng vượt 1.0.

### Watchdog

`VEL` là streaming command. Host nên gửi ở **20–50 Hz**.

Nếu robot đang chạy mà không nhận motion command mới quá **300 ms**:

```text
hardStop()
fault bit 2 = 1
```

**Không gửi VEL một lần rồi bỏ mặc robot chạy.**

![Chu kỳ giao tiếp](images/03_protocol_flow.svg)

---

## 6.5 `MOVE,vx,vy,wz,ms`

Chạy trong thời gian xác định.

```text
MOVE,0.4,0,0,1500
```

→ tiến 40% trong 1500 ms.

- thời gian hợp lệ: `50 ... 5000 ms`
- trả ngay: `ACK,MOVE`
- hết thời gian: `EVT,TIMED_MOVE_DONE`
- timed command tạm bỏ qua command watchdog khi đang chạy.

Dùng cho bench test, không nên thay thế control loop navigation.

---

## 6.6 `MOTOR,id,value`

Test riêng một bánh.

| ID | Bánh |
|---:|---|
| 0 | FL |
| 1 | FR |
| 2 | RL |
| 3 | RR |

`value = -1.0 ... +1.0`

```text
MOTOR,0,0.5
MOTOR,0,-0.5
```

Đây là streaming command và vẫn chịu watchdog 300 ms.

---

## 6.7 `MOTOR,id,value,ms`

```text
MOTOR,2,0.5,1000
```

→ RL chạy 50% trong 1 giây.

Trả:

```text
ACK,MOTOR_TIMED
```

Kết thúc:

```text
EVT,TIMED_MOVE_DONE
```

---

## 6.8 `SPEED,value`

Giới hạn công suất toàn robot.

```text
SPEED,0.35
```

Range `0.0 ... 1.0`.

Mặc định firmware:

```text
0.60
```

Trả `ACK,SPEED`.

Thay đổi chỉ nằm trong RAM cho tới khi gửi `SAVE`.

---

## 6.9 `TRIM,fl,fr,rl,rr`

Range mỗi bánh `0.50 ... 1.50`.

```text
TRIM,1.00,0.96,1.03,1.00
```

Trả `ACK,TRIM`.

Dùng để cân sai lệch lực giữa các motor.

---

## 6.10 `MINPWM,fl,fr,rl,rr`

Range `0 ... 220`.

```text
MINPWM,35,40,38,36
```

Trả `ACK,MINPWM`.

Dùng để bù vùng chết của motor.

---

## 6.11 `INV,fl,fr,rl,rr`

```text
0 = bình thường
1 = đảo chiều
```

Ví dụ:

```text
INV,0,1,0,0
```

Trả `ACK,INV`.

Không nên dùng INV để vá lỗi mapping vị trí bánh.

---

## 6.12 `RAMP,value`

Control loop motor chạy `5 ms = 200 Hz`.

Range:

```text
0 ... 80
```

Ví dụ:

```text
RAMP,8
```

Mặc định `8`. `0` = không ramp.

Firmware luôn đi qua zero trước khi đảo dấu motor.

---

# 7. MPU6050 và telemetry

## 7.1 `TELEM,hz`

```text
TELEM,20
```

- `0` = OFF
- `1 ... 100 Hz`
- mặc định = `50 Hz`

Trả `ACK,TELEM`.

---

## 7.2 Dòng `TEL`

Format:

```text
TEL,ms,flags,fl,fr,rl,rr,ax,ay,az,gx,gy,gz,roll,pitch,yaw
```

Ví dụ:

```text
TEL,15342,0,112,-112,112,-112,0.0120,-0.0060,1.0030,0.150,-0.070,2.410,0.32,-0.18,14.62
```

| Field | Ý nghĩa | Đơn vị |
|---|---|---|
| `ms` | uptime ESP32 | ms |
| `flags` | bitmask lỗi | - |
| `fl/fr/rl/rr` | PWM output thực tế | -255..255 |
| `ax/ay/az` | acceleration | g |
| `gx/gy/gz` | gyro | °/s |
| `roll/pitch/yaw` | góc tính toán | degree |

Motor output là giá trị sau trim/invert/minPWM.

---

## 7.3 Yaw của MPU6050

MPU6050 không có magnetometer.

- roll/pitch: complementary filter giữa accel + gyro;
- yaw: tích phân `gz`;
- yaw sẽ drift theo thời gian.

Yaw phù hợp cho chuyển động ngắn và fusion với LiDAR/SLAM, không phải heading tuyệt đối lâu dài.

---

## 7.4 `ZEROYAW`

```text
ZEROYAW
```

Trả:

```text
ACK,ZEROYAW
```

Đặt yaw hiện tại về 0, không calibrate gyro lại.

---

## 7.5 `CALIMU`

```text
CALIMU
```

ESP32 hard-stop motor trước khi calibration.

Trình tự bình thường:

```text
EVT,IMU_CAL_START
EVT,IMU_CAL_DONE
ACK,CALIMU
```

Nếu lỗi:

```text
ERR,IMU_CAL
ERR,CALIMU
```

Robot phải đứng yên, không rung khi calibrate. Firmware lấy khoảng 600 mẫu gyro và cũng calibrate lúc boot nếu tìm thấy MPU6050.

---

## 7.6 `RAW,0|1`

```text
RAW,1
```

Trả `ACK,RAW`.

Khi bật, ngoài `TEL` sẽ có:

```text
IMURAW,ms,ax,ay,az,gx,gy,gz,temp
```

Các giá trị này là **raw ADC counts**, không phải g hoặc °/s.

Tắt:

```text
RAW,0
```

---

# 8. Fault flags

| Bit | Decimal | Ý nghĩa |
|---:|---:|---|
| 0 | 1 | MPU6050 không tìm thấy |
| 1 | 2 | lỗi đọc MPU6050 |
| 2 | 4 | command watchdog timeout |
| 3 | 8 | serial RX overflow |

Ví dụ `flags=5` nghĩa là bit 0 + bit 2.

Python:

```python
if flags & (1 << 2):
    print("Command timeout")
```

---

# 9. `STATUS`

Gửi:

```text
STATUS
```

Ví dụ phản hồi:

```text
STATUS,robot-esp32-1.0,baud=230400,pwm=500,max=0.600,ramp=8,tel=50,imu=1,mpu=0x68,flags=0
CFG,TRIM,1.000,1.000,1.000,1.000
CFG,MINPWM,0,0,0,0
CFG,INV,0,0,0,0
```

Dùng để kiểm tra firmware, MPU6050, config và fault trước khi cho robot chạy.

---

# 10. Lưu cấu hình

## `SAVE`

```text
SAVE
```

Trả `ACK,SAVE`.

Các config được lưu NVS:

- SPEED
- TRIM
- MINPWM
- INV
- RAMP
- TELEM

## `DEFAULT`

```text
DEFAULT
```

Trả `ACK,DEFAULT`.

Mặc định:

```text
maxSpeed  = 0.60
rampStep  = 8
telemetry = 50 Hz
trim      = 1.0 mỗi bánh
minPWM    = 0
invert    = false
```

---

# 11. ACK / ERR / EVT

Host nên parse theo prefix.

```text
ACK,<command>
ERR,<reason>
EVT,<event>
```

Ví dụ:

```text
ACK,SPEED
ERR,MOTOR_ID
ERR,RX_OVERFLOW
EVT,IMU_CAL_START
EVT,IMU_CAL_DONE
EVT,TIMED_MOVE_DONE
```

Host không nên giả định một command chỉ sinh đúng một dòng phản hồi.

---

# 12. Startup sequence khuyến nghị

```text
HELLO
STATUS
TELEM,20
SPEED,0.30
STOP
```

Luồng:

```text
open serial
↓
đợi board ổn định nếu mở COM làm ESP32 reset
↓
HELLO
↓
STATUS
↓
STOP
↓
start control loop 20–50 Hz
```

---

# 13. Control loop chuẩn

```mermaid
flowchart TD
    A[Mở Serial] --> B[HELLO]
    B --> C[STATUS]
    C --> D[STOP]
    D --> E[Đọc joystick/navigation]
    E --> F[Tính vx vy wz]
    F --> G[Gửi VEL]
    G --> H[Đọc TEL]
    H --> I{Còn điều khiển?}
    I -->|Có| E
    I -->|Không| J[STOP]
```

Khuyến nghị:

```text
VEL TX        20–50 Hz
Telemetry RX  20–50 Hz
```

---

# 14. Python tối thiểu

Cài:

```bash
python -m pip install pyserial
```

Ví dụ:

```python
import serial
import time

ser = serial.Serial(
    "<serial-port>",  # e.g. COMx on Windows or /dev/ttyUSB0 on Linux
    230400,
    timeout=0.05
)

time.sleep(1.0)

def send(cmd):
    ser.write((cmd + "\n").encode("ascii"))

send("HELLO")
send("STATUS")
send("TELEM,20")
send("SPEED,0.30")
send("STOP")

try:
    while True:
        send("VEL,0.30,0.00,0.00")

        while ser.in_waiting:
            line = ser.readline().decode(
                "utf-8",
                errors="replace"
            ).strip()
            if line:
                print(line)

        time.sleep(0.03)   # ~33 Hz

except KeyboardInterrupt:
    send("STOP")

finally:
    send("STOP")
    ser.close()
```

---

# 15. Parse telemetry bằng Python

```python
def parse_tel(line):
    p = line.split(",")

    if len(p) != 16 or p[0] != "TEL":
        return None

    return {
        "ms": int(p[1]),
        "flags": int(p[2]),
        "fl": int(p[3]),
        "fr": int(p[4]),
        "rl": int(p[5]),
        "rr": int(p[6]),
        "ax": float(p[7]),
        "ay": float(p[8]),
        "az": float(p[9]),
        "gx": float(p[10]),
        "gy": float(p[11]),
        "gz": float(p[12]),
        "roll": float(p[13]),
        "pitch": float(p[14]),
        "yaw": float(p[15]),
    }
```

---

# 16. Ví dụ session hoàn chỉnh

```text
HOST> HELLO
ESP < HELLO,robot-esp32-1.0,PROTO=1

HOST> STATUS
ESP < STATUS,robot-esp32-1.0,baud=230400,pwm=500,max=0.600,ramp=8,tel=50,imu=1,mpu=0x68,flags=0
ESP < CFG,TRIM,1.000,1.000,1.000,1.000
ESP < CFG,MINPWM,0,0,0,0
ESP < CFG,INV,0,0,0,0

HOST> SPEED,0.35
ESP < ACK,SPEED

HOST> TELEM,20
ESP < ACK,TELEM

HOST> VEL,0.45,0.00,0.00
HOST> VEL,0.45,0.00,0.00
HOST> VEL,0.45,0.00,0.00
ESP < TEL,15342,0,...

HOST> STOP
ESP < ACK,STOP
```

---

# 17. Nguyên tắc an toàn cho host controller

1. **Luôn có STOP.**
2. Gửi `VEL` liên tục, không gửi một lần rồi bỏ mặc.
3. Không disable watchdog để “cho dễ test”.
4. Lần đầu chạy nên dùng `SPEED,0.20`.
5. Không calibrate IMU khi robot đang rung/chạy.
6. Host phải đọc serial liên tục để tránh TX buffer ESP32 đầy.
7. Parse được ít nhất: `TEL`, `ACK`, `ERR`, `EVT`, `STATUS`, `CFG`, `HELLO`, `PONG`.
8. Mất joystick/navigation input → gửi `STOP`.
9. Nếu host crash, watchdog ESP32 là lớp bảo vệ cuối cùng sau khoảng 300 ms.

---

# 18. Tóm tắt API nhanh

| Command | Chức năng |
|---|---|
| `HELLO` | handshake |
| `PING` | kiểm tra kết nối |
| `STOP` | dừng robot |
| `VEL,vx,vy,wz` | điều khiển mecanum liên tục |
| `MOVE,vx,vy,wz,ms` | di chuyển timed |
| `MOTOR,id,value` | test motor liên tục |
| `MOTOR,id,value,ms` | test motor timed |
| `SPEED,value` | giới hạn tốc độ |
| `TRIM,...` | cân motor |
| `MINPWM,...` | PWM tối thiểu |
| `INV,...` | đảo chiều motor |
| `RAMP,value` | độ mượt tăng/giảm PWM |
| `TELEM,hz` | tốc độ telemetry |
| `RAW,0/1` | raw MPU6050 |
| `ZEROYAW` | zero yaw |
| `CALIMU` | calibrate gyro |
| `STATUS` | trạng thái + config |
| `SAVE` | lưu NVS |
| `DEFAULT` | reset config |

---

# 19. Ghi chú cho controller tương lai

Protocol được cố ý tách khỏi thiết bị host:

```text
Python PC ───────┐
Raspberry Pi ────┼──> cùng UART/API ──> ESP32 motor controller
ESP32 khác ──────┘
```

Firmware hiện tại nhận API qua `Serial/UART0`. Nếu sau này dùng **ESP32 thứ hai nối UART riêng**, nên bổ sung một `HardwareSerial` riêng vào firmware robot thay vì tranh UART0 với USB debug. API text phía trên có thể giữ nguyên.

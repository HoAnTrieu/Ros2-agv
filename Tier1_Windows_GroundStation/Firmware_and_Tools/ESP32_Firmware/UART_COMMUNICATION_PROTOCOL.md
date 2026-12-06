# TÀI LIỆU GIAO THỨC TRUYỀN THÔNG UART ROBOT MECANUM (ESP32)
> **Dành cho AI Agent, Kỹ sư Điều khiển & Lập trình viên ROS 2**<br>
> **Firmware nguồn**: `robot_wheel_calibration.ino`<br>
> **Phiên bản giao thức**: v2.4 (Đồng bộ động học `robot_4wheel_uart_debug` & Hệ tọa độ Oxy +Y Tiến)<br>
> **Ngày cập nhật**: 30/10/2026<br>

---

## 1. THÔNG SỐ VẬT LÝ VÀ ĐẶC TẢ LỚP VẬT LÝ (PHYSICAL LAYER)

### 1.1. Cấu hình Serial UART
- **Cổng kết nối**: USB-to-UART (mặc định `COM3` trên Windows hoặc `/dev/ttyUSB0` / `/dev/ttyACM0` trên Linux/Raspberry Pi).
- **Baud Rate**: `115200` bps
- **Data Bits**: `8`
- **Parity**: `None`
- **Stop Bits**: `1`
- **Flow Control**: `None`
- **Ký tự kết thúc dòng (Line Delimiter)**: Ký tự xuống dòng `\n` (ASCII `0x0A`). Code tự động `trim()` bỏ `\r` (ASCII `0x0D`).

### 1.2. Kích thước cơ khí & Động học xe (Kinematic Parameters)
| Đại lượng cơ học | Giá trị danh định | Giá trị hiệu chuẩn (Calibrated) | Ghi chú trong ROS 2 / TF |
| :--- | :--- | :--- | :--- |
| **Chiều dài cơ sở (Wheelbase 2x)** | 160 mm | **160.0 mm** (L_x = 0.080 m) | Trục trước ↔ Trục sau |
| **Độ rộng vệt bánh (Track width 2y)** | 190 mm | **190.0 mm** (L_y = 0.095 m) | Bánh trái ↔ Bánh phải |
| **Tổng khoảng cách động học** | 175 mm | **L_x + L_y = 0.175 m** | Dùng cho ma trận Mecanum Jacobian |
| **Đường kính bánh xe (D)** | 80.0 mm | **D_eff = 78.80 mm** | Bán kính hiệu dụng R_eff = 0.03940 m |
| **Số xung / 1 vòng quay (CPR)** | 1320 xung | **1320.0 counts/rev** | 11 × 30 × 4 (Quad ISR) |
| **Số xung / 1 mét di chuyển** | 5252.11 xung | **5173.75 counts/m** | Hệ số trượt mặt sàn S = 0.98508 |
| **Hệ số cân bằng tốc độ (Trim)** | 1.0, 1.0, 1.0, 1.0 | FL: 1.0087, FR: 1.0056, RL: 0.9956, RR: 0.9903 | Bù lệch ma sát động cơ |

---

## 2. QUY ƯỚC HỆ TỌA ĐỘ VÀ ÁNH XẠ SANG ROS 2 (REP-103)

### 2.1. Hệ Tọa Độ Thân Xe Trên GUI / Firmware ESP32
Đặt theo góc nhìn la bàn / màn hình Oxy thực tế:
- **Trục +Y (Tiến - Forward)**: 0.00° (Góc định hướng 0 rad, vector [X=0, Y=+1]).
- **Trục +X (Sang phải - Right)**: +90.00° (vector [X=+1, Y=0]).
- **Trục -X (Sang trái - Left)**: -90.00° hoặc 270.00° (vector [X=-1, Y=0]).
- **Trục -Y (Lùi - Backward)**: 180.00° (vector [X=0, Y=-1]).

```text
                 +Y (Tiến - Forward, 0°)
                         ▲
                         │
     [FL Bánh Trước Trái]│ [FR Bánh Trước Phải]
            ┌────────────┼────────────┐
            │            │            │
-X (Trái) ◄─┼────────────O────────────┼─► +X (Phải, +90°)
( -90° )    │            │            │
            └────────────┼────────────┘
     [RL Bánh Sau Trái]  │ [RR Bánh Sau Phải]
                         │
                         ▼
                 -Y (Lùi - Backward, 180°)
```

### 2.2. Ánh Xạ Chuẩn Sang Hệ Tọa Độ ROS 2 (REP-103 base_link)
Trong hệ sinh thái ROS 2 (Nav2 / SLAM Toolbox / TF2), quy chuẩn REP-103 quy định:
- **Trục +X_ros**: Hướng về phía trước mũi xe (Forward).
- **Trục +Y_ros**: Hướng sang sườn bên trái xe (Left).
- **Trục +Z_ros**: Hướng thẳng đứng lên trời (Up).
- **Vận tốc góc +ω_z**: Chiều quay ngược chiều kim đồng hồ (CCW).

**Bảng ánh xạ biến đổi tọa độ giữa ROS 2 và ESP32:**
```text
┌─────────────────────────┬─────────────────────────┬──────────────────────────────────────────┐
│ Đại lượng ROS 2 (REP-103│ Đại lượng ESP32 Firmware│ Công thức chuyển đổi                     │
├─────────────────────────┼─────────────────────────┼──────────────────────────────────────────┤
│ cmd_vel.linear.x (m/s)  │ v_forward (m/s)         │ v_forward = +cmd_vel.linear.x            │
│ cmd_vel.linear.y (m/s)  │ v_strafe_left (m/s)     │ v_strafe_right = -cmd_vel.linear.y       │
│ cmd_vel.angular.z (rad/s│ ω_ccw (rad/s)           │ ω_cw = -cmd_vel.angular.z                │
│ odom.pose.position.x (m)│ Y_esp (m)               │ position.x = +Y_esp                      │
│ odom.pose.position.y (m)│ -X_esp (m)              │ position.y = -X_esp                      │
│ odom.pose.orientation   │ Yaw_esp (deg)           │ θ_ros = -(Yaw_esp - Ref_Yaw) × (π / 180) │
└─────────────────────────┴─────────────────────────┴──────────────────────────────────────────┘
```

### 2.3. Động Học Vi Phân Mecanum Trong ROS 2 (Inverse Kinematics)
Từ vận tốc thân xe `cmd_vel (v_x, v_y, ω_z)`, tính vận tốc dài 4 bánh xe:

```text
┌        ┐   ┌                                   ┐ ┌       ┐
│  v_FL  │   │  1   -1   -(L_x + L_y)            │ │  v_x  │
│  v_FR  │ = │  1   +1   +(L_x + L_y)            │ │  v_y  │
│  v_RL  │   │  1   +1   -(L_x + L_y)            │ │  ω_z  │
│  v_RR  │   │  1   -1   +(L_x + L_y)            │ └       ┘
└        ┘   └                                   ┘
```

Trong đó:
- `L_x = 0.080 m` (nửa chiều dài cơ sở).
- `L_y = 0.095 m` (nửa độ rộng vệt bánh).
- `(L_x + L_y) = 0.175 m`.
- Vận tốc góc bánh xe: `ω_wheel_i = v_i / R_eff` (với `R_eff = 0.03940 m`).

---

## 3. VECTOR ĐIỀU KHIỂN ĐỘNG HỌC 4 BÁNH (MOTOR MOTION VECTORS)

Khớp chuẩn 100% với firmware tham chiếu `robot_4wheel_uart_debug.ino`:
*(Dấu +1 là chiều quay tiến của bánh, -1 là chiều quay lùi)*

| Lệnh di chuyển | Ý nghĩa động học | FL (Trước Trái) | FR (Trước Phải) | RL (Sau Trái) | RR (Sau Phải) |
| :--- | :--- | :---: | :---: | :---: | :---: |
| **`FWD`** | Chạy Tiến thẳng (+Y) | +1 | +1 | +1 | +1 |
| **`BACK`** | Chạy Lùi thẳng (-Y) | -1 | -1 | -1 | -1 |
| **`RIGHT`** | Dạt ngang sang Phải (+X) | +1 | -1 | +1 | -1 |
| **`LEFT`** | Dạt ngang sang Trái (-X) | -1 | +1 | -1 | +1 |
| **`ROT_R` / `CW`** | Xoay tròn tại chỗ sang Phải (Cùng chiều kim đồng hồ) | +1 | -1 | -1 | +1 |
| **`ROT_L` / `CCW`** | Xoay tròn tại chỗ sang Trái (Ngược chiều kim đồng hồ) | -1 | +1 | +1 | -1 |
| **`STOP`** | Dừng toàn bộ 4 bánh | 0 | 0 | 0 | 0 |

---

## 4. DỮ LIỆU TELEMETRY ĐẨY TỰ ĐỘNG TỪ ESP32 LÊN HOST (UPLINK @ 20Hz)

ESP32 tự động phát gói dữ liệu trạng thái định kỳ mỗi **50 ms (20 Hz)** theo cấu trúc CSV:

### Cú pháp:
```text
TELEM,<fl>,<fr>,<rl>,<rr>,<heading>,<roll>,<pitch>,<mode>\n
```

### Bảng giải thích trường dữ liệu:
| STT | Trường | Kiểu dữ liệu | Phạm vi giá trị | Đơn vị | Ý nghĩa |
| :---: | :--- | :---: | :---: | :---: | :--- |
| 1 | `fl` | `int32` | -2^31 .. +2^31-1 | Xung (ticks) | Số xung tích lũy bánh Trước Trái |
| 2 | `fr` | `int32` | -2^31 .. +2^31-1 | Xung (ticks) | Số xung tích lũy bánh Trước Phải *(Đã đảo chiều cơ khí)* |
| 3 | `rl` | `int32` | -2^31 .. +2^31-1 | Xung (ticks) | Số xung tích lũy bánh Sau Trái |
| 4 | `rr` | `int32` | -2^31 .. +2^31-1 | Xung (ticks) | Số xung tích lũy bánh Sau Phải *(Đã đảo chiều cơ khí)* |
| 5 | `heading` | `float` | `0.00` – `360.00` | Độ (°) | Góc Yaw BNO055 tuyệt đối (La bàn địa từ) |
| 6 | `roll` | `float` | `-180.00` – `+180.00` | Độ (°) | Góc nghiêng ngang của thân xe |
| 7 | `pitch` | `float` | `-180.00` – `+180.00` | Độ (°) | Góc chúc/ngóc đầu xe |
| 8 | `mode` | `int` | `0` – `4` | Mã trạng thái | Chế độ hoạt động hiện tại của Motion Controller (Xem bảng dưới) |

### Bảng mã Chế độ hoạt động (`mode`):
- `0` = `MODE_IDLE`: Xe đang đứng yên, động cơ ngắt PWM.
- `1` = `MODE_MANUAL`: Đang chạy chế độ Jogpad điều khiển tay.
- `2` = `MODE_RUN_TURNS`: Đang chạy bài test quay N vòng đo CPR.
- `3` = `MODE_RUN_DIST`: Đang chạy bài test đo khoảng cách thẳng (1m test).
- `4` = `MODE_ROTATE_DEG`: Đang xoay góc tại chỗ có khép vòng kín IMU.

### Ví dụ chuỗi nhận được từ ESP32:
```text
TELEM,5120,5115,5130,5122,96.44,0.12,-0.45,0
```
→ *Giải mã*: FL=5120 xung, FR=5115 xung, RL=5130 xung, RR=5122 xung, Góc Yaw=96.44°, Roll=+0.12°, Pitch=-0.45°, Trạng thái IDLE.

---

## 5. TẬP LỆNH ĐIỀU KHIỂN & CẤU HÌNH (DOWNLINK COMMANDS: AGENT -> ESP32)

Mỗi lệnh gửi xuống ESP32 là một dòng văn bản kết thúc bằng `\n`. ESP32 phản hồi ngay lập tức bằng gói `ACK` tương ứng.

### 5.1. Nhóm Lệnh Cơ Bản & An Toàn

#### 1. Lệnh Ping (Kiểm tra sống/chết & độ trễ)
- **Cú pháp gửi**: `PING\n`
- **Phản hồi từ ESP32**: `PONG,<millis>\n`
- **Ví dụ**:
  - Gửi: `PING\n`
  - Nhận: `PONG,142857\n`

#### 2. Lệnh Dừng khẩn cấp (Emergency Stop)
- **Cú pháp gửi**: `STOP\n`
- **Tác vụ**: Ngắt ngay lập tức toàn bộ PWM của 4 động cơ, chuyển `mode = MODE_IDLE`.
- **Phản hồi từ ESP32**: `ACK,STOP\n`

#### 3. Lệnh Đặt lại 4 bộ đếm Encoder về 0 (Zero Encoders)
- **Cú pháp gửi**: `ZERO\n`
- **Tác vụ**: Xóa các biến `rawEncoderCounts[0..3] = 0` trong ISR an toàn.
- **Phản hồi từ ESP32**: `ACK,ZERO\n`

---

### 5.2. Nhóm Lệnh Điều Khiển Di Chuyển (Motion Commands)

#### 4. Lệnh Điều Khiển Trực Tiếp 4 Động Cơ Cho ROS 2 (Direct 4-Wheel Motor PWM)
- **Cú pháp gửi**: `MOTORS,<fl>,<fr>,<rl>,<rr>\n`
- **Tham số**:
  - `<fl>, <fr>, <rl>, <rr>`: Giá trị PWM có dấu từ `-100` đến `+100` (%) của từng bánh xe.
    - Dấu dương (`+`): Bánh xe quay theo chiều tiến.
    - Dấu âm (`-`): Bánh xe quay theo chiều lùi.
    - Bằng `0`: Ngắt điện động cơ (dừng bánh).
- **Tần số gửi khuyến nghị**: `20 Hz` đến `50 Hz` từ ROS 2 node `mecanum_base_node`.
- **Cơ chế an toàn (Watchdog Timer 400ms)**: Nếu ESP32 không nhận được thêm lệnh `MOTORS` hoặc `JOG` nào trong vòng 400 ms (do đứt cáp USB hoặc node ROS 2 bị treo), ESP32 sẽ **tự động ngắt toàn bộ PWM về 0% ngay lập tức** để chống trôi xe/va chạm.
- **Phản hồi**: Không gửi ACK định kỳ để tối ưu băng thông UART ở tần số cao; trạng thái xe được cập nhật liên tục qua gói tin `TELEM` 20Hz.
- **Ví dụ**:
  ```text
  Gửi: MOTORS,40,40,40,40\n  (Cả 4 bánh cùng tiến ở 40% PWM)
  Gửi: MOTORS,50,-50,-50,50\n (Quay tại chỗ CW)
  Gửi: MOTORS,0,0,0,0\n      (Dừng chủ động)
  ```

#### 5. Lệnh Jogpad (Di chuyển liên tục theo hướng và tốc độ)
- **Cú pháp gửi**: `JOG,dir=<DIR>,speed=<SPD>\n`
- **Tham số**:
  - `<DIR>`: `FWD` | `BACK` | `LEFT` | `RIGHT` | `ROT_R` (hoặc `CW`) | `ROT_L` (hoặc `CCW`) | `STOP`
  - `<SPD>`: Phần trăm công suất PWM từ `15` đến `100` (mặc định `35`).
- **Phản hồi**: `ACK,JOG=<DIR>\n`
- **Cơ chế đặc biệt**: Khi di chuyển `FWD` hoặc `BACK` và cờ `Heading Lock` đang bật, firmware tự động áp dụng PID vi sai bù lệch góc lái theo BNO055 để xe chạy thẳng tuyệt đối.
- **Ví dụ**:
  ```text
  Gửi: JOG,dir=FWD,speed=40\n
  Nhận: ACK,JOG=FWD\n
  ```

#### 5. Lệnh Chạy thẳng khoảng cách chính xác (Run Distance Test)
- **Cú pháp gửi**: `RUN_DIST,dist=<METERS>,speed=<SPD>\n`
- **Tham số**:
  - `<METERS>`: Khoảng cách tính bằng mét (dương = tiến, âm = lùi). Ví dụ: `1.0`, `-1.5`.
  - `<SPD>`: Tốc độ phần trăm từ `20` đến `80`.
- **Phản hồi tức thì**: `ACK,RUN_DIST,dist=<METERS>,needed=<TICKS>\n`
- **Sự kiện khi chạy xong**: `EVT,RUN_DIST_DONE\n` (hoặc `EVT,MOTION_TIMEOUT\n` nếu quá thời gian bảo vệ).
- **Ví dụ**:
  ```text
  Gửi: RUN_DIST,dist=1.0,speed=35\n
  Nhận ngay: ACK,RUN_DIST,dist=1.00,needed=5173\n
  ... (Robot chạy trên sàn) ...
  Nhận khi dừng: EVT,RUN_DIST_DONE\n
  ```

#### 6. Lệnh Xoay góc tại chỗ theo IMU (In-place Rotation)
- **Cú pháp gửi**: `ROTATE,deg=<DEG>,speed=<SPD>\n`
- **Tham số**:
  - `<DEG>`: Góc cần xoay tính bằng độ. Dương = quay phải (CW), Âm = quay trái (CCW).
  - `<SPD>`: Tốc độ phần trăm từ `20` đến `80`.
- **Phản hồi tức thì**: `ACK,ROTATE,targetYaw=<TARGET_YAW>\n`
- **Sự kiện khi xoay xong**: `EVT,ROTATE_DONE\n`
- **Ví dụ**:
  ```text
  Gửi: ROTATE,deg=90.0,speed=35\n
  Nhận ngay: ACK,ROTATE,targetYaw=186.44\n
  ... (Robot tự xoay và giảm tốc khi tới gần đích) ...
  Nhận khi dừng: EVT,ROTATE_DONE\n
  ```

#### 7. Lệnh Quay kiểm chứng CPR bánh xe (Run Turns)
- **Cú pháp gửi**: `RUN_TURNS,wheel=<WHEEL>,turns=<N>,speed=<SPD>\n`
- **Tham số**:
  - `<WHEEL>`: `ALL` | `FL` | `FR` | `RL` | `RR`
  - `<N>`: Số vòng quay cần chạy (ví dụ `7.0`, `-5.0`).
  - `<SPD>`: Tốc độ phần trăm từ `20` đến `90`.
- **Phản hồi tức thì**: `ACK,RUN_TURNS,target=<WHEEL>,turns=<N>\n`
- **Sự kiện khi chạy xong**: `EVT,RUN_TURNS_DONE\n`

---

### 5.3. Nhóm Lệnh Cấu Hình & Lưu Trữ Flash NVS

Mọi thông số nạp bằng các lệnh dưới đây được ghi trực tiếp vào **Flash NVS** của ESP32 (`Preferences` namespace `mecanum_calib`), không bị mất khi mất nguồn.

#### 8. Bật/Tắt Khóa hướng mũi xe (Heading Lock)
- **Cú pháp gửi**: `SET_LOCK,<0|1>\n`
  - `1`: BẬT (Khóa hướng cố định theo BNO055).
  - `0`: TẮT (Chạy vòng hở không bù góc).
- **Phản hồi**: `ACK,SET_LOCK=<0|1>\n`

#### 9. Đặt Mốc Hướng Tiến +Y (Reference Yaw)
- **Cú pháp gửi**: `SET_REF_YAW,<DEG>\n`
- **Tham số**: `<DEG>` là góc la bàn BNO055 đại diện cho trục tiến +Y (từ `0.00` đến `360.00`).
- **Phản hồi**: `ACK,SET_REF_YAW=<DEG>\n`
- **Ví dụ**: `SET_REF_YAW,96.44\n` → `ACK,SET_REF_YAW=96.44\n`

#### 10. Đặt Góc Đích Yaw Tức Thời (Target Yaw)
- **Cú pháp gửi**: `SET_TARGET_YAW,<DEG>\n`
- **Phản hồi**: `ACK,SET_TARGET_YAW=<DEG>\n`

#### 11. Cập nhật Số xung/mét (Scale Factor)
- **Cú pháp gửi**: `SET_SCALE,<FLOAT>\n`
- **Phản hồi**: `ACK,SET_SCALE=<FLOAT>\n`
- **Ví dụ**: `SET_SCALE,5173.75\n` → `ACK,SET_SCALE=5173.75\n`

#### 12. Cập nhật Hệ số Trim 4 bánh (Wheel Trim Multipliers)
- **Cú pháp gửi**: `SET_TRIM,fl=<FL>,fr=<FR>,rl=<RL>,rr=<RR>\n`
- **Phản hồi**: `ACK,SET_TRIM,<FL>,<FR>,<RL>,<RR>\n`
- **Ví dụ**:<br>
  `SET_TRIM,fl=1.0087,fr=1.0056,rl=0.9956,rr=0.9903\n`<br>
  → `ACK,SET_TRIM,1.0087,1.0056,0.9956,0.9903\n`

#### 13. Truy vấn Toàn bộ Thông số Hiệu chuẩn (Query Info)
- **Cú pháp gửi**: `INFO\n`
- **Phản hồi**: `INFO,CPR=<CPR>,SCALE=<SCALE>,REF_YAW=<REF_YAW>,BNO=<0|1>,LOCK=<0|1>\n`
- **Ví dụ**:
  ```text
  Gửi: INFO\n
  Nhận: INFO,CPR=1320.0,SCALE=5173.75,REF_YAW=96.44,BNO=1,LOCK=1\n
  ```

---

## 6. SỰ KIỆN KHỞI ĐỘNG VÀ BÁO LỖI (SYSTEM EVENTS & ERRORS)

Khi ESP32 khởi động hoặc gặp ngoại lệ, các thông điệp sau sẽ xuất hiện:
- `=== AGV MECANUM ADVANCED CALIBRATION FIRMWARE ===`: Bắt đầu khởi tạo hệ thống.
- `BNO055_READY,ADDR=0x29`: Đã nhận diện cảm biến BNO055 tại địa chỉ `0x29`.
- `WARN,BNO055_NOT_FOUND`: Cảnh báo không tìm thấy IMU trên đường I2C (GPIO21/GPIO22).
- `EVT,BNO_NVS_CALIB_RESTORED`: Đã khôi phục thành công 22 byte offset hiệu chuẩn BNO055 từ NVS.
- `SYSTEM_READY`: ESP32 đã sẵn sàng nhận lệnh từ Host/Agent.
- `ERR,UNKNOWN_CMD`: Lệnh gửi từ Host không đúng định dạng.

---

## 7. MÃ NGUỒN MẪU PYTHON DRIVER CHO AI AGENT / ROS 2

Dưới đây là một mô-đun Python độc lập chuẩn `threading`, tự động phân tích gói tin `TELEM` tần số cao và cung cấp hàm gọi điều khiển đồng bộ/bất đồng bộ hoàn chỉnh.

```python
#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MecanumUartClient: Driver giao tiếp UART chuẩn công nghiệp với ESP32
Tương thích hoàn toàn với robot_wheel_calibration.ino
"""

import time
import threading
import serial
import serial.tools.list_ports

class MecanumUartClient:
    def __init__(self, port="COM3", baudrate=115200, timeout=1.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None
        self.is_running = False
        self.thread = None

        # Telemetry State (Updated @ 20Hz)
        self.ticks = [0, 0, 0, 0] # FL, FR, RL, RR
        self.heading = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.mode = 0
        self.ref_yaw = 0.0

        # Event Synchronizer
        self.last_event = None
        self.event_cond = threading.Condition()

    def connect(self):
        self.ser = serial.Serial(self.port, self.baudrate, timeout=self.timeout)
        self.is_running = True
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()
        time.sleep(0.5)
        self.send_command("PING")
        self.send_command("INFO")
        print(f"[+] Đã kết nối ESP32 tại cổng {self.port} (115200 bps)")

    def disconnect(self):
        self.send_command("STOP")
        self.is_running = False
        if self.ser and self.ser.is_open:
            self.ser.close()
        print("[*] Đã ngắt kết nối ESP32")

    def send_command(self, cmd_str: str):
        if self.ser and self.ser.is_open:
            line = (cmd_str.strip() + "\n").encode('utf-8')
            self.ser.write(line)

    def _read_loop(self):
        while self.is_running and self.ser and self.ser.is_open:
            try:
                line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                if not line:
                    continue

                # Phân tích Telemetry 20Hz
                if line.startswith("TELEM,"):
                    p = line.split(',')
                    if len(p) >= 9:
                        self.ticks[0] = int(p[1]) # FL
                        self.ticks[1] = int(p[2]) # FR
                        self.ticks[2] = int(p[3]) # RL
                        self.ticks[3] = int(p[4]) # RR
                        self.heading  = float(p[5])
                        self.roll     = float(p[6])
                        self.pitch    = float(p[7])
                        self.mode     = int(p[8])

                # Phân tích Sự kiện hoàn tất chuyển động
                elif line.startswith("EVT,"):
                    evt = line.split(',')[1]
                    with self.event_cond:
                        self.last_event = evt
                        self.event_cond.notify_all()
                    print(f"[*] Sự kiện ESP32: {evt}")

                # Phân tích Phản hồi lệnh
                elif line.startswith("ACK,") or line.startswith("INFO,"):
                    print(f"[<] {line}")

            except Exception as e:
                print(f"[!] Lỗi đọc Serial: {e}")
                break

    def wait_for_event(self, target_event: str, timeout_sec: float = 10.0) -> bool:
        """Chờ ESP32 thực hiện xong bài test chuyển động (Block có Timeout)"""
        with self.event_cond:
            start_t = time.time()
            while time.time() - start_t < timeout_sec:
                if self.last_event == target_event:
                    self.last_event = None
                    return True
                self.event_cond.wait(timeout=0.2)
        return False

    # --- API ĐIỀU KHIỂN ROBOT CAO CẤP DÀNH CHO AGENT ---

    def emergency_stop(self):
        """Dừng khẩn cấp toàn bộ xe"""
        self.send_command("STOP")

    def zero_encoders(self):
        """Đặt lại bộ đếm xung về 0"""
        self.send_command("ZERO")

    def set_reference_yaw(self, yaw_deg: float):
        """Chốt góc này làm mốc trục tiến +Y (0.00 deg)"""
        self.ref_yaw = yaw_deg
        self.send_command(f"SET_REF_YAW,{yaw_deg:.2f}")

    def set_heading_lock(self, enable: bool):
        """Bật / Tắt bộ điều khiển PID bám thẳng theo la bàn IMU"""
        self.send_command(f"SET_LOCK,{1 if enable else 0}")

    def drive_distance(self, meters: float, speed_pct: int = 35, timeout: float = 15.0) -> bool:
        """Chạy thẳng khoảng cách mét và chờ xe dừng hẳn"""
        print(f"[*] Bắt đầu chạy khoảng cách {meters:.2f}m ở tốc độ {speed_pct}%...")
        self.send_command(f"RUN_DIST,dist={meters:.2f},speed={speed_pct}")
        return self.wait_for_event("RUN_DIST_DONE", timeout_sec=timeout)

    def rotate_relative(self, deg: float, speed_pct: int = 35, timeout: float = 12.0) -> bool:
        """Xoay tương đối góc deg theo phản hồi BNO055"""
        print(f"[*] Bắt đầu xoay góc {deg:+.1f}°...")
        self.send_command(f"ROTATE,deg={deg:.1f},speed={speed_pct}")
        return self.wait_for_event("ROTATE_DONE", timeout_sec=timeout)

# --- VÍ DỤ SỬ DỤNG DÀNH CHO AGENT ---
if __name__ == "__main__":
    robot = MecanumUartClient(port="COM3")
    try:
        robot.connect()
        time.sleep(1)

        # 1. Đặt mốc trục tiến +Y hiện tại và bật khóa hướng
        current_heading = robot.heading
        print(f"[*] La bàn hiện tại: {current_heading:.2f}° -> Chốt làm trục +Y")
        robot.set_reference_yaw(current_heading)
        robot.set_heading_lock(True)

        # 2. Xóa encoder về 0
        robot.zero_encoders()
        time.sleep(0.5)

        # 3. Chạy thẳng 1 mét
        success = robot.drive_distance(1.0, speed_pct=35)
        if success:
            print(f"[+] Chạy 1m thành công! Xung đọc được: {robot.ticks}")
        else:
            print("[!] Timeout hoặc lỗi chạy 1m")

        # 4. Xoay phải 90 độ
        robot.rotate_relative(+90.0, speed_pct=35)
        time.sleep(1)

    finally:
        robot.disconnect()
```

---

## 8. TÓM TẮT DÀNH CHO AI AGENT KHI PHÂN TÍCH HỆ THỐNG

1. **Khi nhận bài toán "Xe bị lệch khi chạy thẳng"**:
   - Kiểm tra xem lệnh `SET_LOCK,1` đã được gửi chưa.
   - Kiểm tra xem 22 byte offset BNO055 đã nạp vào NVS chưa (`EVT,BNO_NVS_CALIB_RESTORED`).
   - Kiểm tra mảng `wheelTrim` (`SET_TRIM,fl=...,fr=...,rl=...,rr=...`).
2. **Khi nhận bài toán "Chuyển sang vị trí/phòng mới"**:
   - Chỉ cần gửi `SET_REF_YAW,<Goc_Moi>` hoặc cho xe nhìn hướng mới rồi gửi `SET_REF_YAW,<robot.heading>`.
   - Không cần nạp lại code ESP32 hay sửa URDF.
3. **Khi nhận bài toán "Chuyển sang nền sàn trơn hơn / cứng hơn"**:
   - Cho xe chạy `RUN_DIST,dist=1.0,speed=35`.
   - Lấy số xung trung bình 4 bánh chia cho 1.0 m để ra `counts_per_meter` mới.
   - Gửi `SET_SCALE,<new_counts_per_meter>`.

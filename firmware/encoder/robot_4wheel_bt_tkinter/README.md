# ROBOT 4-WHEEL Bluetooth + Tkinter Test

Bộ này dùng để kiểm tra robot trực tiếp qua Bluetooth Classic SPP, bỏ Web UI/Wi-Fi khỏi vòng test.

## 1. Firmware ESP32

Mở:

`robot_4wheel_bt.ino`

Board hiện tại phải là ESP32 classic có Bluetooth Classic, ví dụ ESP32-WROOM/ESP32 DevKit 38-pin.

Bluetooth name:

`ROBOT-4WHEEL-BT`

### Motor pin map đã test thực tế

| Wheel | IN1 | IN2 | INV |
|---|---:|---:|---|
| FL | 25 | 26 | true |
| FR | 32 | 33 | false |
| RL | 18 | 19 | false |
| RR | 16 | 17 | true |

### Encoder pin map

| Wheel | A | B |
|---|---:|---:|
| FL | 34 | 35 |
| FR | VP / GPIO36 | VN / GPIO39 |
| RL | 13 | 14 |
| RR | 23 | 27 |

Màu dây nối dài encoder:

- Đỏ = 3.3V
- Xanh lá = GND
- Vàng = Encoder A
- Cam = Encoder B

Motor:

- Xanh biển = Motor M1
- Nâu đất = Motor M2

## 2. Pair Bluetooth trên Windows

1. Upload firmware vào ESP32.
2. Windows Settings -> Bluetooth & devices.
3. Add device -> Bluetooth.
4. Chọn `ROBOT-4WHEEL-BT`.
5. Pair.
6. Mở Device Manager -> Ports (COM & LPT).
7. Tìm COM port Bluetooth Serial tương ứng.

Windows đôi khi tạo 2 COM Bluetooth. Nếu một COM không mở được hoặc không nhận telemetry, thử COM còn lại. Vì tất nhiên một COM là chưa đủ để con người được yên.

## 3. Chạy GUI

Cài Python 3.

Trong thư mục project:

```bash
pip install -r requirements.txt
python robot_controller.py
```

Chọn COM port -> Connect.

## 4. Test nên làm theo thứ tự

### Test A - kê bánh khỏi mặt đất

- Speed 30%
- giữ nút Tiến
- nhả nút
- robot phải dừng ngay
- thử Lùi / Trái / Phải / CW / CCW

### Test B - encoder

Nhìn Count và RPM.

Khi chạy, count phải thay đổi ở đúng bánh.

### Test C - đi theo khoảng cách

Nhập:

`200 mm`

và chạy Tiến.

Nếu robot dừng quá sớm/quá trễ thì hiệu chuẩn `COUNTS_PER_REV` hoặc đường kính bánh hiệu dụng.

### Test D - quay góc

Trước khi tin lệnh 45°/90°, đo thật:

- WHEELBASE_MM = khoảng cách tâm bánh trước đến tâm bánh sau
- TRACK_WIDTH_MM = khoảng cách tâm bánh trái đến tâm bánh phải

Sửa 2 giá trị trong firmware.

## 5. Lưu ý tốc độ

Firmware dùng software PWM 500 Hz, active-low/open-drain theo hành vi XY-160D đã xác nhận trên xe.

Mặc định speed = 60%.

Nếu 30-40% bánh chưa thắng được ma sát tĩnh, tăng lên 50-60%.

## 6. CPR lý thuyết

Encoder:

11 pulse / kênh / vòng motor

Gearbox:

30:1

Quadrature x4:

11 x 30 x 4 = 1320 count / vòng bánh

Bánh 80 mm:

chu vi = pi x 80 = 251.327 mm

counts/mm:

1320 / 251.327 = 5.252 count/mm

1 m:

~5252 count

Đây là giá trị lý thuyết. Phải đo lại bằng 1 vòng bánh thật trước khi dùng cho odometry chuẩn.

## 7. Protocol

Firmware nhận:

```text
SPD,60
MAN,FWD
MAN,BACK
MAN,LEFT
MAN,RIGHT
MAN,CW
MAN,CCW
MAN,STOP

MOVE,FWD,1000
MOVE,BACK,1000
MOVE,LEFT,1000
MOVE,RIGHT,1000

TURN,CW,45
TURN,CCW,45

STOP
ZERO
STATUS
```

Telemetry:

```text
TEL,flCount,frCount,rlCount,rrCount,flRPM,frRPM,rlRPM,rrRPM,speed,motionState
```

## 8. Nếu compile lỗi BluetoothSerial

Nếu Arduino báo BluetoothSerial không hỗ trợ chip hiện tại thì board không phải ESP32 classic hoặc đang chọn sai board.

ESP32-C3/S3 không hỗ trợ Bluetooth Classic SPP như ESP32 gốc.

<!--
Provenance: this is `Encoder YES/README.md` from the private working tree
(the private `4Banh-MECANUM` working tree; absolute path redacted), imported on branch `release/agv-source`
at commit e8d6995. Edited only to (a) add this header and (b) drop rows for
internal `docs/superpowers/` planning notes and the unverified
`robot_4wheel_bt_tkinter.rar` archive, which are not part of this release.
Folder links below refer to the subdirectories of `firmware/encoder/`.
The CSV calibration records and `__pycache__` directories of the source tree
were also excluded; this note is kept because it records pin maps, wiring
assumptions and known gaps.
-->

# Robot 4 bánh Mecanum có encoder — Tổng quan dự án

> Báo cáo dựa trên việc đọc mã nguồn, tài liệu và dữ liệu trong thư mục `Encoder YES`. Đây là mô tả triển khai hiện có, không phải chứng nhận chương trình hoạt động đúng hoặc an toàn trên phần cứng.

## 1. Dự án làm gì?

Đây là bộ firmware ESP32 và ứng dụng Python/Tkinter để điều khiển thử nghiệm, chẩn đoán và hiệu chuẩn một robot 4 bánh Mecanum có encoder.

Mục tiêu xuyên suốt:

**Điều khiển đúng motor → đọc encoder đáng tin cậy → xác nhận danh tính/chiều từng bánh → đo count/vòng và quãng đường thực → chuẩn bị thông số cho điều khiển vận tốc và odometry.**

Dự án chứa nhiều biến thể độc lập. Không phải tất cả chương trình chạy cùng lúc trên một ESP32: cần chọn một sketch và GUI có giao thức tương ứng.

### Đã có trong mã

- Điều khiển motor thủ công và thử từng bánh ở các nhánh tương ứng.
- Đọc encoder quadrature, hiển thị count; một số nhánh tính RPM.
- Chạy theo khoảng cách/góc quy đổi thành count mục tiêu ở bản Bluetooth và UART calibration cũ.
- Giao tiếp UART/TCP có CRC, ACK, sequence và watchdog ở các nhánh mới.
- Ghi dữ liệu CSV và tính hiệu chuẩn offline.
- Chương trình thử BNO055, INA219 và quét I²C riêng biệt.

### Chưa có hệ thống hoàn chỉnh

- Chưa có PID tốc độ bốn bánh đầy đủ.
- Chưa có điều khiển vận tốc thực sự theo `vx`, `vy`, `wz`.
- Chưa có odometry tích phân vị trí `x`, `y`, `theta`.
- Chưa tích hợp IMU fusion.
- Chưa có ROS 2 node, `/odom`, TF, Nav2 hoặc tự hành.

## 2. Kiến trúc tổng thể

```text
Laptop / PC
│
├── GUI Bluetooth ── Bluetooth Classic SPP ──┐
├── GUI UART ─────── USB Serial ────────────┤
└── GUI TCP server ─ Wi-Fi / TCP ───────────┤
                                           ▼
                                         ESP32
                                           ├── Driver → 4 motor
                                           └── 4 encoder A/B
                                                    │
                                                    ▼
                                             Telemetry về PC
                                                    │
                                                    ▼
                                              CSV dữ liệu thô
                                                    │
                                                    ▼
                                         Calculator hiệu chuẩn
                                                    │
                                                    ▼
                                         JSON thông số / scale
```

Ở nhánh TCP, laptop là **TCP server**, ESP32 là **TCP client**. Cổng mặc định là `5000`.

## 3. Bản đồ thư mục

| Thư mục / tệp | Vai trò |
|---|---|
| [`robot_4wheel_bt_tkinter/`](robot_4wheel_bt_tkinter/) | Firmware Bluetooth Classic SPP và GUI: chạy tay, chạy theo mm, quay theo độ, xem count/RPM. |
| [`robot_uart_calibration/`](robot_uart_calibration/) | Hiệu chỉnh UART: chiều motor, dấu encoder, vector bánh, CPR, hình học; lưu cấu hình vào NVS. |
| [`robot_4wheel_uart_debug/`](robot_4wheel_uart_debug/) | Chẩn đoán motor và encoder: thử từng bánh/vector, xem trực tiếp mức GPIO A/B và count. |
| [`robot_4wheel_uart_transport/`](robot_4wheel_uart_transport/) | Thử giao tiếp UART có CRC, ACK, sequence và watchdog; nền tảng cho driver tương lai. |
| [`robot_4wheel_calibration_tcp/`](robot_4wheel_calibration_tcp/) | Điều khiển thử qua TCP/UART, ghi CSV, tính hiệu chuẩn offline. |
| [`bno055_test/`](bno055_test/) | Hai sketch thử BNO055 qua I²C hoặc UART. |
| [`i2c_scan/`](i2c_scan/) | Quét địa chỉ thiết bị I²C. |
| [`INA219-0x40/`](INA219-0x40/) | Thử đo điện áp, dòng và công suất bằng INA219. |

Tài liệu phản ánh hướng phát triển từ điều khiển Bluetooth, hiệu chỉnh UART, chẩn đoán encoder/vector, thử giao tiếp CRC, tới thu dữ liệu TCP và tách GUI điều khiển khỏi calculator. Đây là diễn tiến suy ra từ tài liệu, không phải lịch sử Git đã xác minh.

## 4. Phần cứng và quy ước

### Board chính

Các firmware robot nhắm tới **ESP32 classic/WROOM-32**. Bản Bluetooth yêu cầu **Bluetooth Classic SPP**, không phải BLE. Không chọn ESP32-C3/S3 cho bản SPP chỉ vì các board này cũng mang tên ESP32.

### Chân motor và encoder theo tên hằng trong mã gốc

| Tên bánh trong mã gốc | Motor IN1 / IN2 | Encoder A / B | Đảo chiều motor |
|---|---|---|---|
| FL — trước trái | GPIO25 / GPIO26 | GPIO34 / GPIO35 | Có |
| FR — trước phải | GPIO32 / GPIO33 | GPIO36 / GPIO39 | Không |
| RL — sau trái | GPIO18 / GPIO19 | GPIO13 / GPIO14 | Không |
| RR — sau phải | GPIO16 / GPIO17 | GPIO23 / GPIO27 | Có |

**Bảng này mô tả tên trong source, không xác nhận vị trí bánh thực tế.** Các bản mới có hoán đổi nhãn RR/RL; cần đọc mục rủi ro trước khi dùng bảng để ghép dữ liệu.

Nguồn: `robot_4wheel_calibration_tcp/robot_4wheel_calibration_tcp.ino:27–43`.

### Driver motor và PWM

- Output open-drain, active LOW; HIGH được dùng để nhả output.
- PWM phần mềm khoảng 500 Hz; bản UART calibration cũ dùng 400 Hz.
- Tốc độ phần trăm là **duty PWM**, không phải vận tốc RPM hoặc m/s đã được điều khiển chính xác.
- STOP chủ yếu nhả output; không đồng nghĩa phanh cơ khí hoặc dừng tức thì.
- Bản UART calibration cũ có BRAKE thử nghiệm, mặc định tắt; không bật khi chưa xác minh driver.

### Encoder và thông số danh nghĩa

Thông số lý thuyết được ghi trong dự án:

```text
11 pulse/kênh/vòng motor × hộp số 30 × quadrature x4
= 1320 count/vòng bánh

Đường kính bánh = 80 mm
Chu vi ≈ 251,327 mm
≈ 5,252 count/mm
≈ 5252 count cho 1 m đường đi của bánh
```

Đây không phải bảo đảm thân robot đi đúng 1 m. Mecanum có trượt, đặc biệt khi đi ngang; cần đo thực nghiệm.

GPIO34/35/36/39 không có pull-up nội. Encoder cần mức điện áp phù hợp ESP32, chung GND và mạch bias/pull-up thích hợp; tài liệu đề cập pull-up ngoài 4,7–10 kΩ lên 3,3 V khi cần.

Nguồn công thức: `robot_4wheel_bt_tkinter/robot_4wheel_bt_tkinter/CALCULATION.md:3–31`.

## 5. Các biến thể firmware và GUI

### 5.1. Bluetooth — chạy tay, theo khoảng cách và góc

Tệp chính:

- `robot_4wheel_bt_tkinter/robot_4wheel_bt_tkinter/robot_4wheel_bt/robot_4wheel_bt.ino`
- `robot_4wheel_bt_tkinter/robot_4wheel_bt_tkinter/robot_controller.py`

Tên Bluetooth: `ROBOT-4WHEEL-BT`. GUI dùng COM Bluetooth qua pyserial.

Ví dụ lệnh của riêng nhánh này:

```text
SPD,60
MAN,FWD
MOVE,FWD,1000
TURN,CW,45
STOP
ZERO
STATUS
```

Khi chạy mục tiêu, firmware lưu count xuất phát, đổi khoảng cách/góc thành count, giảm duty từ 70% hành trình, điều chỉnh theo sai lệch tiến độ giữa bánh và dừng từng bánh khi đủ count. Có timeout 20 giây cho chuyển động mục tiêu.

Đây là phản hồi vị trí bánh đơn giản, chưa phải PID tốc độ hoặc odometry thân xe. Không thấy deadman firmware tương đương cho chạy tay khi mất Bluetooth.

Nguồn: firmware Bluetooth `:326–469`, `:524–602`.

### 5.2. UART calibration cũ — hiệu chỉnh nhiều tham số

Tệp chính trong `robot_uart_calibration/robot_uart_calibration/`:

- `robot_uart_calibration.ino`
- `robot_uart_gui.py`

UART0 qua USB ở **230400 baud**. Có:

- `INV`: chỉnh chiều motor.
- `EINV`: chỉnh dấu encoder dùng khi tính RPM.
- `PAT`: chỉnh vector từng chuyển động.
- `SET`: CPR, đường kính, wheelbase, track, hệ số ngang/quay.
- `WHEEL`: thử riêng từng motor bằng chỉ số.
- `MAN`, `GO`: chạy tay hoặc theo mục tiêu.
- `SAVE`: lưu cấu hình vào NVS bằng Preferences.
- `DEFAULT`: khôi phục mặc định trong RAM; không tự đồng nghĩa ghi lại NVS.
- ARCL/ARCR chạy cung bằng duty hai bên khác nhau ở chế độ manual.

Có deadman khoảng **350 ms cho chạy tay**. Chạy mục tiêu có timeout riêng, giảm tốc theo quãng đường còn lại, giới hạn tốc độ thay đổi duty và dừng sớm một lượng count bù trôi. Logic mục tiêu vẫn dùng trị tuyệt đối count, không tự chứng minh dấu encoder đúng.

Nguồn: `robot_uart_calibration.ino:90–180`, `:182–239`.

### 5.3. UART debug — tìm nguyên nhân motor/encoder

Tệp chính:

- `robot_4wheel_uart_debug/robot_4wheel_uart_debug.ino`
- `robot_4wheel_uart_debug/robot_uart_debug_gui.py`

UART **230400 baud**, giao thức dòng văn bản không CRC, telemetry khoảng **4 Hz**.

Mục tiêu: xác nhận motor nào quay khi chọn một nhãn, chiều quay, mức A/B encoder và count. `RAW` giúp phân biệt tín hiệu điện không đổi với lỗi giải mã. `SELFTEST` kiểm tra/in vector phần mềm, không chứng minh phần cứng hoạt động.

**Không có watchdog firmware trong nhánh này.** GUI cố gửi STOP khi ngắt, nhưng mất kết nối đột ngột không bảo đảm STOP tới ESP32.

### 5.4. UART transport — thử giao tiếp đáng tin cậy

Tệp chính:

- `robot_4wheel_uart_transport/robot_4wheel_uart_transport.ino`
- `robot_4wheel_uart_transport/uart_transport_gui.py`

UART **115200 baud**, frame CRC-8/MAXIM, ACK/PONG, sequence, ARM/DISARM, watchdog **300 ms**, telemetry khoảng **10 Hz**. Cho thử một bánh sau ARM.

**Lệnh VEL chỉ được kiểm tra và ACK; không điều khiển motor theo vx/vy/wz.** Tiêu đề ROS 2 trong tài liệu thể hiện định hướng tương lai, không phải node ROS 2 đã triển khai.

Nguồn: `robot_4wheel_uart_transport.ino:85–104`.

### 5.5. TCP calibration — ghi dữ liệu và tính hiệu chuẩn

Firmware: `robot_4wheel_calibration_tcp/robot_4wheel_calibration_tcp.ino`.

- ESP32 kết nối Wi-Fi ở chế độ STA và làm TCP client.
- Laptop làm TCP server, mặc định cổng 5000.
- UART 115200 dùng cùng định dạng frame.
- Firmware phục vụ thử motor và telemetry, chưa có PID/odometry.
- Lệnh MAN chạy vector bốn bánh; VEL vẫn chỉ ACK.

Ba GUI trong thư mục có vai trò khác nhau:

| Tệp | Vai trò |
|---|---|
| `mecanum_control_gui.py` | Điều khiển giữ nút và ghi một lượt CSV. |
| `mecanum_calculator_gui.py` | Tính hiệu chuẩn offline, không kết nối robot. |
| `mecanum_calibration_gui.py` | GUI gộp cũ, giữ để đối chiếu; không dùng scale/C++ export cũ. |

#### Control & CSV

GUI mới yêu cầu xác nhận an toàn, đợi ACK ARM đúng sequence, cho chạy khi giữ nút, STOP khi nhả/rời nút hoặc mất focus. Có heartbeat khoảng 100 ms khi armed và gửi lại hướng khi giữ. STOP hủy trạng thái giữ; phải có thao tác nhấn mới để chạy tiếp.

CSV mỗi lượt có schema:

```csv
mode,surface,esp_timestamp,FL,FR,RR,RL
```

Đây là count và thời gian ESP32, không phải quãng đường robot theo mm.

#### Calculator offline

Nhận count sau số vòng đã đánh dấu, dấu encoder tiến/lùi, kích thước cơ khí, CSV và khoảng cách/góc đo thực tế. Các bước chính:

```text
CPR = |delta count| / số vòng
mm/count = π × đường kính / CPR
Quãng đường bánh = delta count × dấu encoder × mm/count
Scale = chuyển động đo thực / chuyển động danh nghĩa
```

Code có phép chuyển quãng đường bốn bánh sang tiến/ngang/yaw theo mô hình Mecanum; đây là tính toán lượt đo, chưa tích phân pose theo thời gian.

Calculator hiện hỗ trợ fit ba hướng dương: `forward`, `strafe_right`, `yaw_ccw`. Không tự xử lý đầy đủ lượt `back` chỉ vì CSV chứa tên mode đó. Góc đo cho calculator tính bằng **radian**.

#### GUI gộp cũ

Phép tính scale của GUI cũ truyền count trực tiếp vào hàm kỳ vọng quãng đường bánh theo mm, thiếu chuyển đổi CPR/sign/đường kính. **Không dùng file C++ scale xuất từ GUI cũ cho odometry.** README riêng của nhánh cũng cảnh báo điều này.

Nguồn: `mecanum_calibration_gui.py:285–292`, `calibration_core.py:100–118`, `README.md:16` trong thư mục TCP.

## 6. Giao thức framed mới

UART transport và TCP calibration dùng:

```text
@TYPE,key=value,key=value*HH\n
```

- `HH`: CRC-8/MAXIM, tính từ `@` tới trước `*`.
- `seq`: ghép lệnh với phản hồi ACK/PONG.
- Các lệnh: ARM, DISARM, STOP, PING, SPEED, WHEEL, ZERO, STATUS, RAW, SELFTEST.
- Nhánh TCP thêm MAN.
- Frame lỗi dẫn tới reject/stop; không có lệnh hợp lệ trong 300 ms khi armed thì watchdog stop/disarm.
- STOP trong các nhánh này đồng thời disarm.

Không gửi lệnh văn bản của bản Bluetooth/debug sang firmware framed và kỳ vọng tương thích.

**CRC phát hiện lỗi dữ liệu, không xác thực người điều khiển.** Mã TCP không có đăng nhập/TLS; chỉ dùng trong mạng thử nghiệm tin cậy. Bản công khai chỉ có giá trị mẫu cho Wi-Fi và máy nhận thử nghiệm; điền cấu hình thật trong bản build riêng, không commit.

## 7. Dữ liệu CSV hiện có

Đã đọc **14 tệp CSV, tổng 67.304 dòng dữ liệu**. Tổng này có dữ liệu lặp giữa tệp, không phải số mẫu độc lập.

### Log cộng dồn

So sánh toàn bộ dòng cho thấy:

```text
2.csv → 3.csv → 4.csv → 4-2.csv → 5.csv
6.csv → 7.csv → 8.csv → 9.csv → 10.csv
```

Trong mỗi chuỗi, tệp trước là phần đầu giống hệt của tệp sau. Không coi chúng là các lượt thử độc lập để tính trung bình. Điều này phù hợp với GUI cũ xuất toàn bộ `self.samples` thay vì riêng một lượt.

`1.csv` chỉ có header, không có dòng dữ liệu.

### Reset count giữa log

Một số log có chuyển đột ngột từ count lớn về 0 ở cả bốn bánh khi timestamp vẫn tăng. Đây là dấu hiệu phù hợp ZERO/reset, nhưng không có log lệnh kèm theo để khẳng định nguyên nhân.

Ví dụ `Di thang 1m.csv`, dòng 2395:

```text
Trước: FL=11191, FR=-10169, RR=-10408, RL=10552
Sau:   FL=0,     FR=0,      RR=0,      RL=0
```

Vì vậy, lấy đầu–cuối toàn tệp không thể hiện tổng hành trình trong log và có thể làm sai hiệu chuẩn.

### Ba tệp có tên quãng đường

| Tệp | Số mẫu | Chênh count đầu–cuối: FL, FR, RR, RL |
|---|---:|---|
| `Di thang 1m.csv` | 2.576 | `5086, -4713, -4840, 4993` |
| `LUI 1m.csv` | 105 | `-5360, 5466, 5455, -5374` |
| `lui 1m lan 2.csv` | 2.828 | `-5668, 5722, 5707, -5648` |

Dấu phù hợp quy ước được tài liệu ghi lại: tiến `FL+, FR-, RR-, RL+`, lùi ngược lại. Độ lớn giữa lượt khác nhau và lượt tiến có reset giữa log; **chưa đủ cơ sở chốt scale cuối cùng**.

CSV có count thay đổi ở cả bốn kênh, nhưng không chứng minh mapping vật lý hoặc firmware hiện đang nạp trên xe.

## 8. Các chương trình cảm biến độc lập

### BNO055

`bno055_test/` có hai sketch: I²C GPIO21/22 hoặc UART GPIO16/17. Chúng kiểm tra chip ID, bật NDOF, đọc heading/roll/pitch và trạng thái calibration.

Chưa thấy tích hợp BNO055 vào firmware điều khiển robot. **UART GPIO16/17 xung đột chân motor nếu ghép nguyên trạng.**

### INA219

`INA219-0x40/INA219-0x40.ino` dùng I²C GPIO4/5, đọc điện áp bus/shunt, dòng, công suất và điện áp tải suy ra. Đây là sketch thử riêng, chưa tích hợp giám sát nguồn vào robot.

### I²C scanner

`i2c_scan/i2c_scan.ino` quét địa chỉ trên GPIO21/22. Chuỗi in ra có chữ ESP32-C3, nhưng không nên dùng dòng tên này làm bằng chứng chọn board/chân phù hợp.

## 9. Các vấn đề cần làm rõ trước khi phát triển tiếp

### 9.1. Mapping RR/RL lệch giữa lệnh và telemetry

Trong firmware TCP và UART transport:

```cpp
enum WheelIndex { FL, FR, RL, RR, WHEEL_COUNT };
wheelNames = {"FL", "FR", "RR", "RL"};
```

Lệnh `WHEEL,name=RR` chọn slot 2, tức motor mang tên RL trong enum. Telemetry lại xuất `rr=encoderCounts[RR]` ở slot 3 và `rl=encoderCounts[RL]` ở slot 2.

**Nhãn chọn motor và nhãn encoder trả về không cùng mapping.** Đây là sự không nhất quán trực tiếp trong source; vị trí bánh vật lý vẫn phải đo trên xe. Nhánh debug xuất count theo mảng nhãn nên không nên đánh đồng mọi nhánh có cùng cách xuất telemetry.

Nguồn TCP: `robot_4wheel_calibration_tcp.ino:35–43`, `:73–75`, `:84`.

### 9.2. UART fallback TCP chưa độc lập cho motor

Cuối loop firmware TCP có:

```cpp
if (!tcp.connected() && armed) {
    stopAll();
}
```

Nếu chỉ có UART mà không có TCP, ARM sẽ bị stop/disarm. UART có thể phục vụ chẩn đoán, nhưng không nên hiểu rằng điều khiển motor qua UART fallback đã độc lập hoàn toàn.

Nguồn: `robot_4wheel_calibration_tcp.ino:98`.

### 9.3. Watchdog/PWM phụ thuộc vòng lặp

PWM phần mềm, TCP và watchdog dùng chung luồng. Connect/write có thể ảnh hưởng thời gian phục vụ. Khai báo watchdog 300 ms không chứng minh phần cứng luôn dừng trong đúng 300 ms ở mọi tình huống mạng. Cần kiểm tra timing và có cắt nguồn motor vật lý.

### 9.4. Dấu encoder khác giữa phiên bản

Bảng quadrature của UART calibration cũ ngược dấu so với debug/transport/TCP. Không sao chép dấu encoder giữa firmware mà không xác minh lại.

### 9.5. Tài liệu/cấu hình còn lệch nhau

- Các cấu hình `.vscode/c_cpp_properties.json` đang trỏ Arduino Uno/AVR, trong khi firmware robot nhắm ESP32. Đây là cấu hình IntelliSense, không xác nhận board build thực tế.
- GUI UART cũ có câu hướng dẫn kê bánh mâu thuẫn README; ưu tiên đánh giá an toàn phần cứng, không tin mù quáng câu cảnh báo UI.
- Kích thước mặc định không thống nhất. Tài liệu TCP ghi số đã đo 80 mm đường kính, 160 mm wheelbase, 190 mm track; các bản cũ có mặc định khác.
- SELFTEST PASS ở transport/TCP không xác minh motor, encoder hoặc độ chính xác cơ học.
- Debug và Bluetooth manual thiếu cơ chế deadman firmware tương đương nhánh mới.

## 10. Điểm bắt đầu theo quy trình hiện có

README của nhánh TCP khuyên dùng bộ:

1. `robot_4wheel_calibration_tcp.ino` — endpoint thử motor/encoder.
2. `mecanum_control_gui.py` — điều khiển giữ nút và ghi từng lượt.
3. `mecanum_calculator_gui.py` — tính offline.

Đây không phải xác nhận bộ này đã sẵn sàng vận hành an toàn; cần giải quyết/kiểm chứng các điểm ở mục 9 trước.

### Chạy GUI trên PC

Yêu cầu Python 3 có Tkinter. Cài pyserial nếu dùng COM/UART/Bluetooth:

```powershell
py -m pip install pyserial
```

Mở PowerShell trong `robot_4wheel_calibration_tcp/`, chạy từng ứng dụng khi cần:

```powershell
py mecanum_control_gui.py
```

```powershell
py mecanum_calculator_gui.py
```

Để dùng TCP, cấu hình Wi-Fi, IP laptop và cổng trong firmware. `0.0.0.0` là địa chỉ bind listener của GUI, **không phải IP đích đặt cho ESP32**. Không mở Serial Monitor cùng lúc GUI chiếm COM.

### Thứ tự kiểm chứng đề xuất

1. Tắt nguồn motor, kiểm tra telemetry và encoder bằng quay tay.
2. Xác định chính xác từng motor/encoder với vị trí vật lý, đặc biệt RR/RL.
3. Kê bánh, chuẩn bị cắt nguồn motor độc lập, thử từng bánh ở duty thấp.
4. Kiểm tra STOP, nhả nút, mất focus, mất UART/TCP và watchdog thực tế.
5. Đo CPR/sign từng bánh bằng số vòng đã đánh dấu, cả tiến và lùi.
6. Ghi **một CSV cho một lượt**, ZERO trước lượt và không ZERO giữa lúc ghi.
7. Đo khoảng cách/góc thực, lặp lại và kiểm tra sai lệch trước khi chấp nhận scale.
8. Chỉ sau đó mới xây dựng điều khiển vận tốc/odometry hoặc ROS 2.

## 11. Test và giới hạn xác minh

Dự án có:

- Unit test CRC/frame và công thức calibration.
- Test trạng thái giữ nút/STOP/capture CSV.
- Test socket/Tk và tương tác ACK ARM.
- PowerShell contract test kiểm tra cấu trúc source.
- Static check cho sketch BNO055.

Các test source/protocol không thay thế đo GPIO, kiểm tra encoder tốc độ thật, mất kết nối ngoài xe hoặc đo sai số cơ học.

Trong lượt phân tích làm cơ sở cho README:

- Đã kiểm kê 65 tệp ngoài venv và pycache.
- Đã đọc mã nguồn/tài liệu các nhánh và 67.304 dòng CSV.
- Đã kiểm tra cả 16 tệp Python phân tích cú pháp được.
- **Chưa chạy bộ test, chưa biên dịch Arduino, chưa nạp firmware hoặc kiểm tra motor.**
- Không đọc nội bộ thư viện trong venv hoặc bytecode pycache.
- REA đã thử mở `robot_4wheel_bt_tkinter.rar` nhưng trả `unsupported binary format`. Các kết luận về source đến từ đọc mã trực tiếp, không phải dịch ngược bằng REA; nội dung RAR còn chưa xác minh.

## 12. Kết luận

Dự án đang hoàn thiện nền tảng **motor – encoder – giao tiếp – dữ liệu hiệu chuẩn**, trước giai đoạn điều khiển vận tốc và odometry.

Ba ưu tiên trước khi thêm chức năng mới:

1. **Thống nhất mapping motor/encoder và nhãn RR/RL.**
2. **Thu từng lượt CSV sạch, không trộn log cộng dồn hoặc reset count giữa lượt.**
3. **Xác minh dừng ngoài phần cứng khi mất kết nối và có cắt nguồn motor độc lập.**

Không dùng scale xuất từ GUI gộp cũ hoặc mặc định hình học như dữ liệu đã hiệu chuẩn.

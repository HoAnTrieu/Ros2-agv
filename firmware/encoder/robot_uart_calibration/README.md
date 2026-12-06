# ROBOT DI DONG - UART CALIBRATION v1

## Mục đích

Đây là **bản TEST LOGIC**: không dùng Bluetooth, không dùng Wi-Fi. ESP32 giao tiếp PC qua cổng **USB (UART0)**, baud **230400**. Không cần thay dây điều khiển đã đấu. Chỉ một phần mềm được chiếm COM tại một thời điểm.

**Chưa có phép màu nào biến encoder thành khả năng thắng quán tính tuyệt đối.** Bộ điều khiển này có giảm tốc theo quãng đường còn lại, tuy nhiên **chưa có PID tốc độ được hiệu chuẩn, chưa có IMU/odometry thực nghiệm, không đảm bảo đi đúng 1m/góc 45 độ**. Trượt ngang mecanum phụ thuộc sàn và tải, phải thực nghiệm.

## Cài chạy

1. Đặt 3 file `robot_uart_calibration.ino`, `robot_uart_gui.py`, `requirements.txt` cùng thư mục; để Arduino IDE nhận sketch, thư mục phải có tên `robot_uart_calibration`.
2. Mở `.ino` bằng Arduino IDE, board loại **ESP32 Dev Module (ESP32 thường/WROOM-32)**, Arduino-ESP32 3.3.12. Upload qua USB.
3. Đóng **Serial Monitor** Arduino IDE trước khi chạy GUI.
4. Trên Windows PowerShell ở thư mục project:

   ```powershell
   py -m pip install -r requirements.txt
   py robot_uart_gui.py
   ```
5. Chọn COM của dây USB ESP32 rồi Connect. Cùng USB này vừa cấp nguồn logic vừa truyền UART0. Driver cấp nguồn motor 12V riêng như trước, chung GND.

## 1. Wiring giữ nguyên (theo mã bạn test chạy đúng)

| Bánh | XY-160D điều khiển | Dây motor nối dài | Motor INV |
|---|---|---|---|
| FL | 25/26 | xanh biển, nâu đất | -1 |
| FR | 32/33 | xanh biển, nâu đất | +1 |
| RL | 18/19 | xanh biển, nâu đất | +1 |
| RR | 16/17 | xanh biển, nâu đất | -1 |

Driver #1 hay #2 phụ thuộc chính bó dây thật hiện nay, **không đổi dây**, map GPIO trên là chuẩn.

Mỗi XY-160D: ENA và ENB vào **5V logic** theo cấu hình cũ, điện motor 12V; **GND chung với ESP32**.

| Bánh | Encoder A (dây vàng) | Encoder B (dây cam) |
|---|---:|---:|
| FL | 34 | 35 |
| FR | VP / 36 | VN / 39 |
| RL | 13 | 14 |
| RR | 23 | 27 |

Tất cả encoder: **đỏ kéo dài -> ESP32 3V3**, **xanh lá kéo dài -> GND**. Hai dây motor riêng là **xanh biển và nâu đất**. GPIO34/35/36/39 không có pull-up nội; nếu encoder yêu cầu, thêm điện trở kéo ngoài 4.7-10k lên 3.3V. Tách dây encoder khỏi dây motor.

## 2. Trình tự test an toàn

1. **Kê bánh lên**, tháo vật có thể vướng, để SPEED 30-40%. Không đứng ngay trước xe.
2. Trong tab **CHẠY THỬ**, giữ nút `+` từng bánh. Bánh tương ứng phải chạy chiều **xe tiến**. Nếu ngược, vào `ĐẢO CHIỀU + PRESET`, đổi đúng **Motor INV** từ -1 sang +1 hoặc ngược lại. **Không đổi dây.**
3. Xem `Encoder count / RPM`. Bánh nào có count không tăng hoặc không đổi chiều khi đảo quay thì xử lý encoder trước. Để **RPM dương theo chiều xe tiến**, đổi **EINV** của bánh đó. `EINV` không tác động chiều motor.
4. Bấm giữ từng preset: FWD, BACK, LEFT, RIGHT, SPINL, SPINR. **Nhả tay là STOP**. Nếu đi ngang sai, chỉnh 4 dấu của `LEFT`/`RIGHT` trong bảng **Preset**, không vội sửa Motor INV đã test đúng.
5. `ARCL`/`ARCR` là **rẽ cung tiến**, KHÁC `SPINL`/`SPINR` xoay tại chỗ. Đây là test bằng giảm tốc một bên, không phải trajectory kinematic chính xác.
6. **Chỉ sau khi xác nhận hướng**, test `GO,FWD,100` ở tốc độ 20-30%, đo quãng đường trên sàn. Tăng dần từ 100 -> 200 -> 500 mm. Không test 1m ngay.
7. Chỉ bấm **LƯU VÀO ESP32** sau khi hoàn tất hiệu chuẩn. Setting đang dùng được lưu vào NVS và tự nạp khi reset.

## 3. Quán tính / trượt

Khi robot chạy 60% PWM rồi tới đúng encoder target mới nhả motor, xe tiếp tục trôi vì động năng, ma sát sàn và độ trễ động cơ. Firmware mới:

- Bắt đầu giảm duty khi còn ~**200 mm quãng đường bánh**.
- Giảm về **MIN** duty, mặc định 26%, gần đích.
- Dừng khi còn khoảng **16 count** (~3 mm hành trình lý thuyết mỗi bánh). Đây **chỉ là offset ban đầu**, không phải mô hình quán tính.
- Khi bấm STOP: nhả ngay cả 2 đầu điều khiển theo logic đã test. Chế độ **BRAKE=1** (ép cả 2 input LOW) chỉ dành để kiểm tra khi đã xác nhận truth table chính xác của XY-160D và L298; **không bật mặc định** vì có thể tạo trạng thái/phản ứng khác mong muốn.

**Giảm tốc bằng PWM không đồng nghĩa điều khiển tốc độ.** Để đạt 1m chính xác phải bổ sung PID theo tốc độ thực, giới hạn gia tốc/giảm tốc, xác nhận dấu encoder, lấy mẫu ổn định; tốt hơn nữa thêm IMU và hiệu chuẩn độ trượt mecanum.

## 4. Cấu hình hình học

- CPR lý thuyết = 11 pulse/kênh/motor × 30 giảm tốc × 4 cạnh = **1320 count/vòng bánh**. Cần đo lại.
- Đường kính bánh 80mm, chu vi = π × 80 = 251.327mm.
- Số count/1m lý thuyết ≈ **5252**.
- Quay tại chỗ: `wheel_distance = angle_rad × (wheelbase + track_width)/2 × turnFactor`.
- `wheelbase`, `track_width` mặc định 200mm **là số giả định**, bắt buộc đo xe thật.
- Đi ngang: `wheel_distance = distance × strafeFactor` và hiệu chuẩn từ sàn thực tế.

## 5. Cú pháp UART

Mỗi lệnh kết thúc `\n`:

```text
STATUS                         # đọc preset và setting
SPD,60                         # duty 15-100%
MIN,26                         # min duty 0-70%
INV,-1,1,1,-1                  # Motor INV FL FR RL RR
EINV,1,-1,1,-1                 # đảo dấu encoder riêng
PAT,LEFT,-1,1,1,-1             # tùy biến dấu từng bánh theo preset
PAT,RIGHT,1,-1,-1,1
MAN,FWD                        # giữ chạy bằng heartbeat
MAN,LEFT                       # trượt ngang
MAN,SPINL                      # xoay tại chỗ trái
MAN,SPINR                      # xoay tại chỗ phải
MAN,ARCL                       # rẽ cung trái
MAN,ARCR                       # rẽ cung phải
WHEEL,0,1                      # riêng FL tiến
WHEEL,3,-1                     # riêng RR lùi
PING                            # heartbeat mỗi 120ms khi manual
STOP                            # thả điều khiển
GO,FWD,100                      # di chuyển 100mm (tự dừng)
GO,LEFT,100                     # trượt ngang trái 100mm
GO,SPINR,45                    # xoay tại chỗ phải 45 độ (thử nghiệm)
ZERO                            # reset encoder lúc đứng yên
SET,CPR,1320
SET,DIA,80
SET,WB,200
SET,TW,200
SET,SF,1.0
SET,TF,1.0
SAVE                            # lưu NVS khi đứng yên
DEFAULT                         # khôi phục mặc định trong RAM
BRAKE,0                         # thả/coast (mặc định)
```

`TEL,countFL,countFR,countRL,countRR,rpmFL,rpmFR,rpmRL,rpmRR,pwmFL,pwmFR,pwmRL,pwmRR,motion` gửi 10Hz.

## 6. Những giới hạn phải biết

- Firmware dùng **software PWM 400 Hz** để giữ logic active-low / open-drain cũ. Vì vòng lặp phục vụ cả UART, tần số PWM có thể bị jitter; nếu quan sát có giật, bước tiếp theo phải chuyển sang **hardware LEDC + chế độ open-drain được test riêng với driver** hoặc dùng driver PWM điều khiển chuẩn.
- Khi ESP32 mất điện / reset, ESP32 không thể chủ động phanh. Chuẩn bị nút cắt 12V hoặc ngắt enable phần cứng độc lập nếu thử trên sàn.
- Deadman cho MAN/WHEEL khoảng 350ms chỉ khi PC còn hoạt động bình thường; thao tác thả nút thường gửi STOP ngay.
- `GO` có timeout tối đa 60 giây; nếu encoder lỗi, robot có thể chạy cho tới timeout. **Luôn thử kê bánh trước**.
- `GO` hiện dùng trị tuyệt đối count nên **không tự phát hiện encoder bị đảo pha/đếm sai**. Phải test `EINV` và hướng trước khi chạy khoảng cách.
- Web / Bluetooth đã bỏ hoàn toàn khỏi firmware này.

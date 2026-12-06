# Mecanum calibration GUI

## Hai chương trình mới (khuyên dùng)

Chạy trong thư mục này:

```powershell
py mecanum_control_gui.py
py mecanum_calculator_gui.py
```

**Control & CSV:** mở TCP `0.0.0.0:5000` (ESP32 kết nối tới IP laptop; IP là giá trị triển khai, khai báo lúc build, không lưu trong repo). Kiểm tra RX và count trước khi cấp điện motor. Nhập tốc độ phần trăm **20–100** rồi bấm **Set speed**; kiểm tra `ACK SPEED` trong log. ARM chỉ sau khi kê bánh và có công tắc cắt điện motor; kiểm tra `ACK ARM`. GUI gửi PING mỗi 100 ms khi đã ARM để firmware không tự disarm lúc chờ bấm hướng; giữ nút hướng để chạy, thả chuột/dời khỏi nút hoặc mất focus sẽ STOP. Kiểm tra `ACK MAN` khi giữ nút. EMERGENCY STOP dừng ngay và phải nhấn hướng lại mới chạy. GUI gửi lại lệnh hướng mỗi 100 ms khi giữ, firmware watchdog 300 ms vẫn giữ nguyên. Không thay thế nút cắt nguồn motor vật lý. Khi mất TCP/USB không dùng xe để đo cho đến khi khôi phục, xác nhận lại trạng thái disarm.

Để ghi: chọn tên lượt (`forward`, `back`, `wheel`, `strafe_right`…), ghi tên sàn, bấm **Zero** khi đứng yên, chờ count về zero, **Start recording**, chuyển động, **End**, **Save CSV**. Một CSV cho một lượt; mỗi dòng có `mode,surface,esp_timestamp,FL,FR,RR,RL`. Nếu mất kết nối trong lượt phải làm lại. Chỉ CSV là số encoder, chưa phải quãng đường mm.

**Offline calculator:** điền đường kính 80 mm, tâm trước–sau 160 mm, tâm trái–phải 190 mm theo kết quả bạn đo (hãy chỉnh nếu đo lại). Điền bốn count sau 7 vòng tiến vào cột Forward, sau 7 vòng lùi vào Reverse (thứ tự `FL FR RR RL`), đặt turns = 7, bấm **Calculate CPR + signs**. Bấm **Open run CSV**, nhập quãng đường thực (mm) cho tiến/ngang phải, hoặc góc thực (radian) cho xoay ngược chiều kim đồng hồ; bấm **Calculate this run**. Không dùng số 7 vòng ở ô quãng đường. Kết quả scale là thực đo / dự đoán từ count đã đổi sang mm. Nếu chạy lùi/ngang trái/xoay thuận chiều kim đồng hồ, đảo dấu delta và chọn hướng dương tương ứng hoặc chờ hỗ trợ giao diện đối xứng; không gán nhầm hướng. Profile JSON chỉ chứa các lượt đã tính; kiểm tra trên xe trước khi đưa vào firmware odometry. GUI gộp cũ bên dưới vẫn giữ để đối chiếu, nhưng phép tính scale của GUI cũ không đúng đơn vị: **không dùng file C++ xuất từ GUI cũ**.

`mecanum_calibration_gui.py` is a laptop-side, safety-oriented calibration console. It is a TCP **server** (default listen IP `0.0.0.0`, port `5000`); the ESP32 firmware is the TCP client. USB UART at `115200` is available as a fallback. The GUI validates CRC-8/MAXIM before accepting telemetry, keeps ESP32 timestamps, retains raw frames, and does not automatically arm motors.

## Hotspot and deployment

1. Create a phone/laptop hotspot and note the laptop IPv4 address. Leave GUI **Listen IP** at `0.0.0.0` to accept connections on all laptop interfaces; this is not the address to put in ESP32 firmware.
2. Build the firmware with your own `WIFI_SSID`, `WIFI_PASSWORD`, and `LAPTOP_HOST` (the laptop IP) as build flags; the sketch only ships placeholders. Keep `TCP_PORT` at `5000`, or use the same custom port in the GUI.
3. Start the GUI, click **Start TCP**, then power the ESP32. A `HELLO`/telemetry connection should appear in the bounded log.
4. If Wi-Fi is unavailable, connect USB and select the serial device in the UART field, then click **Open UART**. The protocol and baud are identical.

Run from this directory with `python mecanum_calibration_gui.py` (Python 3/Tkinter). `pyserial` is optional and only needed for UART.

## Exact safe test order

Keep a physical motor cutoff available. Keep the wheels lifted for the encoder and wheel-CPR tests. Select the lifted-wheel confirmation before any motor command. For real-table forward, strafe, and yaw tests, select **Real table** and confirm the physical safety prompt; this is a separate confirmation, not a substitute for the cutoff. **STOP is always visible.** Never assume the GUI arms: click `ARM (confirm)` deliberately, and use `DISARM` after every run.

1. Start TCP/UART and verify latest telemetry, labels `FL FR RR RL`, GPIO values, and counters.
2. Choose stationary noise, click `Prepare`, `Zero`, `Start capture`, wait without motion, then `Stop` and `Save result`.
3. For wheel CPR, enter diameter under load and marked turns. Lift wheels, manually rotate each wheel as planned, capture start/end counts, then save.
4. Measure wheelbase and track width between wheel centers. For forward, strafe, then yaw (in that order), enter measured distance/angle, prepare/zero, start capture, perform the confirmed test, stop, and save.
5. Export raw CSV, JSON profile, and C++ constants. Repeat questionable runs; zero distance/angle, zero turns, stale frames, and no movement are reported as validation errors rather than guessed.

Disconnect or UART loss disarms the endpoint through firmware watchdog/disconnect behavior. The GUI also stops accepting a stale run when timestamps are not increasing.

## Reviewing exports

The CSV is the audit trail of valid ESP32 samples (`esp_timestamp`, `FL`, `FR`, `RR`, `RL`). JSON keeps `measured`, `entered`, and `fitted` separate and includes raw samples, run metadata, warnings, and firmware identity. The C++ file contains only available fitted scale constants; it is not odometry code. Review repeated-run agreement, stationary noise, signs/labels, and physical residuals before using any fitted value. A computed profile is not a claim of accuracy until real-table tests are completed and reviewed.

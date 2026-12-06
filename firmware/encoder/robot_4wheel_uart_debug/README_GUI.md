# GUI debug UART cho robot mecanum 4 bánh

`robot_uart_debug_gui.py` là bàn điều khiển Tkinter dành cho firmware
`robot_4wheel_uart_debug.ino`. GUI chỉ dùng **Python standard library/Tkinter và
pyserial**, chạy trên Windows.

## Cài đặt và chạy

Mở PowerShell trong thư mục `robot_4wheel_uart_debug`:

```powershell
py -m pip install pyserial
py robot_uart_debug_gui.py
```

Đóng Arduino Serial Monitor trước khi mở GUI vì một cổng COM chỉ nên do một
chương trình chiếm dụng. Chọn đúng COM, bấm **Quét lại**, rồi **Kết nối**.
Firmware dùng **230400 baud** và mỗi lệnh kết thúc bằng line ending **LF**
(`\n`, tương đương Newline trong Arduino Serial Monitor).

## Chức năng

- Tự quét và làm mới danh sách COM; kết nối/ngắt kết nối an toàn.
- Luồng riêng đọc UART, đưa dòng nhận được qua `queue.Queue` để cập nhật UI;
  lỗi/mất COM được báo trong log và không làm crash ứng dụng.
- Tốc độ `SPD` giới hạn 20–100%.
- Vector `FWD`, `BACK`, `CCW`, `CW`, `RIGHT`, `LEFT`: tên hiển thị/giao thức đã
  được đổi theo cách đấu nhãn mới, nhưng dấu vector vật lý bên dưới không đổi.
  Không dùng thao tác nhấn-giữ; bấm nút **STOP · DỪNG NGAY** để dừng.
- Điều khiển từng bánh `FL/FR/RR/RL` với `FWD`, `BACK`, `STOP`.
- Lệnh chẩn đoán `HELP`, `STATUS`, `SELFTEST`, `ZERO`, `RAW`.
- Bảng realtime `COUNT/A/B` cho cả bốn bánh, đọc từ frame `TEL` hoặc `RAW`, được
  render theo snapshot mới nhất (không reset về dấu gạch khi mất COM). Nhãn
  `Cập nhật cuối` cho biết thời điểm render gần nhất; telemetry không spam log
  mặc định (có thể bật checkbox để xem).
- Nhật ký UART có lọc, xóa và lưu file `.log`.
- Khi đóng app, GUI cố gắng gửi `STOP` trước khi đóng serial.

## An toàn bắt buộc

1. Kê **cả bốn bánh khỏi mặt đất**, dọn vùng chuyển động và chuẩn bị cách
   ngắt nguồn motor trước khi thử.
2. Các lệnh làm motor chạy (`MAN` và `WHEEL,...,FWD/BACK`) chỉ được gửi sau
   khi tick ô **“Đã nâng bánh khỏi mặt đất và sẵn sàng ngắt nguồn motor”**.
   Nếu chưa tick, GUI không gửi lệnh và hiện cảnh báo rõ ràng.
3. `STOP` luôn sẵn, không cần tick checkbox và không yêu cầu confirmation.
4. Kết nối GUI không tự gửi lệnh chạy motor. Nên bắt đầu ở 20–30%, thử từng
   bánh, quan sát encoder rồi mới thử vector.

## Parser telemetry

`parse_telemetry(text) -> dict` được đặt ở đầu file để dễ smoke test. Firmware
phát frame dạng:

```text
TEL,SPD=30,CMD=STOP,FL_COUNT=0,FL_A=0,FL_B=1,FR_COUNT=0,FR_A=0,FR_B=1,RR_COUNT=0,RR_A=0,RR_B=1,RL_COUNT=0,RL_A=0,RL_B=1
```

Kết quả có `tag`, `speed`, `command` và `wheels` với các bánh `FL`, `FR`, `RR`,
`RL`, mỗi bánh gồm `count`, `a`, `b`.

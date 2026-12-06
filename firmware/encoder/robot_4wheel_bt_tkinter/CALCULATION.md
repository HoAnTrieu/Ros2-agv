# Tính toán điều khiển test qua Bluetooth

## 1. Encoder

Thông số:

- 11 pulse / 1 kênh / 1 vòng motor
- gearbox 30:1
- quadrature A/B
- firmware đọc CHANGE trên cả A và B => x4

Do đó:

`CPR = 11 × 30 × 4 = 1320 count/vòng bánh`

## 2. Bánh 80 mm

Chu vi:

`C = pi × D = pi × 80 = 251.327 mm`

Số count/mm:

`1320 / 251.327 = 5.252 count/mm`

Do đó:

- 100 mm ≈ 525 count
- 200 mm ≈ 1050 count
- 500 mm ≈ 2626 count
- 1000 mm ≈ 5252 count

## 3. Mecanum

Quy ước wheel direction trong firmware:

- `+1`: bánh quay theo chiều làm xe đi tiến
- `-1`: ngược lại

Các vector:

| Motion | FL | FR | RL | RR |
|---|---:|---:|---:|---:|
| Forward | + | + | + | + |
| Backward | - | - | - | - |
| Left | - | + | + | - |
| Right | + | - | - | + |
| CW | + | - | + | - |
| CCW | - | + | - | + |

Motor inversion phần cứng đã được firmware hấp thụ:

- FL_INV = true
- FR_INV = false
- RL_INV = false
- RR_INV = true

## 4. Đi theo khoảng cách

Firmware không dùng delay để suy ra quãng đường.

Mỗi bánh có:

`target_count = distance_mm × counts_per_mm`

Trong khi chạy:

`travelled = abs(current_count - start_count)`

Khi:

`travelled >= target_count`

bánh đó dừng.

Từ 70% hành trình trở đi, duty được giảm dần để giảm overshoot.

## 5. Đồng bộ 4 bánh

Firmware tính:

`progress_i = travelled_i / target_i`

và:

`avg_progress = mean(progress_FL, progress_FR, progress_RL, progress_RR)`

Nếu một bánh nhanh hơn trung bình, duty của bánh đó giảm nhẹ.

Nếu chậm hơn, duty tăng nhẹ.

Đây là bộ điều khiển đồng bộ đơn giản để test. Chưa phải PID tốc độ 4 bánh hoàn chỉnh.

## 6. Quay theo góc

Với robot mecanum:

`R = (wheelbase + track_width) / 2`

Góc:

`theta_rad = degree × pi / 180`

Quãng đường bánh cần quay:

`wheel_distance = theta_rad × R`

Sau đó đổi sang encoder count.

Ví dụ nếu:

- wheelbase = 200 mm
- track width = 200 mm
- quay 90°

thì:

`R = 200 mm`

`theta = pi/2`

`wheel_distance = 314.159 mm`

Encoder:

`314.159 × 5.252 ≈ 1650 count`

Hai kích thước 200/200 hiện chỉ là mặc định giả định. Phải đo chassis thật.

## 7. Vì sao Bluetooth phù hợp hơn lúc test

Wi-Fi + WebServer + JavaScript polling tạo thêm:

- network stack
- HTTP parsing
- request/response overhead
- browser polling

Bluetooth SPP dùng một stream serial đơn giản nên thích hợp hơn để kiểm tra:

- motor direction
- PWM
- encoder
- latency của lệnh tay

Sau khi motor và encoder ổn định mới đáng đưa Web UI trở lại.

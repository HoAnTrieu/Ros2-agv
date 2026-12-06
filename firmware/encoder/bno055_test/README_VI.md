# Test BNO055 với ESP32 Dev Module

Thư mục này có **hai sketch độc lập**, không cần cài thư viện Arduino nào:

| Sketch | Khi dùng |
|---|---|
| `bno055_i2c_test/bno055_i2c_test.ino` | Ưu tiên dùng. Hầu hết board GY-BNO055 chỉ đưa ra chân I2C. |
| `bno055_uart_test/bno055_uart_test.ino` | Chỉ dùng khi board của bạn có chân UART và cho phép chọn chế độ UART. |

Mở **một** sketch bằng Arduino IDE, chọn board `ESP32 Dev Module`, nạp chương trình, sau đó mở Serial Monitor ở **115200 baud**. Không nạp/chạy hai sketch cùng lúc.

## 1. Đấu dây I2C — nên thử trước

| BNO055 / GY-BNO055 | ESP32 Dev Module | Ghi chú |
|---|---:|---|
| `VIN` hoặc `3V3` | `3V3` | Khuyến nghị nguồn logic 3.3 V. Nếu board ghi rõ VIN nhận 5 V thì vẫn ưu tiên 3.3 V để I2C an toàn. |
| `GND` | `GND` | Bắt buộc chung mass. |
| `SDA` | GPIO **21** | |
| `SCL` | GPIO **22** | |

Nếu module có chân chọn giao tiếp `PS0`, `PS1`, hãy đặt **PS0 = GND, PS1 = GND** để dùng I2C. Nhiều GY-BNO055 đã nối cố định chế độ này nên không có hai chân đó.

Sketch tự thử hai địa chỉ I2C: `0x28` (thường gặp) và `0x29` (khi chân `ADR/COM3` ở mức cao). Nếu chạy được, Serial Monitor sẽ báo `Da tim thay BNO055` rồi in `Heading`, `Roll`, `Pitch` và trạng thái calibration.

## 2. Đấu dây UART — chỉ khi board hỗ trợ UART

| BNO055 | ESP32 Dev Module | Ghi chú |
|---|---:|---|
| `VIN` hoặc `3V3` | `3V3` | |
| `GND` | `GND` | Bắt buộc chung mass. |
| `TX` / `TXD` | GPIO **16** (`RX2`) | Nối chéo TX sang RX. |
| `RX` / `RXD` | GPIO **17** (`TX2`) | Nối chéo RX sang TX. |
| `PS0` | `3V3` | Chỉ khi chân này có trên board. |
| `PS1` | `GND` | Chỉ khi chân này có trên board. |

Để UART, BNO055 cần **PS0 = 1** và **PS1 = 0** ngay khi khởi động. UART mặc định của BNO055 là **115200 baud, 8N1**. Nếu board chỉ có `VIN/GND/SDA/SCL` mà không có `TX/RX/PS0/PS1`, không thể dùng sketch UART trực tiếp; hãy dùng I2C.

## Đọc kết quả

- `Heading/Roll/Pitch` thay đổi khi xoay module: giao tiếp và cảm biến đang hoạt động.
- `Cal SYS/GYR/ACC/MAG` là các mức 0–3; hãy xoay nhẹ module theo nhiều hướng để hiệu chuẩn. `SYS` đạt 3 là tốt nhất.
- I2C không tìm thấy `0x28`/`0x29`: kiểm tra SDA/SCL, GND, nguồn 3.3 V và PS0/PS1.
- UART không nhận được chip ID: kiểm tra TX/RX có nối chéo, GND chung và đặc biệt PS0/PS1. Không để I2C và UART cùng nối khi đang test UART.

## Kiểm tra tĩnh trên máy tính (tuỳ chọn)

Từ thư mục dự án, chạy PowerShell:

```powershell
powershell -ExecutionPolicy Bypass -File .\bno055_test\tests\verify_sketches.ps1
```

Lệnh này chỉ kiểm tra cấu trúc hai sketch. Muốn xác nhận phần cứng, cần nạp sketch và quan sát Serial Monitor.

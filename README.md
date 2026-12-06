# ROS 2 AGV · Mecanum

Xe AGV bốn bánh Mecanum dùng **Raspberry Pi + ESP32**: lái đa hướng từ điện thoại, quét bản đồ với LiDAR, lưu bản đồ để chạy chế độ Nav2, và theo dõi nguồn UPS độc lập.

`ROS 2 Humble` · `Ubuntu 22.04` · `RPLIDAR C1` · `ESP32 + encoder`

[Ảnh demo](#ảnh-demo) · [Xe hoạt động thế nào?](#xe-hoạt-động-thế-nào) · [Dựng lại hệ thống](#dựng-lại-hệ-thống) · [Cấu trúc mã nguồn](#cấu-trúc-mã-nguồn)

## Ảnh demo

| Xe Mecanum và bản đồ trên laptop | Giao diện điện thoại R11 |
| :---: | :---: |
| <img src="docs/images/robot-demo.jpg" width="380" alt="Xe AGV vật lý cạnh laptop đang hiển thị bản đồ"> | <img src="docs/images/mobile-settings-r11.png" width="440" alt="Màn hình cài đặt chế độ và giới hạn tốc độ của Mobile UI R11"> |
| Khung hình từ buổi demo. | Chọn chế độ, nguồn điều khiển và giới hạn lệnh. |

## Xe hoạt động thế nào

```mermaid
flowchart LR
    Phone["Điện thoại · Mobile UI R11"] -->|"WebSocket · PIN, quyền điều khiển và STOP"| Gateway["Gateway trên Raspberry Pi"]
    Gateway -->|"/cmd_vel"| Base["ROS 2 · mecanum_base"]
    Base -->|"UART 115200 · MOTORS"| MCU["ESP32 · bốn mô-tơ"]
    MCU -->|"TELEM · encoder và IMU"| Base
    Base -->|"/wheel/odom_raw và /imu/data_raw"| EKF["EKF · robot_localization"]
    Lidar["RPLIDAR C1"] -->|"/scan"| Slam["SLAM Toolbox"]
    EKF -->|"TF odom → base_footprint"| Slam
    Slam -->|"/map và TF map → odom"| Gateway
    Slam -->|"Map Saver"| Map["Bản đồ YAML + PGM"]
    Map -.->|"Chế độ định vị và điều hướng riêng"| Nav["Nav2 + AMCL"]
    Nav -.->|"/cmd_vel · không chạy song song với teleop"| Base
```

**Manual** chạy stack cơ sở. **SLAM** thêm LiDAR và SLAM Toolbox; bản đồ được tạo trong lúc người vận hành lái. **Nav2** là chế độ riêng dùng bản đồ đã lưu. SCADA điều khiển thật và SmartWarehouse mô phỏng là hai chương trình khác nhau. Mạch UPS đọc điện áp/dòng và hiển thị OLED độc lập, không điều khiển mô-tơ.

[Sơ đồ chi tiết theo từng tầng](docs/architecture/) · [Logic Mobile UI R11](docs/handoff/mobile-ui-r11/CODE_LOGIC_DIAGRAMS.md)

## Dựng lại hệ thống

1. **ESP32:** dùng [sketch ROS 2 `robot_wheel_calibration`](Tier1_Windows_GroundStation/). Base driver dùng `MOTORS,…` và `TELEM,…` dạng CSV ở **115200 baud**. Các sketch CRC trong `firmware/encoder/` không thay trực tiếp được.
2. **Raspberry Pi:** theo [hướng dẫn Raspberry Pi](Tier3_RaspberryPi_Robot/README.md) để cài ROS 2 Humble, build workspace, thiết lập `/dev/esp32` và `/dev/rplidar`, rồi khởi chạy đúng chế độ. Dùng địa chỉ Pi, cấu hình DDS và thông tin đăng nhập của hệ thống mới.
3. **Điện thoại hoặc RViz:** mở Mobile UI trên mạng riêng, đọc PIN tại Pi, chiếm quyền rồi mở khóa; hoặc dùng [RViz trên WSL2](Tier2_WSL2_ROS2_RViz/) để quan sát `/scan`, `/map` và TF. Không mở hai nguồn phát `/cmd_vel` cùng lúc.
4. **Lưu bản đồ:** trong chế độ SLAM, đưa xe về **STOP** rồi lưu bản đồ qua UI hoặc theo hướng dẫn Pi. Giữ cặp YAML + PGM cùng thư mục để dùng lại với Nav2.

> **STOP trên web không thay thế ngắt nguồn mô-tơ.** Trước lần kiểm tra đầu, nâng bánh khỏi mặt sàn, chuẩn bị ngắt vật lý, kiểm tra chiều bánh/encoder và chỉ bật một nguồn điều khiển. Không công khai cổng điều khiển ra Internet; SCADA điều khiển thật là mã tham khảo không có lớp xác thực đầy đủ.

## Cấu trúc mã nguồn

| Đường dẫn | Vai trò |
| --- | --- |
| [`Tier1_Windows_GroundStation/`](Tier1_Windows_GroundStation/) | Firmware ESP32 tương thích ROS 2 và công cụ hiệu chuẩn. |
| [`Tier2_WSL2_ROS2_RViz/`](Tier2_WSL2_ROS2_RViz/) | Cấu hình quan sát ROS 2/RViz từ máy Windows qua WSL2. |
| [`Tier3_RaspberryPi_Robot/`](Tier3_RaspberryPi_Robot/) | Base driver, EKF, SLAM, Nav2, Mobile UI và SCADA của xe. |
| [`firmware/`](firmware/) | Các bản encoder thử nghiệm và bản không encoder đời trước, tách khỏi đường triển khai chính. |
| [`hardware/ups-monitor/`](hardware/ups-monitor/) | INA219, OLED 128×64 và cảnh báo buzzer tùy chọn. |
| [`scada/simulation/`](scada/simulation/) | SmartWarehouse V1–V3: mô phỏng kho 2D, không kết nối xe. |
| [`tests/`](tests/) | Kiểm thử Mobile UI, API và vòng đời ROS giả lập. |

Đây là bản khôi phục có chọn lọc từ `THE_3_DAY_SOURCE` và các thư mục phần cứng liên quan, không phải ảnh sao lưu hệ điều hành. [Ghi chú nguồn gốc](docs/source-recovery.md) giải thích cách phân biệt các bản và những gì không đưa lên GitHub. Kiểm thử máy tính không thay thế nghiệm thu trên robot.

[Giấy phép hiện có](LICENSE). Giữ nguyên thông báo giấy phép trong từng thành phần; xem ghi chú nguồn gốc trước khi tái phân phối phần bổ sung.

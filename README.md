# ROS 2 AGV · Mecanum Mobile Mapping

**Lái xe Mecanum từ điện thoại, xem camera và lưu bản đồ SLAM ngay trên Raspberry Pi.**

`ROS 2 Humble` · `Raspberry Pi + ESP32` · `RPLIDAR C1` · `Mobile UI R11`

[Ảnh demo](#-ảnh-demo) · [Sơ đồ hoạt động](#-sơ-đồ-hoạt-động) · [Chạy demo](#-chạy-demo-trên-pi) · [Mã nguồn](#-đọc-mã-nguồn)

## 📷 Ảnh demo

<p align="center">
  <img src="docs/images/mobile-settings-r11.png" width="880" alt="Giao diện mobile R11: Settings, nút lưu map, trạng thái kết nối ROS và nút STOP">
  <br><em>Ảnh chụp giao diện R11 từ gateway trên Pi: chọn chế độ, chỉnh giới hạn lệnh và mở bảng lưu bản đồ.</em>
</p>

<p align="center">
  <img src="docs/images/robot-demo.jpg" width="300" alt="Xe AGV Mecanum thật với LiDAR cạnh laptop trong buổi demo">
  <br><em>Khung hình từ video demo xe thật. Laptop trong ảnh đang hiển thị RViz.</em>
</p>

## Tính năng

| Tính năng | Cách hoạt động |
| --- | --- |
| **Lái đa hướng** | Hai cần cảm ứng hoặc tay cầm USB/OTG trên điện thoại. Điều khiển tiến/lùi, dạt ngang và xoay; nguồn nhập được chọn riêng. |
| **Manual / SLAM** | Manual chạy stack cơ sở. SLAM thêm LiDAR và SLAM Toolbox để quét bản đồ trong lúc người vận hành lái. |
| **Quan sát trực tiếp** | Gateway gửi camera MJPEG, bản đồ hiện hành và vị trí ước lượng về trình duyệt khi có dữ liệu. |
| **Lưu bản đồ** | Nav2 Map Saver ghi cặp YAML + PGM trên Pi; tên trùng bị từ chối. Quét mới chỉ bỏ phiên SLAM chưa lưu. |
| **Quyền điều khiển** | Một client giữ quyền tại một thời điểm. Khởi động và chuyển chế độ giữ STOP; người vận hành chủ động mở khóa. |

## 🧭 Sơ đồ hoạt động

```mermaid
flowchart TD
    Browser["Điện thoại · PIN + chiếm quyền"]
    Gateway["Gateway trên Pi · FastAPI"]
    Guard{"Có quyền, đã mở khóa,<br/>stack sẵn sàng và lệnh còn mới?"}
    Bridge["ROS bridge → /cmd_vel"]
    Base["Mecanum base → serial → ESP32"]
    Sensors["LiDAR + odometry"]
    Slam["SLAM Toolbox"]
    Saver["Nav2 Map Saver → YAML + PGM"]
    Stop["Chặn lệnh chạy"]

    Browser -->|"WebSocket · vx / vy / wz"| Gateway
    Gateway --> Guard
    Guard -->|Đạt| Bridge
    Guard -->|Không đạt| Stop
    Bridge --> Base
    Base -->|"Odometry lọc qua EKF"| Sensors
    Sensors --> Slam
    Slam -->|"/map và TF"| Gateway
    Gateway -->|"Camera / map / trạng thái"| Browser
    Gateway -->|"Lưu khi có quyền, STOP và map còn mới"| Saver
    Slam -->|"/map"| Saver
```

Giới hạn **lệnh** tịnh tiến là `0,30 m/s` theo chuẩn vector phẳng; giới hạn xoay là `0,45 rad/s`. Watchdog của lệnh chuyển động là `250 ms`, quyền điều khiển hết hạn sau `1 s` nếu không được gia hạn. Đây là giá trị cấu hình, không phải số đo tốc độ hay độ trễ của xe.

## 🚀 Chạy demo trên Pi

Lệnh dưới đây dành cho **Pi đã cấu hình robot**:

```bash
bash /home/nhomloc/robot/UI-AGV-MAPPING.sh
```

1. Chờ `SAN SANG - STOP`. Script khởi động web + SLAM, hoặc dừng và khởi động lại hai phiên `mobile_gateway` và `agv_mobile` nếu đã chạy.
2. Điện thoại cùng mạng mở `http://192.168.1.52:8001/` nếu Pi đang dùng địa chỉ đó. Đọc PIN cục bộ trên Pi: `cat ~/.config/agv-mobile/pin`.
3. Đăng nhập → **Chiếm quyền** → kiểm tra trạng thái stack. Nếu dùng tay cầm, cắm vào điện thoại, thả RT và đưa cần về giữa trước khi bấm **MỞ KHÓA**.
4. Muốn lưu kết quả SLAM: mở **LƯU MAP**, đặt tên mới rồi chọn **Lưu map lên Pi**.

> **STOP trên web là dừng phần mềm.** Không dùng đồng thời một nguồn khác phát `/cmd_vel`. Lưu map trước khi chạy lại script: lần restart bắt đầu phiên SLAM mới.

<details>
<summary><strong>Điều kiện cài đặt và đường dẫn trên Pi</strong></summary>

- Môi trường gốc dùng Linux, ROS 2 Humble, `rmw_cyclonedds_cpp`, ROS domain `42` và `tmux`. Hai launcher giữ nguyên các đường dẫn triển khai theo user `nhomloc`.
- Đặt `mobile_teleop/`, hai launcher, `agv.urdf`, `agv_chassis.stl` và hai file cấu hình trong đúng vị trí dưới `/home/nhomloc/robot/`, theo cây `Tier3_RaspberryPi_Robot/robot/` của repo.
- Đặt `mecanum_base` ở `/home/nhomloc/ros2_ws/src/`, bổ sung [driver `sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2) có `sllidar_c1_launch.py`, rồi build workspace đến khi có `/home/nhomloc/ros2_ws/install/setup.bash`. ROS stack cần `robot_localization`, `robot_state_publisher`, `slam_toolbox` và `nav2_map_server`.
- Pi cần cấu hình CycloneDDS **của mạng đang sử dụng** tại `/home/nhomloc/dds/cyclonedds.xml`, cùng quyền truy cập serial cho `/dev/esp32` và `/dev/rplidar`. Các peer riêng và quy tắc gắn thiết bị theo serial không nằm trong repo.
- Gateway cần Python với FastAPI, Uvicorn có WebSocket, NumPy, Pillow, PyYAML và OpenCV cho camera. Driver base cần PySerial; thu âm dùng ALSA `arecord`. Camera và mic cần quyền truy cập thiết bị tương ứng.
- Repo này chứa UI, gateway và bringup Manual/SLAM của Pi. Firmware ESP32, SCADA Windows, môi trường WSL, bản đồ đã lưu và thông tin đăng nhập không nằm trong bản phát hành này.

</details>

## 🗂 Đọc mã nguồn

| Thành phần | Bắt đầu từ |
| --- | --- |
| HTML, CSS, JavaScript; joystick và gamepad | [`mobile_teleop/static/`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/static/) |
| API và luồng điều khiển WebSocket | [`server.py`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/server.py) |
| Quyền điều khiển, epoch, watchdog | [`lease.py`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/lease.py) |
| ROS bridge và quản lý Manual/SLAM | [`ros_bridge.py`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/ros_bridge.py) · [`process_manager.py`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/process_manager.py) |
| Lưu YAML + PGM | [`maps.py`](Tier3_RaspberryPi_Robot/robot/mobile_teleop/maps.py) |
| Base driver, EKF, launch | [`mecanum_base/`](Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/) |
| Khởi động / restart | [`UI-AGV-MAPPING.sh`](Tier3_RaspberryPi_Robot/robot/UI-AGV-MAPPING.sh) |
| Sơ đồ chi tiết cho báo cáo | [7 sơ đồ logic R11](docs/handoff/mobile-ui-r11/CODE_LOGIC_DIAGRAMS.md) |

Các kiểm thử trong [`tests/`](tests/) dùng để rà logic launcher, input, API và vòng đời ROS. Chúng không thay cho nghiệm thu trên robot.

---

Giấy phép: [MIT](LICENSE).

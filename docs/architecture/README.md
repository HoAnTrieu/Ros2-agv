# Kiến trúc AGV Mecanum

Sơ đồ dưới đây mô tả **luồng phần mềm theo mã nguồn và cấu hình**, không xác nhận thiết bị đang kết nối hay hệ thống đã chạy trên phần cứng. Mermaid hiển thị trực tiếp trên GitHub; [bản HTML/SVG](agv-architecture.html) có thể tải xuống để xem ngoại tuyến. [Sơ đồ Archify](agv-control-archify.html) đã qua kiểm tra tự động và trỏ tới commit gốc `e8d6995` của luồng Mobile R11, không bao gồm các phần mới đóng gói. Mã sơ đồ: [JSON Archify](agv-control.archify.json) · [Mermaid](agv-architecture.mmd).

```mermaid
flowchart LR
  subgraph MOBILE["Điện thoại · Raspberry Pi"]
    UI["Giao diện điều khiển"]
    GATE["PIN + lease điều khiển<br/>STOP / resume rõ ràng<br/>kiểm tra trạng thái & lệnh mới"]
    BRIDGE["Mobile ROS bridge"]
    UI --> GATE --> BRIDGE
  end

  subgraph PI["ROS 2 trên Pi · các chế độ thay thế"]
    CMD["/cmd_vel"]
    BASE["mecanum_base_node<br/>động học bánh + watchdog"]
    EKF["robot_localization EKF<br/>hợp nhất wheel odom + IMU"]
    SLAM["slam_toolbox"]
    NAV["Nav2 tùy chọn<br/>chế độ điều hướng khác"]
    BRIDGE --> CMD --> BASE
    BASE -->|" /wheel/odom_raw<br/>/imu/data_raw "| EKF
    EKF -->|"/odometry/filtered · TF odom → base"| SLAM
    NAV -.->|"/cmd_vel · dùng thay nguồn điều khiển khác"| CMD
  end

  ESP["Sketch ESP32 khớp giao thức<br/>encoder 4 bánh + BNO055 IMU"]
  BASE <-->|"UART · MOTORS,fl,fr,rl,rr<br/>TELEM,fl,fr,rl,rr,heading,roll,pitch,mode"| ESP

  LIDAR["RPLIDAR C1"]
  LIDAR -->|"/scan"| SLAM
  SLAM -->|"/map · TF map → odom"| BRIDGE

  UPS["UPS monitor + OLED<br/>tiến trình độc lập"]

  SCADASIM["SmartWarehouse V1–V3<br/>mô phỏng offline"]
  PROD["SCADA kết nối xe · tham khảo<br/>không xác thực"]

  classDef control fill:#e7f2ff,stroke:#2463a6,color:#12345a,stroke-width:2px;
  classDef compute fill:#e9f8f2,stroke:#238064,color:#123d34,stroke-width:2px;
  classDef hardware fill:#fff3dd,stroke:#b87516,color:#5b3a08,stroke-width:2px;
  classDef caution fill:#fff0ee,stroke:#b5473c,color:#61221d,stroke-width:2px;
  class UI,GATE,BRIDGE,CMD control;
  class BASE,EKF,SLAM,NAV compute;
  class ESP,LIDAR,UPS hardware;
  class PROD caution;
  style PI fill:#f8fbff,stroke:#6683a6,stroke-dasharray:6 4
  style MOBILE fill:#f7fbff,stroke:#6683a6,stroke-dasharray:6 4
  style SCADASIM fill:#f3f5f7,stroke:#6f7c89,color:#39434d
```

## Cách đọc và giới hạn

- **Điều khiển tay:** giao diện điện thoại qua xác thực PIN và lease; bridge chỉ phát `/cmd_vel` khi stack sẵn sàng và không phát hiện nguồn điều khiển cạnh tranh. STOP được chốt; hết lease/lệnh hoặc mất trạng thái sẵn sàng cũng đưa lệnh về 0. Đây là cổng phần mềm, không phải dừng khẩn cấp phần cứng.
- **Pi ↔ ESP32:** base driver gửi `MOTORS,...` và đọc `TELEM,...` qua UART. Sketch tích hợp encoder + BNO055 khớp giao thức nằm tại [Tier1 `robot_wheel_calibration.ino`](../../Tier1_Windows_GroundStation/Firmware_and_Tools/ESP32_Firmware/robot_wheel_calibration/robot_wheel_calibration.ino). Bài thử [UART CRC riêng](../../firmware/encoder/robot_4wheel_uart_transport/README.md) dùng giao thức khác, không phải firmware đích. Tương thích phần mềm theo mã nguồn không xác nhận đã nạp hoặc thử trên phần cứng.
- **Định vị và bản đồ:** base xuất `/wheel/odom_raw` và `/imu/data_raw`; EKF cấu hình hợp nhất hai nguồn, phát `/odometry/filtered` và TF. Trong launch mapping, LiDAR cấp `/scan` cho SLAM; SLAM tạo `/map` và TF `map → odom`.
- **Nav2:** chế độ điều hướng tùy chọn, có [launch và cấu hình](../../Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/) trong gói `mecanum_base`. Đây là nhánh khác với mapping/mobile teleop; không để nhiều nguồn cạnh tranh cùng phát `/cmd_vel`.
- **UPS:** [Thư mục UPS monitor](../../hardware/ups-monitor/) là tiến trình độc lập, không tham gia ROS 2 hay vòng điều khiển chuyển động.
- **SCADA:** SmartWarehouse V1–V3 là mô phỏng desktop offline, không điều khiển robot. [SCADA kết nối xe](../../Tier3_RaspberryPi_Robot/robot/scada_backend/) là nhánh tham khảo riêng, không xác thực và mặc định chỉ lắng nghe trên máy chạy dịch vụ.

## Đối chiếu mã nguồn

Liên kết dưới đây trỏ tới file có trong repo:

- [Mobile server: PIN, session và lease](../../Tier3_RaspberryPi_Robot/robot/mobile_teleop/server.py), [bộ lease/STOP](../../Tier3_RaspberryPi_Robot/robot/mobile_teleop/lease.py), [bridge ROS và `/cmd_vel`, `/map`, TF](../../Tier3_RaspberryPi_Robot/robot/mobile_teleop/ros_bridge.py).
- [Base driver](../../Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/mecanum_base/mecanum_base_node.py), [launch base + EKF](../../Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/launch/agv_base.launch.py), [cấu hình EKF](../../Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/config/ekf.yaml), [launch SLAM](../../Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base/launch/agv_slam.launch.py), [URDF cảm biến/khung](../../Tier3_RaspberryPi_Robot/robot/agv.urdf).
- [Sketch ESP32 tích hợp](../../Tier1_Windows_GroundStation/Firmware_and_Tools/ESP32_Firmware/robot_wheel_calibration/robot_wheel_calibration.ino) nhận `MOTORS,...` và phát `TELEM,...`; [UART CRC transport test](../../firmware/encoder/robot_4wheel_uart_transport/README.md) là bài thử khác giao thức, không phải sketch tích hợp.
- [UPS monitor](../../hardware/ups-monitor/) chạy độc lập; [SmartWarehouse V1–V3](../../scada/simulation/README.md) chỉ là mô phỏng offline.

Gói ROS 2 có thể chạy mapping hoặc Nav2 như các chế độ khác nhau; nhánh SCADA kết nối xe là tích hợp tham khảo riêng, không xác thực. **Không có nội dung nào trong sơ đồ xác nhận phần cứng đã được nạp/chạy hoặc thử thực tế.**

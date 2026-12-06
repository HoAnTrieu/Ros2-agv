# Tier3 · Raspberry Pi Robot (ROS 2 Humble)

Bộ mã nguồn cấp **robot** cho AGV Mecanum 4 bánh: driver ESP32, odometry/EKF,
SLAM, Nav2, teleop, gateway mobile và SCADA. Đây là **source assembly** của
snapshot phát hành — không kèm firmware đã biên dịch, bản đồ, log, database hay
gói driver bên thứ ba.

> **Chưa kiểm chạy trên xe thật trong lượt này.** Các giới hạn dưới đây lấy từ
> mã nguồn và cấu hình, không phải từ một lần retest phần cứng.

---

## 1. Yêu cầu

- **Ubuntu 22.04 LTS** trên Raspberry Pi 4 (hoặc máy Linux tương đương).
- **ROS 2 Humble** (`/opt/ros/humble`).
- Python 3.10 (mặc định của Humble).
- Phần cứng: ESP32 qua USB serial, RPLIDAR C1, IMU BNO055 (UART/I²C tuỳ firmware),
  gamepad USB/OTG nếu dùng teleop.

### Gói apt

```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-robot-localization \
  ros-humble-rmw-cyclonedds-cpp ros-humble-cyclonedds \
  ros-humble-robot-state-publisher \
  python3-colcon-common-extensions python3-pip \
  tmux v4l-utils alsa-utils
```

### Gói pip

```bash
pip3 install --user pyserial fastapi "uvicorn[standard]" \
  numpy Pillow opencv-python-headless pandas openpyxl PyYAML
```

`pandas`/`openpyxl` chỉ cần cho báo cáo Excel/HTML của SCADA. Nếu không dùng
SCADA, có thể bỏ qua.

### Driver LiDAR (upstream, không vendor trong repo)

Launch SLAM và Nav2 gọi `sllidar_ros2` cho `/scan`. Cài driver từ upstream ở bước triển khai bên dưới.

`rf2o_laser_odometry` **không bắt buộc**: cấu hình EKF ở đây chỉ fuse
`/wheel/odom_raw` + `/imu/data_raw`. Chỉ thêm rf2o nếu bạn chủ động dùng laser
odometry.

---

## 2. Bố cục

```
Tier3_RaspberryPi_Robot/
├── robot/
│   ├── start_mapping.sh / start_nav2.sh      # mapping tmux; standalone Nav2
│   ├── save_map.sh                            # nav2_map_server map_saver_cli
│   ├── start_mobile_teleop.sh / UI-AGV-MAPPING.sh
│   ├── start_scada_server.sh                  # SCADA (loopback mặc định)
│   ├── calib_floor.sh / auto_floor_calib.sh   # hiệu chuẩn trượt mặt sàn
│   ├── load_floor_profile.sh / .py            # nạp profile sàn vào kinematics.yaml
│   ├── floor_calib_math.py / smart_floor_math.py
│   ├── config/{kinematics,slam_toolbox}.yaml
│   ├── config/floor_profiles/*.json
│   ├── mobile_teleop/                         # gateway FastAPI + web UI
│   └── scada_backend/                         # SCADA FastAPI + static UI
├── ros2_ws/src/mecanum_base/
│   ├── launch/{agv_base,agv_slam,agv_nav2}.launch.py
│   ├── config/{ekf,nav2_params}.yaml
│   ├── urdf/{agv.urdf,agv_chassis.stl}
│   └── mecanum_base/*.py
├── dds/cyclonedds.xml.example
└── udev_rules/*.example
```

`agv.urdf` và `agv_chassis.stl` là asset first-party, được giữ nguyên và cũng
được cài vào `share/mecanum_base/urdf/`.

---

## 3. Triển khai lên Pi

```bash
# 1. Workspace và thư mục vận hành
mkdir -p ~/ros2_ws/src ~/robot ~/ros2_ws/maps ~/maps ~/dds

# 2. Package ROS 2 (mecanum_base)
cp -r Tier3_RaspberryPi_Robot/ros2_ws/src/mecanum_base ~/ros2_ws/src/

# 3. Script/cấu hình vận hành
cp -r Tier3_RaspberryPi_Robot/robot/* ~/robot/
chmod +x ~/robot/*.sh

# 4. Driver LiDAR upstream (bỏ qua nếu chỉ chạy base không cần LiDAR)
git clone https://github.com/Slamtec/sllidar_ros2.git ~/ros2_ws/src/sllidar_ros2

# 5. Cấu hình DDS mẫu — sửa interface/peer cho đúng mạng của bạn
cp Tier3_RaspberryPi_Robot/dds/cyclonedds.xml.example ~/dds/cyclonedds.xml
```

Build:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Kiểm tra launch đã đăng ký:

```bash
ros2 launch mecanum_base agv_base.launch.py --show-args
ros2 launch mecanum_base agv_slam.launch.py --show-args
ros2 launch mecanum_base agv_nav2.launch.py --show-args
```

### Biến môi trường / alias theo từng máy

Thêm vào `~/.bashrc` (đổi giá trị cho đúng máy của bạn):

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

export AGV_WS="$HOME/ros2_ws"
export AGV_ROBOT_DIR="$HOME/robot"
export AGV_ROBOT_CONFIG_DIR="$AGV_ROBOT_DIR/config"
export AGV_MAP_DIR="$AGV_WS/maps"

export AGV_SERIAL_DEV=/dev/esp32     # symlink udev, xem mục 4
export AGV_LIDAR_DEV=/dev/rplidar    # symlink udev, xem mục 4

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/dds/cyclonedds.xml"   # nếu dùng file cấu hình

export AGV_SCADA_HOST=127.0.0.1
export AGV_SCADA_PORT=8000
export AGV_MOBILE_HOST=0.0.0.0
```

| Biến | Mặc định | Ý nghĩa |
| --- | --- | --- |
| `AGV_WS` | `~/ros2_ws` | Workspace đã build |
| `AGV_ROBOT_DIR` | `~/robot` | Thư mục script + URDF |
| `AGV_ROBOT_CONFIG_DIR` | `$AGV_ROBOT_DIR/config` | `kinematics.yaml`, `slam_toolbox.yaml` |
| `AGV_MAP_DIR` | `~/ros2_ws/maps` | Map chính |
| `AGV_MAP_BACKUP_DIR` | `~/maps` | Map sao lưu |
| `AGV_SERIAL_DEV` | `/dev/esp32` | Serial ESP32 |
| `AGV_LIDAR_DEV` | `/dev/rplidar` | Serial LiDAR |
| `AGV_SCADA_HOST` | `127.0.0.1` | Bind SCADA (không auth) |
| `AGV_SCADA_PORT` | `8000` | Cổng SCADA |
| `AGV_MOBILE_HOST` | `0.0.0.0` | Bind gateway mobile (có PIN) |

---

## 4. DDS và udev (mẫu chung, tự chọn giá trị)

### CycloneDDS

`dds/cyclonedds.xml.example` là mẫu **không chứa IP/interface thật**. Sao chép
thành `~/dds/cyclonedds.xml` rồi tự bật:

- `<NetworkInterface name="..."/>` nếu máy có nhiều NIC (Wi-Fi/Ethernet/VPN).
- `<Peers>` chỉ khi mạng không có multicast; điền peer do bạn quản lý.

Nếu không cần cấu hình đặc biệt, có thể bỏ `CYCLONEDDS_URI` để dùng multicast
mặc định trên một interface.

### udev — symlink `/dev/esp32`, `/dev/rplidar`

Hai file `udev_rules/*.example` dùng placeholder cho `idVendor`, `idProduct` và
`serial`. **Số serial thiết bị không được commit.** Tự lấy giá trị:

```bash
udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial'
```

Sửa file mẫu, đổi `REPLACE_WITH_*`, rồi:

```bash
sudo cp udev_rules/99-agv-esp32.rules.example  /etc/udev/rules.d/99-agv-esp32.rules
sudo cp udev_rules/99-agv-rplidar.rules.example /etc/udev/rules.d/99-agv-rplidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Nếu không muốn dùng symlink, đặt `AGV_SERIAL_DEV`/`AGV_LIDAR_DEV` trực tiếp
(ví dụ `/dev/ttyUSB0`, `/dev/ttyUSB1`) và bỏ qua udev.

---

## 5. Chế độ chạy

> Nguyên tắc chung: **chỉ một nguồn `/cmd_vel` tại một thời điểm**.
> `start_mapping.sh` tự `pkill` stack cũ và tạo tmux mapping. `start_nav2.sh`
> chỉ `exec` Nav2 (không gamepad, không kill); hãy dừng chế độ đang chạy trước.

### 5.1 Manual (chỉ base + gamepad)

```bash
ros2 launch mecanum_base agv_base.launch.py
# terminal khác, sau khi base lên:
ros2 run mecanum_base teleop_gamepad
```

`agv_base.launch.py` mở URDF, `mecanum_base_node` (serial 115200) và EKF.
Tham số mặc định của base: `max_vx=0.50`, `max_vy=0.65`, `max_wz=2.0`,
`cmd_vel_timeout=0.35 s`, `counts_per_meter=5173.75`, `cpr=1320`.

### 5.2 SLAM mapping với tay cầm

```bash
ros2 launch mecanum_base agv_slam.launch.py
# terminal khác, sau khi SLAM lên:
ros2 run mecanum_base teleop_gamepad
```

Launcher `start_mapping.sh` cũ vẫn được giữ để tham khảo. Chỉ dùng trên Pi
chuyên dụng sau khi đọc script: nó dừng tiến trình trùng tên, có thể thử reset
USB và mở hai pane tmux. Các lệnh trên không làm những việc đó.

Lưu bản đồ khi xe đã dừng, ví dụ với tên `map_demo`:

```bash
~/robot/save_map.sh map_demo
```

`save_map.sh` gọi `nav2_map_server map_saver_cli` và ghi YAML+PGM vào
`$AGV_MAP_DIR`, sau đó copy sang `$AGV_MAP_BACKUP_DIR`. Không ghi đè tên đã có.

### 5.3 Nav2 (định vị + điều hướng)

```bash
# Dừng mapping/mobile/SCADA trước (một nguồn /cmd_vel):
~/robot/start_nav2.sh map_demo
```

`start_nav2.sh` chỉ chạy **một** stack Nav2 (`exec ros2 launch
mecanum_base agv_nav2.launch.py map:=<file>`): không mở gamepad, không tạo
tmux, không `pkill`/`sudo`/reset USB. Map phải tồn tại và có `image:` trỏ tới
file ảnh; thiếu/sai map sẽ báo lỗi và thoát, **không tự fallback** sang map
khác. `AGV_MAP_DIR`, `AGV_WS`, `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`,
`CYCLONEDDS_URI` được tôn trọng.

`agv_nav2.launch.py` gồm base + LiDAR + `nav2_bringup` với `nav2_params.yaml`
(AMCL omni, DWB, costmap 2 lớp). Giới hạn DWB mặc định:
`max_vel_x=0.18`, `max_vel_y=±0.06`, `max_vel_theta=0.28`, controller 10 Hz.

### 5.4 Gateway mobile (PIN + web UI)

```bash
~/robot/start_mobile_teleop.sh
# hoặc one-shot: khởi động lại gateway + stack mapping, giữ STOP:
~/robot/UI-AGV-MAPPING.sh
```

- PIN sinh tự động tại `~/.config/agv-mobile/pin` (mode 600). Xem PIN:
  `cat ~/.config/agv-mobile/pin`.
- Gateway có auth PIN, lease 1.0 s, watchdog lệnh 0.25 s, publish 25 Hz.
- Giới hạn lệnh: `hypot(vx,vy) ≤ 0.30 m/s`, `|wz| ≤ 0.45 rad/s`. Lệnh vượt bị
  từ chối; UI cũng clip trước khi gửi.
- Gateway phát hiện publisher `/cmd_vel` khác và **tự suppress** publisher của
  nó. Dù vậy, khi dùng mobile hãy tắt `teleop_gamepad`, SCADA test-drive,
  floor calibrator và Nav2 goal để tránh hai nguồn điều khiển.
- Bind `0.0.0.0` là **có chủ đích** để điện thoại truy cập; bảo vệ bằng PIN.
  Đổi `AGV_MOBILE_HOST=127.0.0.1` nếu chỉ dùng qua SSH tunnel.

### 5.5 SCADA (web ground station)

```bash
~/robot/start_scada_server.sh
# http://127.0.0.1:8000/
```

**Cảnh báo:** backend SCADA **không có lớp xác thực** và publish trực tiếp
`/cmd_vel`. Vì vậy launcher mặc định bind `127.0.0.1`; CORS cũng giới hạn
loopback. Muốn xem từ xa, dùng SSH tunnel, ví dụ:

```bash
ssh -L 8000:127.0.0.1:8000 <user>@<pi>
```

Chỉ đặt `AGV_SCADA_HOST=0.0.0.0` khi bạn hiểu rõ và đã có kiểm soát mạng.
SCADA tự tạo `agv_warehouse.db` và thư mục `maps/` khi chạy; các file này
không nằm trong repo.

### 5.6 Hiệu chuẩn trượt mặt sàn

```bash
~/robot/load_floor_profile.sh --list          # xem profile
~/robot/load_floor_profile.sh san_gym         # nạp vào kinematics.yaml
~/robot/calib_floor.sh san_moi                # hiệu chuẩn thông minh
~/robot/auto_floor_calib.sh san_moi           # hiệu chuẩn tự động
```

- `load_floor_profile.py` ghi nguyên tử vào `$AGV_ROBOT_CONFIG_DIR/kinematics.yaml`
  và cố gắng set param live vào `/mecanum_base_node` nếu node đang chạy.
- `calib_floor.sh` yêu cầu `/scan` đang có; `auto_floor_calib.sh` phát
  `/cmd_vel` để xe tiến/lùi/dạt. **Chỉ chạy khi xe đang STOP, bánh không bị
  kẹt, xung quanh trống và có người giám sát.**
- Bộ profile mẫu: `san_gach_men`, `san_gym`, `san_moi`.

---

## 6. Giới hạn runtime & an toàn

- Đây là **STOP phần mềm**. Không thay thế nút dừng khẩn cấp vật lý hay cắt
  nguồn động cơ.
- `mecanum_base_node` dừng bánh khi không nhận `/cmd_vel` trong
  `cmd_vel_timeout` (0.35 s). Gateway mobile có watchdog riêng 0.25 s và lease
  1.0 s; mất kết nối → STOP.
- **Không chạy đồng thời** mobile gateway, SCADA, `teleop_gamepad`, Nav2 goal
  và floor calibrator trên cùng `/cmd_vel`.
- `start_mapping.sh` dùng `pkill -9` và tạo tmux mapping. `start_nav2.sh` chỉ
  `exec` Nav2, không kill gì; dừng chế độ đang chạy trước khi đổi mode.
- Nav2 giới hạn tốc độ thấp hơn base; không nâng `max_vel_*` của DWB vượt giới
  hạn cơ khí đã hiệu chuẩn.
- Gateway mobile / SCADA dùng chung `ROS_DOMAIN_ID=42`; nếu đổi domain, đổi
  đồng bộ ở mọi shell và file cấu hình.
- Không có log/map/db đi kèm; chúng sinh ra lúc chạy. Không commit chúng.
- Tầng Pi không kèm systemd unit, driver vendor hay file build. Sketch `.ino`
  tương thích nằm ở [tầng ESP32](../Tier1_Windows_GroundStation/).

---

## 7. Kiểm thử tĩnh trong repo phát hành

Từ thư mục gốc repo:

```bash
python -m pytest tests -q                       # 67 test mobile R11
python -m pytest Tier3_RaspberryPi_Robot/robot/test_scada_launcher_bind.py -q
python -m pytest Tier3_RaspberryPi_Robot/robot/scada_backend/test_tmux_safety.py -q
( cd Tier3_RaspberryPi_Robot/robot && \
  python -m pytest test_floor_calib_math.py test_smart_floor_math.py \
                   test_auto_floor_calibrator.py -q )
# bun 1.4 yêu cầu tên file kiểu *_test/*.test; chạy bản sao từ thư mục gốc repo:
cp tests/test_control_input.mjs /tmp/control_input_test.mjs
bun test /tmp/control_input_test.mjs
```

Các test này **không** chạy ROS, không mở serial, không phát `/cmd_vel` và
không chứng minh hành vi trên xe thật.

---

## 8. Firmware trên xe

Firmware khớp với phần cứng này được phát hành riêng ở **Tier1**, file
`robot_wheel_calibration.ino`. Không dùng các biến thể Encoder YES CRC trong
`firmware/encoder/` cho cấu hình này.

---

## 9. Những gì không có trong snapshot

- Không có `.db`, bản đồ `.pgm/.yaml`, log, `__pycache__`, file build/install.
- Không có source vendor `sllidar_ros2`/`rf2o_laser_odometry` (cài upstream).
- Không có systemd unit, archive, hay tài liệu nội bộ có đường dẫn/IP riêng.
- Không có giá trị IP, serial thiết bị hay username cụ thể; mọi thứ là
  placeholder theo từng triển khai.

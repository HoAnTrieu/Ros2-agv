# SMART WAREHOUSE SCADA | AS/RS + MECANUM (V1–V3)

Ứng dụng **Python desktop chạy offline** dành cho đồ án kho thông minh: SCADA, thiết kế kho kéo-thả bằng click, xe AGV 4 bánh Mecanum, điều hướng A*, quản lý nhập/xuất hàng AS/RS, mô phỏng tay gắp X-Y-Z và báo cáo Excel/HTML.

**Quan trọng:** Phiên bản này hoàn toàn là **mô phỏng**. Không kết nối Raspberry Pi, ROS 2, Nav2 hay ESP32; không gửi lệnh tới AGV thật. Tầng tích hợp phần cứng là hướng phát triển V4. Thuật toán ở đây là A* 2D, không thay thế bộ điều khiển Nav2, costmap hoặc mô hình vật lý/Gazebo.

## 1. Cài đặt và chạy

Yêu cầu **Python 3.10–3.13 (64-bit)** và máy tính có màn hình desktop Windows / Ubuntu / macOS.

### Windows (PowerShell)

```powershell
cd scada/simulation   # từ thư mục gốc repo
py -3 -m venv .venv
.venv\Scripts\activate
python -m pip install -r requirements.txt
python main.py
```

Hoặc chạy `run_windows.bat` để tự tạo venv và cài thư viện, rồi mở ứng dụng.

### Ubuntu / Linux

```bash
cd scada/simulation   # từ thư mục gốc repo
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

Hoặc `bash run_linux.sh`. Nếu Linux báo thiếu plugin Qt **xcb**, cài thư viện giao diện Qt/X11 phù hợp bản Ubuntu rồi khởi động lại từ môi trường đồ họa. Không chạy GUI trên SSH terminal không có DISPLAY.

## 2. Các tab có trong ứng dụng

| Tab | Tính năng |
|---|---|
| **TỔNG QUAN** | SCADA realtime 2D, KPI kho, trạng thái AGV, vị trí, log |
| **THIẾT KẾ KHO** | Tạo lưới mới theo hàng/cột/mét mỗi ô, click đặt kệ, vật cản, trạm nhập/xuất, HOME, gán/xóa hàng, xuất ảnh PNG |
| **MÔ PHỎNG MECANUM** | A* có vùng an toàn, điều khiển W/A/S/D và Q/E, jog bấm giữ, encoder ticks, odometry, giới hạn gia tốc và tốc độ bánh |
| **AS/RS & NHIỆM VỤ** | Nhập / xuất theo SKU, chọn ô kho có tuyến đường hợp lệ ngắn nhất, đặt trước ô, hàng đợi FIFO, mô phỏng X-Y-Z, cập nhật tồn kho sau khi hoàn thành |
| **BÁO CÁO** | Bảng tồn kho, nhiệm vụ, nhật ký, xuất Excel (.xlsx) hoặc HTML (.html) |
| **CẤU HÌNH & FILE** | Sửa thông số động học, động cơ và encoder, lưu/mở dự án JSON |

### Sử dụng nhanh

1. Mở ứng dụng, kho mẫu có 36 ô kệ và 9 kiện hàng mẫu (dữ liệu mô phỏng).
2. Vào **THIẾT KẾ KHO**: có thể tạo ma trận mới theo số hàng/cột/độ phân giải; chọn công cụ rồi click để đặt kệ, vật cản, trạm INBOUND / OUTBOUND / HOME; click **Chọn ô** để xem nội dung.
3. Vào **MÔ PHỎNG MECANUM**: bật GOTO, click một ô sàn hợp lệ. Đường A* đứt nét xuất hiện; AGV di chuyển với giới hạn tốc độ/gia tốc. Để jog, click lên bản đồ lấy focus rồi nhấn giữ W/A/S/D/Q/E, hoặc dùng nút jog bên phải.
4. Vào **AS/RS & NHIỆM VỤ**: chọn INBOUND, nhập SKU, tên và số lượng, nhấn **THÊM NHIỆM VỤ**. Lệnh được xếp hàng, AGV đi đến trạm nhập, hiệu ứng lấy hàng X-Y-Z, đi tới ô kệ, hiệu ứng đặt hàng rồi cập nhật tồn kho. Chọn OUTBOUND và SKU đang có để thực hiện ngược lại.
5. Vào **BÁO CÁO** để lưu Excel/HTML, hoặc **CẤU HÌNH & FILE** để lưu JSON.

### Quy trình logic AS/RS

`QUEUED → MOVING_PICKUP → PICKUP_XYZ → MOVING_DROPOFF → DROPOFF_XYZ → DONE`

- INBOUND: **trạm nhập → vị trí tiếp cận kệ**; chỉ ghi SKU lên kệ khi đã mô phỏng xong đặt hàng.
- OUTBOUND: **vị trí tiếp cận kệ → trạm xuất**; chỉ xóa SKU trên kệ khi tác vụ kết thúc.
- Ô kệ được **reserve ngay khi tạo nhiệm vụ**, tránh ghi đè giữa các lệnh. Không cho sửa ô đã reserve. Cancel trước khi xong sẽ nhả reservation và không thay đổi hàng hóa.
- Chỉ chọn kệ có vị trí tiếp cận hợp lệ trên bản đồ A*; không di chuyển robot vào trong hình chữ nhật kệ.
- Khi map thay đổi có thể thử tính lại tuyến; nếu đích không còn đường, robot dừng. Tính năng tránh vật cản ở đây dựa vào **bản đồ lưới đã biết**, không phát hiện vật cản mới bằng sensor.
- Tay gắp X-Y-Z là **animation logic**, không kiểm chứng tải, kích thước kẹp hoặc động học trục thật.

## 3. Các thông số xe AGV của nhóm (mặc định)

| Thông số | Giá trị |
|---|---|
| Bán kính hiệu dụng / danh định | **0.0394 m / 0.040 m** |
| Nửa wheelbase `a` / nửa track `b` | **0.080 m / 0.095 m** |
| Tổng `a + b` | **0.175 m** |
| Gear ratio | **30:1** |
| Encoder | **11 PPR × 4 × 30 = 1320 CPR trục bánh** |
| Encoder hiệu chuẩn | **5173.75 ticks/m** |
| Hệ số trượt tham chiếu | **0.98508** |
| Max wheel (base / nav) | **17.77 / 9.55 rad/s** |
| `vx_max` / `vy_max` | **0.18 / 0.10 m/s** (ràng buộc dùng trong ví dụ tính wheel/nav) |
| `wz_max` nav / base | **0.55 / 2.00 rad/s** |
| `ax` / `ay` / `alpha_z` | **0.35 / 0.35 m/s²; 0.80 rad/s²** |
| Thân xe | **0.28 × 0.23 × 0.07 m; 2.5 kg** |
| Chu kỳ mô phỏng `dt` | **0.05 s** |
| Chu kỳ UART / base / EKF / Nav2 (tham chiếu) | **0.05 / 0.04 / 0.0333 / 0.10 s** |
| DWB prediction horizon (tham chiếu) | **1.5 s** |
| Độ trượt mô phỏng (có thể chỉnh) | **1.5%** |

**Lưu ý về ticks/m:** CPR lý thuyết theo bánh `1320`, còn `5173.75 ticks/m` là hệ số đo thực tế người dùng cung cấp. Chúng được giữ **độc lập** vì việc chỉ nhân hệ số 0.98508 với `1320/(2π×0.0394)` không cho ra chính xác 5173.75; phần mềm không giả định hai số này là tương đương.

**Quy ước bánh và tọa độ:** `FL` trước trái, `FR` trước phải, `RL` sau trái, `RR` sau phải. Trục robot X hướng trước, Y hướng trái, yaw tăng ngược chiều kim đồng hồ. Trên bản đồ, trục Y thế giới tăng từ dưới lên. Khi mô phỏng Mecanum, tốc độ mỗi bánh tính bằng:

```text
k = a + b
FL = (Vx - Vy - k*Wz) / r
FR = (Vx + Vy + k*Wz) / r
RL = (Vx + Vy - k*Wz) / r
RR = (Vx - Vy + k*Wz) / r
```

Vận tốc yêu cầu được kẹp theo `vx_max`, `vy_max`, `wz_max`, gia tốc giới hạn; tiếp tục scale đồng đều bốn bánh để không vượt `wheel_max_nav` khi phối hợp chuyển động. Pose mô phỏng có độ trượt cấu hình; odometry tích phân độc lập từ các tick encoder lượng tử hóa. Đây là xấp xỉ động học, không phải mô hình lực và ma sát đầy đủ.

## 4. Thuật toán kho và giới hạn

- **A\*** 8 hướng trên ma trận; di chuyển chéo bị chặn nếu cắt góc. Kiểm tra vùng thân xe bằng vòng tròn ngoại tiếp và khoảng an toàn, nên có thể bảo thủ đối với góc hẹp.
- **Chọn ô tối ưu trong V3:** lọc ô rỗng (nhập) hoặc đúng SKU (xuất), chưa reserve, có điểm tiếp cận và đường A*. Xếp hạng theo **chiều dài đường đi** từ trạm tương ứng đến điểm tiếp cận kệ. Đây là tối ưu **một tiêu chí**, chưa phải tối ưu đa mục tiêu quãng đường–năng lượng–thời gian.
- **Mô phỏng:** chạy mô hình 2D holonomic, không có tải trọng nâng, giới hạn motor điện, xung đột đa AGV, động học X-Y-Z thực, dữ liệu pin, localization EKF thực, ROS 2/ Nav2.
- **Thời gian báo cáo:** `simulated_seconds` là thời gian trong mô phỏng, không phải stopwatch thời gian thực. Thời gian tạo và hoàn thành là thời gian hệ điều hành.
- **Xử lý khôi phục:** lưu JSON khi có job dang dở; khi mở lại sẽ hủy job đó và bỏ toàn bộ reservation, tránh tự ý giả định hàng đã đến vị trí cuối cùng.

## 5. Kiểm thử không cần GUI

```bash
python -m unittest discover -s tests -v
```

Các bài test: thông số xe, công thức động học thuận/nghịch, A*, vùng va chạm, reservation, nhập/xuất thành công, save/load, export Excel + HTML.

## 6. Cấu trúc source

```text
scada/simulation/
├── main.py
├── requirements.txt
├── run_windows.bat
├── run_linux.sh
├── README.md
├── warehouse_scada/
│   ├── __init__.py
│   ├── core.py       # Warehouse, robot, A*, Job, Simulation
│   ├── gui.py        # Giao diện Qt/SCADA và MapCanvas
│   └── reports.py    # Xuất Excel và HTML
├── examples/
│   └── demo_completed_project.json
└── tests/
    └── test_core.py
```

## 7. Dữ liệu mẫu đi kèm

Thư mục `examples/` chứa:

- `demo_completed_project.json`: dự án mẫu với nhiệm vụ nhập SKU-DEMO và xuất SKU-DEMO đã hoàn thành.

Báo cáo `demo_report.xlsx` / `demo_report.html` không lưu sẵn trong source; tạo lại bằng chức năng **BÁO CÁO** của ứng dụng.

**Ghi chú kiểm thử:** kiểm thử logic tự động và kiểm tra cú pháp Python đã được thực hiện. Trong môi trường tạo bộ mã nguồn không có gói PySide6 và không truy cập được nguồn tải PyPI để cài bổ sung, vì vậy giao diện Qt chưa được xác minh bằng cách mở cửa sổ trực tiếp ở môi trường này. Nếu máy của bạn báo lỗi giao diện, hãy gửi traceback để đối chiếu theo hệ điều hành/Python/PySide6 cụ thể.

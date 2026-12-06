# Nguồn gốc bản khôi phục

## Cách chọn phiên bản

| Nguồn gốc | Kết quả |
| --- | --- |
| `THE_3_DAY_SOURCE/AGV_MECANUM_PACKAGE` | Cơ sở cho ba tầng triển khai. `mecanum_base` trong workspace là bản ROS 2 dùng khi build; bản sao trong `robot/scripts` và `REAL SOURCE/raspi-ssh` không dùng để triển khai. |
| `Encoder YES` | Các công cụ và firmware thử nghiệm cho xe đã bổ sung encoder. Không suy ra rằng mọi sketch trong thư mục này đều tương thích với ROS 2. |
| `AGV_MECANUM_PACKAGE/Tier1_Windows_GroundStation/Firmware_and_Tools/ESP32_Firmware/robot_wheel_calibration` | Sketch trong gói triển khai dùng giao thức CSV `MOTORS`/`TELEM` khớp với ROS 2. Đây là kết luận từ mã nguồn, không xác nhận sketch đang nạp trên một bo cụ thể. |
| `4banhKOencoder` | Bản thế hệ trước, lưu để tham khảo; không dùng số PWM của bản này làm số xung encoder. |
| `raspberry_ups_monitor` và `1dot3inchOled-bzzzer-ups` | Hợp nhất về một bản nguồn monitor; không kèm thư viện OLED đã chép từ bên ngoài. |
| `SmartWarehouse_SCADA_V1_V2_V3/SmartWarehouse_SCADA` | Ứng dụng mô phỏng kho độc lập, không phải SCADA kết nối Pi. |
| `SENIOR_REPORT_UNDERSTAND` | Tư liệu tham khảo khóa trước, không đưa báo cáo hoặc ảnh trích xuất vào bản công khai khi chưa rõ quyền phân phối. |

Không đưa khóa SSH, thông tin kết nối riêng, cơ sở dữ liệu vận hành, bản đồ hiện trường, nhật ký, môi trường tải sẵn hay firmware đã biên dịch vào bản phát hành. File `LICENSE` của repo được giữ lại; việc thêm mã vào cây không tự động cấp quyền cho tài liệu hay mã của bên thứ ba.

## Kiểm kê gói bàn giao bằng REA

Hai tệp ZIP lưu cục bộ được kiểm kê bằng REA CLI 6.7.0 (`inspect-artifact`). Tệp ZIP và hồ sơ gốc không phát hành kèm mã.

| Gói | SHA-256 | Evidence ID |
| --- | --- | --- |
| `UI-AGV-MAPPING-SOURCE.zip` | `8e3cb073531a0891b5d66a799bd30acde634a9508df8c905c70502b0accf9818` | `ev_ab638636ea0e1316131aaf5d79e8a04882e7e83c14beb3b74a1ec9f7d9058fdc` |
| `AGV_MECANUM_PACKAGE.zip` | `6047f1221868472d2731317b503045d3fefc459ddbb4e65c0a0fd4b5fdf987fe` | `ev_25c8f14d8ce1d534a2b8ba3d6f88ffa7f11ab8dd249e4dc68386704b053b3799` |

Gói tổng có cả sketch và các tệp `.bin`/`.elf` trong `build/`; bản phát hành chọn mã nguồn. Đây là đối chiếu tĩnh danh mục thành phần và mã đọc được, không chạy gói, không nạp firmware và không xác minh phần cứng.

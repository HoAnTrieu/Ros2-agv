# Bàn giao: màn hình UPS Raspberry Pi 1,3 inch và còi cảnh báo

Tài liệu cho Ubuntu 22.04 (Python 3.10) trên Raspberry Pi. Khi bàn giao, thư mục nguồn **`hardware/ups-monitor`** phải chứa thư mục Python `raspberry_ups_monitor/` (gồm `app.py`, `core.py`, `ui.py`, các bài kiểm thử, `ups-monitor.service`, `ups-mute` và README này). Chạy lệnh cài đặt từ thư mục `hardware/ups-monitor`. Nếu đổi cấu trúc bàn giao, chỉnh đường dẫn nguồn trong lệnh `cp` tương ứng. Đường dẫn cài đặt trên Pi luôn là `/opt/ups-monitor/raspberry_ups_monitor/` để khớp unit systemd.

Chương trình chỉ đọc INA219 ở I²C `0x42` và ghi ảnh ra OLED 128×64 ở `0x3c`. Mặc định dùng SH1106 (màn hình 1,3 inch thường gặp); SSD1306 chọn bằng `--oled ssd1306`. Hiển thị điện áp, dòng điện (A), % ước tính, nhiệt độ CPU và % RAM. **Chưa được kiểm chứng trên thiết bị thật**: các bài kiểm thử sử dụng thiết bị giả; người lắp đặt phải tự kiểm tra phần cứng. Không có kết nối mạng, gửi dữ liệu ra ngoài, tắt máy tự động hay điều khiển nguồn. **Còi tắt mặc định**.

## 1. Kiểm tra an toàn trước khi cài

1. Đối chiếu sơ đồ đúng phiên bản mạch, cực nguồn, điện áp tối đa, địa chỉ I²C, GND chung và dây nối. Mã giả định INA219 kiểu Waveshare: thanh ghi cấu hình `0x3eef`, hiệu chuẩn `0x1000`, điện trở shunt **0,1 Ω**. Điện áp bus tính `(raw >> 3) × 0,004 V`; dòng điện tính điện áp shunt có dấu / 0,1 Ω. **Đo bằng đồng hồ để xác nhận điện áp bus INA219 chính là điện áp pin 2 cell**, không phải ngõ ra ổn áp 5 V. Nếu không đúng, **không tin % pin và ngưỡng cảnh báo**; cần điều chỉnh thiết kế đo trước khi triển khai.
2. % pin là ước lượng tuyến tính từ 6,0 V (0%) đến 8,4 V (100%), có làm mượt; không phải fuel gauge, sai lệch theo tải và loại pin. Ngưỡng thông báo ở ≤70%: hai xung ngắn cách nhau 0,5 giây, chỉ một lần cho mỗi lần vào ngưỡng. Cảnh báo khẩn ở ≤50%: hai xung ngắn và xung thứ ba dài hơn, lặp lại mỗi 10 giây khi bật còi và chưa mute; đây là **mẫu xung**, không phải tiếng hú đổi tần số. Còi thụ động dùng âm cố định 2 kHz trong các xung. Phục hồi mute tại lần đo hợp lệ ≥55%. Lịch phát không chặn vòng đọc nhưng vòng đọc rất chậm có thể bỏ lỡ xung; không giữ còi bật kéo dài. Không thay cho mạch bảo vệ pin.
3. **Không bật còi trước khi tự kiểm chứng bằng mắt/đồng hồ: chân GPIO18, loại còi, dòng tiêu thụ, cực tính, mass chung và mạch kích.** GPIO18 chỉ có logic 3,3 V; không được kéo còi dòng lớn trực tiếp: cần transistor/driver và bảo vệ đúng loại. `--buzzer active` xuất mức HIGH theo xung cho còi chủ động qua driver; `--buzzer passive` xuất PWM 2 kHz, duty 50% theo xung cho piezo thụ động qua driver. Chọn sai có thể làm hỏng Pi. Không bật chỉ để thử phần mềm.

## 2. Chuẩn bị Ubuntu 22.04

Bật I²C theo cấu hình firmware của bản Ubuntu/Raspberry Pi đang dùng rồi khởi động lại nếu cần. Kiểm tra bus và hai địa chỉ **trước khi bật service**; không chạy `i2cdetect` đồng thời với service. Các thao tác quét I²C **không chứng minh an toàn điện hoặc đúng điểm đo**.

```sh
sudo apt update
sudo apt install -y python3-venv python3-pip i2c-tools
ls -l /dev/i2c-1
sudo i2cdetect -y 1
# Trên bus mong đợi có 0x42 (INA219) và 0x3c (OLED).
```

## 3. Cài ứng dụng và service

Từ thư mục **`hardware/ups-monitor`**:

```sh
sudo install -d -m 0755 /opt/ups-monitor/raspberry_ups_monitor
sudo cp -r raspberry_ups_monitor/. /opt/ups-monitor/raspberry_ups_monitor/
sudo chown -R root:root /opt/ups-monitor/raspberry_ups_monitor
sudo python3 -m venv /opt/ups-monitor/.venv
sudo /opt/ups-monitor/.venv/bin/python -m pip install smbus2 luma.oled Pillow
# Chỉ cài thêm nếu ĐÃ kiểm tra vật lý và sẽ bật còi:
# sudo /opt/ups-monitor/.venv/bin/python -m pip install gpiozero lgpio
sudo useradd --system --home-dir /nonexistent --shell /usr/sbin/nologin --user-group upsmon
sudo usermod -aG dialout upsmon
sudo install -m 0644 /opt/ups-monitor/raspberry_ups_monitor/ups-monitor.service /etc/systemd/system/ups-monitor.service
# Unit gốc dùng nhóm i2c; Ubuntu ví dụ này dùng dialout: override nhóm service.
# Nếu /dev/i2c-1 thuộc nhóm khác, thay dialout theo kết quả ls -l /dev/i2c-1.
sudo install -d -m 0755 /etc/systemd/system/ups-monitor.service.d
printf '%s\n' '[Service]' 'SupplementaryGroups=' 'SupplementaryGroups=dialout' | sudo tee /etc/systemd/system/ups-monitor.service.d/i2c-group.conf >/dev/null
sudo install -d -m 0755 /usr/local/libexec
sudo install -m 0755 /opt/ups-monitor/raspberry_ups_monitor/ups-mute /usr/local/libexec/ups-mute
# File sudoers dưới đây CHỈ cho phép helper cố định chạy dưới upsmon, không cấp quyền root.
printf '%s\n' 'Cmnd_Alias UPS_MUTE = /usr/local/libexec/ups-mute' '%sudo ALL=(upsmon) NOPASSWD: UPS_MUTE' | sudo tee /etc/sudoers.d/ups-monitor-mute >/dev/null
sudo chmod 0440 /etc/sudoers.d/ups-monitor-mute
sudo visudo -cf /etc/sudoers.d/ups-monitor-mute
# Wrapper ngắn cho người dùng thường (sudo vẫn kiểm soát quyền theo sudoers):
printf '%s\n' '#!/bin/sh' 'exec sudo -u upsmon /usr/local/libexec/ups-mute "$@"' | sudo tee /usr/local/bin/ups-mute >/dev/null
sudo chown root:root /usr/local/bin/ups-mute /usr/local/libexec/ups-mute /etc/sudoers.d/ups-monitor-mute
sudo chmod 0755 /usr/local/bin/ups-mute
sudo systemctl daemon-reload
sudo systemctl enable --now ups-monitor.service
sudo systemctl status ups-monitor.service
sudo journalctl -u ups-monitor.service -f
```

Kiểm tra quyền thực tế bằng `ls -l /dev/i2c-1 /dev/gpiomem`: **trên Ubuntu `/dev/i2c-1` có thể thuộc nhóm `dialout`, không phải `i2c`**. Unit gốc trong gói khai báo nhóm `i2c`; drop-in ở trên xóa giá trị cũ và áp dụng `dialout`. Nếu image dùng nhóm khác, sửa `SupplementaryGroups=` trong drop-in thành đúng nhóm thật (ví dụ `i2c`) và sửa `usermod -aG` cho người chạy thủ công; kiểm tra quyền trước khi khởi động. Tài khoản `upsmon` phải đọc/ghi được `/dev/i2c-1`; khi bật còi mới kiểm tra thêm quyền GPIO của pin factory (`lgpio` hoặc backend phù hợp với Pi/Ubuntu). Nếu quyền không phù hợp, chỉnh quy tắc udev/nhóm tại máy; **không chạy service dưới root**. Giữ thư mục mã và venv thuộc root, không cấp quyền ghi cho `upsmon`. Unit chạy bằng user riêng, chỉ bổ sung nhóm I²C tương ứng; `RuntimeDirectory=ups-monitor` tạo `/run/ups-monitor` riêng cho user và dọn lúc dừng; `ProtectSystem=strict`, `ProtectHome=yes`, `NoNewPrivileges=yes`. Không yêu cầu mở cổng mạng. Giới hạn sudoers ở trên cho phép **chỉ người thuộc nhóm `sudo`** gọi helper dưới user `upsmon`; muốn cho người khác sử dụng, cấp quyền phù hợp riêng theo chính sách máy, không mở rộng helper thành root. Nếu không muốn NOPASSWD, bỏ dòng sudoers và wrapper vẫn hỏi mật khẩu qua sudo theo chính sách địa phương. Nếu `visudo -cf` báo lỗi, **dừng và sửa trước khi tiếp tục**.

## 4. Vận hành, màn hình và lỗi

```sh
sudo systemctl stop ups-monitor.service
# Chạy thử thủ công với tài khoản có quyền I²C (sau khi đã dừng service):
cd /opt/ups-monitor
sudo -u upsmon /opt/ups-monitor/.venv/bin/python -m raspberry_ups_monitor.app --oled sh1106
# Ctrl+C để dừng. OLED SSD1306: thay thành --oled ssd1306.
sudo systemctl start ups-monitor.service
sudo journalctl -u ups-monitor.service -n 100 --no-pager
```

Core (`core.py`) giải mã thanh ghi bus/shunt, kiểm tra cờ `CNVR` (hoàn tất chuyển đổi) và `OVF` (tràn), làm mượt và quản lý trạng thái cảnh báo. UI (`ui.py`) vẽ ảnh bằng Pillow, nhận dòng tính bằng **ampe**. `app.py` nối các API này với smbus2/luma.oled. `CNVR=0` tạm thời: thử lại tối đa hai lần, nghỉ 70 ms giữa các lần để chờ phép đo lấy trung bình của cấu hình `0x3eef`; liên tục chưa sẵn sàng hoặc `OVF=1` thì không dùng kết quả. Nếu I²C lỗi, màn hình báo `READ ERROR`, bỏ mọi giá trị điện áp/dòng/% cũ và tắt âm thanh; lần đọc thành công sau lỗi khởi tạo lại bộ làm mượt. CPU/RAM lấy từ `/sys/class/thermal/thermal_zone0/temp` và `/proc/meminfo`; từng giá trị lỗi hiển thị `--`. OLED mất kết nối được ghi log và thử kết nối lại ở vòng sau. Đây là hành vi phần mềm, **không thay thế việc đo kiểm bằng phần cứng**.

## 5. Tắt còi khi cảnh báo khẩn

```sh
ups-mute
# Hoặc không dùng wrapper: sudo -u upsmon /usr/local/libexec/ups-mute
```

Lệnh ngắn `ups-mute` là wrapper chỉ gọi `sudo -u upsmon /usr/local/libexec/ups-mute`, không chạy Python helper dưới root; helper chỉ tạo file yêu cầu `/run/ups-monitor/mute` (mode 0600, thuộc service user). Service lấy và xóa ở vòng kế tiếp; ngoài trạng thái khẩn thì yêu cầu không có hiệu lực. Khi mute, âm khẩn dừng đến khi có phép đọc **hợp lệ** đạt ≥55%; khi lại xuống ≤50% có thể báo lại. Dòng chữ **CHARGE NOW vẫn hiện** khi còn trạng thái khẩn hợp lệ, kể cả lúc mute; lỗi cảm biến hiển thị `READ ERROR` thay vì cảnh báo pin từ dữ liệu cũ. Không can thiệp bảo vệ pin. Chỉ cấp quyền chạy lệnh này cho người vận hành được phép. Nếu đổi `--mute-file`, phải sửa helper tương ứng để cùng đường dẫn.

## 6. Bật còi (chỉ sau khi xác minh thực tế)

Sau khi kiểm tra mạch và backend GPIO, cài `gpiozero lgpio` như mục 3. Nếu backend yêu cầu nhóm `gpio`, kiểm tra ownership/udev của thiết bị rồi tạo nhóm (`sudo groupadd -f gpio`) và thêm `SupplementaryGroups=dialout gpio` trong drop-in (thay `dialout` bằng nhóm sở hữu I²C thực tế). Chạy `sudo systemctl edit ups-monitor.service` và nhập ví dụ **cho còi chủ động đã kiểm tra qua driver**:

```ini
[Service]
SupplementaryGroups=dialout gpio
ExecStart=
ExecStart=/opt/ups-monitor/.venv/bin/python -m raspberry_ups_monitor.app --oled sh1106 --buzzer active
```

Với còi thụ động phù hợp, thay `active` thành `passive`. Nếu backend không dùng nhóm `gpio`, chỉ giữ nhóm cần thiết (không cấp quyền rộng không cần thiết). Áp dụng bằng `sudo systemctl daemon-reload && sudo systemctl restart ups-monitor.service`. Muốn trở lại an toàn: bỏ drop-in cấu hình còi và restart; mặc định **không tạo chân GPIO hoặc import gpiozero**. Tham số thêm: `--i2c-bus N` (mặc định 1), `--interval SECONDS` (mặc định 0,25, phải >0), `--oled sh1106|ssd1306`. Không cấu hình hành động tắt máy/remote.

## 7. Kiểm thử và checklist bàn giao

```sh
cd /opt/ups-monitor
/opt/ups-monitor/.venv/bin/python -m unittest discover -s raspberry_ups_monitor -p 'test_*.py'
sudo systemctl restart ups-monitor.service
sudo systemctl status ups-monitor.service
```

- [ ] Xác nhận đúng cấu trúc thư mục, phiên bản Python, cài dependency, quyền user và hai địa chỉ I²C.
- [ ] Đo điện áp bus **thực tế** so với pin (không phải 5 V ổn áp), xác nhận shunt 0,1 Ω, cực dòng và giới hạn pin; nếu không khớp thì chưa nghiệm thu ngưỡng %.
- [ ] Xác nhận màn hình đúng controller và hiển thị nhiệt độ CPU/RAM; thử rút I²C **chỉ nếu an toàn cho thiết bị**, xác nhận `READ ERROR` và hồi phục.
- [ ] Giữ còi **off** nếu chưa kiểm chứng mạch kích/dòng và quyền GPIO; nếu bật, nghiệm thu riêng cả cảnh báo/mute trong điều kiện an toàn.
- [ ] Ghi nhận chưa có thử nghiệm hiện trường; người vận hành chịu trách nhiệm quan sát và bảo vệ pin độc lập.

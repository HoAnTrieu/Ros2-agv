# Sơ đồ logic code — AGV Mobile R11

Mermaid nguồn để chèn/sửa trong báo cáo. Đây là mô hình logic từ code, không phải trace thời gian đo thực tế. Xem [chỉ mục mã nguồn](../../../README.md#-đọc-mã-nguồn) để đối chiếu.

## 1. Kiến trúc và quyền sở hữu dữ liệu

```mermaid
flowchart LR
  User[Người vận hành] --> UI[Browser: HTML / CSS / app.js]
  Pad[Tay cầm USB/OTG trên điện thoại] --> Input[control_input.js: validate + scale]
  UI --> Input
  Input --> UI
  UI <-->|HTTP status + WS command/ACK| API[FastAPI server.py]
  API --> Lease[LeaseController: owner / STOP / epoch / seq / timeout]
  Lease -->|active command hoặc zero| ROS[MobileRosBridge]
  ROS -->|Twist /cmd_vel nếu an toàn| Stack[Managed ROS stack]
  Stack -->|filtered odom / map / TF| ROS
  ROS -->|health loss| Lease
  API --> PM[ProcessManager: managed tmux lifecycle]
  PM -->|manual / mapping / idle| Stack
  API --> Maps[MapStore + Nav2 map_saver_cli]
  Stack -->|OccupancyGrid qua ROS| Maps
  Maps --> Files[YAML + PGM: primary maps]
  API --> Profiles[ControllerProfiles]
  Profiles --> JSON[controller-profiles.json trên Pi]
  UI --> Local[localStorage: speed + mappings]
  API --> Media[MobileCamera / AudioRecorder]
  Media --> HW[Camera + ALSA mic trên robot]
```

## 2. Từ đăng nhập tới chuyển động

```mermaid
flowchart TD
  A[Mở root URL] --> B[PIN đúng / session]
  B --> C[Chiếm lease: STOP + epoch mới]
  C --> D[Chọn manual hoặc mapping khi STOP]
  D --> E[Managed process + ROS + fresh odom + không competing]
  E --> F{Stack ready?}
  F -->|Không| G[Giữ STOP, hiển thị trạng thái]
  G --> E
  F -->|Có| H[Người dùng bấm MỞ KHÓA]
  H --> I{Owner + ready; gamepad neutral nếu dùng?}
  I -->|Không| G
  I -->|Có| J[Resume: zero baseline + epoch mới]
  J --> K[Touch hoặc Gamepad tạo intent]
  K --> L[Validate / deadzone / limits / planar clip]
  L --> M[WS: vx vy wz seq epoch ticket]
  M --> N{Server gates đều đạt?}
  N -->|Không| O[Reject/discard; watchdog vẫn độc lập]
  N -->|Có| P[Cập nhật active command + timestamps]
  P --> Q{ROS publish gate an toàn?}
  Q -->|Có| R[Publish Twist danh nghĩa 25Hz]
  Q -->|Không, không competing| S[Publish zero]
  Q -->|Có competing| T[Suppress publisher của gateway]
```

## 3. Safety state machine

```mermaid
stateDiagram-v2
  [*] --> STOPPED: startup
  STOPPED --> STOPPED: acquire lease / change mode / reconnect
  STOPPED --> ARMED_ZERO: explicit resume + owner + ready
  ARMED_ZERO --> MOVING: accepted nonzero command
  MOVING --> ARMED_ZERO: accepted neutral command
  MOVING --> STOPPED: active command timeout >250ms
  ARMED_ZERO --> STOPPED: lease timeout / STOP / health loss
  MOVING --> STOPPED: lease timeout / STOP / health loss
  ARMED_ZERO --> STOPPED: control owner socket disconnected
  MOVING --> STOPPED: control owner socket disconnected
```

`ARMED_ZERO`/`MOVING` là trạng thái khái niệm để viết báo cáo, không phải enum nguyên văn trong code. Code dùng `_is_stopped`, `_cmd_active` và vector command. Epoch tăng ở STOP/resume/lease acquisition hoặc health/timeout phù hợp; reconnect không tự resume.

## 4. Sequence command và watchdog

```mermaid
sequenceDiagram
  participant B as Browser app.js
  participant S as server.py WS
  participant L as LeaseController
  participant R as ROS worker
  participant V as ROS /cmd_vel
  S-->>B: snapshot + epoch + server ticket
  B->>B: đọc input và giới hạn trục (nominal 50ms)
  B->>S: vx,vy,wz,seq,epoch,ticket
  S->>S: ticket còn hạn 500ms?
  alt ticket cũ hoặc thiếu
    S-->>B: discarded (không renew command)
  else ticket hợp lệ
    S->>L: accept_cmd(...)
    L->>L: epoch / lease / STOP / ready / seq / finite / bounds
    L-->>S: accepted hoặc rejected
    S-->>B: ACK + snapshot
  end
  loop nominal 25Hz, độc lập browser
    R->>L: get_active_command()
    L->>L: kiểm tra lease expiry và active-command timeout
    L-->>R: command fresh hoặc zero
    R->>R: readiness / competing publisher gate
    R->>V: Twist, zero hoặc suppress theo gate
  end
```

## 5. Lưu map không ghi đè

```mermaid
flowchart TD
  A[Nhập tên map, bấm Lưu] --> B[Chờ STOP request hoàn tất]
  B --> C[POST maps]
  C --> D{Auth + owner + STOP + mapping + map age <=5s + lock?}
  D -->|Không| E[Error, không xuất file]
  D -->|Có| F[Normalize tên NFC; validate và dò trùng hai thư mục]
  F --> G{Tên an toàn và chưa dùng?}
  G -->|Không| E
  G -->|Có| H[Nav2 map saver vào staging cùng filesystem]
  H --> I{Saver và YAML/PGM hợp lệ?}
  I -->|Không| J[Dọn staging; giữ nguyên map cũ]
  I -->|Có| K[Image reference đổi sang tên mới]
  K --> L[Exclusive hardlink PGM trước, YAML sau]
  L --> M{Publish thành công?}
  M -->|Không| N[Rollback chỉ file vừa tạo, báo lỗi]
  M -->|Có| O[Refresh danh sách, giữ STOP]
```

## 6. Quét lại phiên chưa lưu

```mermaid
sequenceDiagram
  participant U as Người dùng
  participant B as Browser map panel
  participant A as API /maps/reset
  participant P as Managed process + ROS bridge
  participant F as Saved map files
  U->>B: Quét mới
  B-->>U: Xác nhận mất phiên chưa lưu
  alt Hủy
    U->>B: Hủy
    B-->>U: Không reset
  else Đồng ý
    U->>B: Xác nhận
    B->>B: clear image generation / pose / map
    B->>A: sau STOP, POST confirm:true
    A->>A: owner + mapping + STOP + shared lock
    A->>P: barrier, clear cache/readiness, restart mapping
    Note over F: Không xóa hay ghi đè saved maps
    A-->>B: initiated + epoch
    P-->>B: fresh status/map qua API sau đó
    B-->>U: Chờ ready, vẫn STOP; không auto resume
  end
```

## 7. Gamepad mapping và persistence

```mermaid
flowchart TD
  A[navigator.getGamepads] --> B{Device + mapping hợp lệ?}
  B -->|Standard hoặc Custom đã lưu| C[Đọc axes/RT/B]
  B -->|Mapping trống| D[Giữ STOP, mở hướng dẫn capture]
  D --> E[Neutral → trục X → trục Y → yaw → RT → B → neutral]
  E --> F{Validation đúng device/index/sign/range?}
  F -->|Không| D
  F -->|Có| G[localStorage mapping]
  G --> H[PUT controller-profiles khi owner + STOP]
  H --> I[Pi temp + fsync + replace JSON]
  I --> J[GET profiles khi browser cần restore]
  J --> C
  C --> K{Neutral trước resume, RT ga, B ưu tiên STOP}
  K --> L[scaleIntent, planar clipping, WS command]
```

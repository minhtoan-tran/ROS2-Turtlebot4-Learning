# ROS2-Turtlebot4-Learning

Kho lưu trữ tài liệu kỹ thuật, cấu hình, mã nguồn và kết quả thực nghiệm **ROS 2 Jazzy** trên nền tảng **TurtleBot 4 Standard**, được tổ chức và cập nhật theo từng ngày làm việc, phục vụ nghiên cứu điều hướng và điều phối đa robot.

---

## Thứ tự đọc tài liệu đề xuất

Để nắm trọn hệ thống từ phần cứng, hạ tầng mạng cho tới lập trình điều hướng tự động:

1. **Nền tảng phần cứng, mạng Zenoh, SLAM & Nav2 (từ gốc đến ngọn):**  
   → [`review/day02_turtlebot4_lab_review.md`](review/day02_turtlebot4_lab_review.md) *(Create 3 ↔ RPi ↔ Laptop, CycloneDDS + Zenoh, cú pháp lệnh `ros2`, cây TF `map → odom → base_link`, AMCL, Nav2, Lifecycle & QoS)*.
2. **Đóng gói ROS 2 Package, lập trình `ActionClient` & phân tích thực nghiệm đơn robot:**  
   → [`review/day03_task_package_review.md`](review/day03_task_package_review.md) *(cấu trúc `tb4_task_demo`, `--symlink-install`, `ActionClient` gửi `/robot3/navigate_to_pose`, phân tích sai lệch thời gian di chuyển `A → B → C`)*.
3. **Vận hành đa robot đồng thời (2–3 robot), tối ưu CycloneDDS & thống kê 18 CSV:**  
   → [`review/day04_multirobot_lab_review.md`](review/day04_multirobot_lab_review.md) *(`tb_all.sh` cô lập từng robot, `MaxAutoParticipantIndex=120`, phân tích 53 chặng thực nghiệm & đường cong tải CPU/RAM)*.
4. **Điều phối trung tâm đa robot, Direct Grid Controller & xử lý Deadlock thực tế:**  
   → [`review/day05_central_dispatcher_review.md`](review/day05_central_dispatcher_review.md) *(tự định vị `init_pose.py`, đối chứng `FollowPath` MPPI vs `Direct Rotate→Straight`, khóa nút & phá deadlock 2 chiều)*.
5. **Hệ thống V3: Lưới 1 chiều `4×4`, Chống trôi định vị & Thực nghiệm lặp lại (`n = 4`, `24/24 OK`):**  
   → [`review/day06_v3_directed_fleet_review.md`](review/day06_v3_directed_fleet_review.md) *(2 thùng mốc so le, `amcl_kltn.yaml` 180 tia, velocity ramp, bíp nhận/trả hàng 2s, `CTE = 2.13 ± 0.11 cm` trên `258.8 m` & giải mã False-Positive Deadlock Breaker)*.
6. **Hệ thống V4: Tích hợp & Đánh giá `tb4_localizer`, Đối sánh V1–V4 & Thẩm định Kiến trúc HMI:**  
   → [`review/day07_v4_localizer_evaluation.md`](review/day07_v4_localizer_evaluation.md) *(Anchor EKF + Cauchy ICP + Branch-and-Bound Global, `--early-release 0.70`, `--deadlock-timeout 15.0`, đối chứng thực nghiệm V3 vs. V4 & kiến trúc Web HMI an toàn)*.
7. **Hệ thống V4 Calibrated & Ứng dụng Desktop App HMI (ISA-101):**  
   → [`review/day08_v4_calibration_hmi.md`](review/day08_v4_calibration_hmi.md) *(đo hiệu chỉnh `range_correction` 6 mốc trên 3 xe, bản đồ chuẩn `kltn_arena_v4_r2`, thực nghiệm lặp lại `n = 6` — `36/36 OK`, `CTE = 1.62 ± 0.19 cm`, ghi quỹ đạo thật 10 Hz & đóng gói Desktop App đa nền tảng)*.
8. **Hướng dẫn sử dụng App HMI, Sổ tay lỗi & Sổ lệnh chạy:**  
   → [`docs/hmi_user_guide.txt`](docs/hmi_user_guide.txt), [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) *(19 lỗi thực tế)*, [`docs/command_playbooks.txt`](docs/command_playbooks.txt) và [`docs/references.txt`](docs/references.txt).

> Các file trong thư mục `review/` được biên soạn theo cấu trúc từng Module kỹ thuật, kèm **Prompt mẫu tự học chuyên sâu** (trọng tâm cơ chế, giả định, điều kiện biên và mở rộng tài liệu gốc) cùng danh mục link tham khảo chính thức.

---

## Cấu trúc thư mục

```text
ROS2-Learning/
├── README.md                                   # Tổng quan repo, thứ tự đọc tài liệu, quickstart & nhật ký theo ngày
├── assets/                                     # Hình ảnh tiêu biểu (HMI V4, sơ đồ đặt xe, GIF thực nghiệm)
│   ├── v4_hmi_desktop.jpg                      # Ảnh giao diện Desktop App AMR Fleet Manager (V4, ISA-101)
│   ├── kltn_v4_r2_setup_guide.png              # Sơ đồ đặt chuẩn 3 robot trên bản đồ chuẩn kltn_arena_v4_r2
│   └── kltn_boxes_v3_sim.gif                   # Ảnh động GIF tái hiện thực nghiệm 3 robot lưới 1 chiều 4×4
├── config/                                     # Cấu hình ROS 2 / Nav2 / AMCL / SLAM / DDS / Lưới 4×4
│   ├── nav2_robot3.yaml                        # Bypass collision_monitor + transform_tolerance: 2.0
│   ├── cyclonedds_multi.xml                    # CycloneDDS loopback với MaxAutoParticipantIndex=120 cho đa robot
│   ├── amcl_kltn.yaml                          # AMCL tinh chỉnh chống trôi (180 tia, update 0.10m/0.08rad, 2500 hạt)
│   ├── slam_localization_kltn.yaml             # Cấu hình slam_toolbox chế độ localization
│   ├── localizer_kltn.yaml                     # Tham số đối chứng cho tb4_localizer
│   ├── grid_kltn_boxes_4x4.yaml                # Tọa độ lưới 1 chiều 4×4 trên kltn_arena_boxes (clearance 0.44m)
│   ├── grid_kltn_v4_4x4.yaml                   # Tọa độ lưới 1 chiều 4×4 trên kltn_arena_v4 (clearance 0.495m)
│   └── grid_kltn_v4_r2_4x4.yaml                # Tọa độ lưới 1 chiều 4×4 trên bản đồ chuẩn kltn_arena_v4_r2 (clearance 0.489m)
├── docs/                                       # Tài liệu kỹ thuật, sổ lệnh & hướng dẫn sử dụng HMI (.txt / .md)
│   ├── hmi_user_guide.txt                      # Hướng dẫn cài đặt & sử dụng Desktop App AMR Fleet Manager (Ubuntu/Windows/LAN)
│   ├── command_playbooks.txt                   # Sổ lệnh đầy đủ theo từng kịch bản (Day 02 -> Day 07)
│   ├── drift_reduction_playbook.txt            # Quy trình triển khai 4 giải pháp chống trôi định vị
│   ├── troubleshooting_log.md                  # Sổ tay 19 lỗi thực tế & lệnh chẩn đoán chuẩn tại lab
│   └── references.txt                          # Link tài liệu chính thức (ROS 2 Jazzy, TB4, Nav2)
├── hmi/                                        # Ứng dụng Desktop App Giám sát & Điều phối Đội xe (ISA-101, không cần pip ngoài)
│   ├── fleet_hmi_server.py                     # Backend Python 3 + rclpy + HTTP/SSE (pose 20Hz, odom, LiDAR on-demand, 5 xe, tải map)
│   ├── static/                                 # Giao diện Canvas 2D (index.html, manifest.json, icon.svg)
│   ├── install_desktop_app.sh                  # Cài đặt 1 lệnh shortcut "AMR Fleet Manager" vào menu Ubuntu
│   ├── launch_desktop_app.sh                   # Launcher Desktop App di động cho Ubuntu/Linux (có hoặc không có ROS 2)
│   └── launch_desktop_app.bat                  # Launcher Desktop App cho Windows (xem bản đồ, Phát lại 1× & CSV)
├── logs/                                       # Bộ dữ liệu thực nghiệm CSV (Day 04–08) & quỹ đạo thật 10 Hz (fleet_traj_*.csv)
├── maps/                                       # Bản đồ phòng lab (.yaml, .pgm) — mặc định kltn_arena_v4_r2 (quét bằng /robot2)
├── review/                                     # Sổ tay kỹ thuật & bài giảng theo từng Module (day01 -> day08)
├── ros2_ws/src/tb4_task_demo/                  # Package Python giao chuỗi nhiệm vụ Nav2 & ghi log CSV
└── scripts/                                    # Script tiện ích & điều phối trung tâm (calib_lidar.py, central_dispatcher.py, run_v3/v4_*.sh)
```

---

## Kiến trúc thực nghiệm tại lab (ROS 2 Jazzy + Zenoh)

```text
[Laptop: ROS 2 Jazzy] ──(CycloneDDS trên lo)──> [Zenoh Peer: lệnh tb]
                                                        │
                                               Wi-Fi (TCP :7447)
                                                        │
[Create 3 Base] <──(CycloneDDS trên usb0)── [RPi: Zenoh Router]
```

- **Hệ điều hành & ROS 2:** Ubuntu 24.04 + **ROS 2 Jazzy**, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `zenoh-bridge-ros2dds v1.9.0` (chạy 1 tiến trình bridge độc lập cho mỗi robot qua `tb_all.sh` để cô lập lỗi).
- **Namespace:** `/robot1` – `/robot5` (chọn đích danh khi bật bridge: `tb robot3` hoặc `tb robot1 robot3`).
- **Quy tắc quan trọng:** `/<ns>/cmd_vel` dùng kiểu `geometry_msgs/msg/TwistStamped` (bắt buộc `-p stamped:=true` khi lái tay bằng `teleop_twist_keyboard`).

---

## Hướng dẫn chạy nhanh (Quickstart trên `/robot3`)

*(Trước khi chạy các bước dưới, đảm bảo Terminal 1 đã chạy `tb robot3` — hoặc `tb robot1 robot3` khi chạy 2 robot — và `ros2 topic list | grep /robot3/battery_state` có phản hồi.)*

### 1. Tạo bản đồ mới bằng SLAM *(chỉ làm khi bố cục phòng thay đổi lớn)*
```bash
# Terminal 2: SLAM Toolbox
ros2 launch turtlebot4_navigation slam.launch.py namespace:=/robot3

# Terminal 3: RViz2
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot3

# Terminal 4: Lái tay quét map (TwistStamped)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/robot3/cmd_vel -p stamped:=true -p frame_id:=base_link -p speed:=0.2 -p turn:=0.35

# Terminal 5: Lưu bản đồ (bắt buộc truyền -t /robot3/map)
ros2 run nav2_map_server map_saver_cli -t /robot3/map -f maps/lab_map
```

### 2. Tự hành trên bản đồ đã lưu (Localization + Nav2)
*(Bắt buộc tắt `slam.launch.py` và `teleop_twist_keyboard` trước khi chạy.)*

```bash
# Terminal 2: Localization (map_server + AMCL)
ros2 launch turtlebot4_navigation localization.launch.py \
  namespace:=/robot3 map:="$(pwd)/maps/lab_map.yaml"

# Terminal 3: RViz2 -> đặt 2D Pose Estimate khớp tường đen TRƯỚC khi bật Nav2
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot3

# Terminal 4: Nav2 (dùng wrapper đã xử lý collision_monitor & transform_tolerance)
ros2 launch scripts/nav2_robot.launch.py namespace:=/robot3
```

### 3. Build & chạy Package giao chuỗi nhiệm vụ tự động (`tb4_task_demo`)
```bash
# Build 1 lần (dùng --symlink-install để sửa file YAML/Python không cần build lại)
cd ros2_ws
colcon build --symlink-install --packages-select tb4_task_demo
source install/setup.bash

# Kiểm tra tọa độ & khoảng cách tại nhà (không cần robot)
ros2 run tb4_task_demo task_runner --ros-args -p dry_run:=true

# Chạy thật trên /robot3 (sau khi đã bật Localization + 2D Pose Estimate + Nav2)
ros2 run tb4_task_demo task_runner --ros-args -p namespace:=/robot3 -p nominal_speed:=0.20
```

---

## Kết quả thực nghiệm bước đầu trên `/robot3`

### Dữ liệu sai lệch thời gian di chuyển `A → B → C` (`v_nom = 0.20 m/s`, môi trường tĩnh)

| Chặng | Quãng đường chim bay $d$ | Quãng đường Nav2 thực tế | Dự kiến $t_{\text{est}}$ | Thực tế $t_{\text{actual}}$ | Độ lệch $\Delta t$ |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Start → A** (đường thẳng) | 2.11 m | ~2.16 m | 10.5 s | **13.8 s** | **+3.3 s (+31%)** |
| **A → B** (rẽ góc 90°) | 2.01 m | ~2.04 m | 10.0 s | **14.1 s** | **+4.0 s (+40%)** |
| **B → C** (vòng qua dãy bàn) | 3.14 m | ~4.08 m | 15.7 s | **24.7 s** | **+9.0 s (+57%)** |

### Tổng hợp bộ dữ liệu thực nghiệm Day 04 (18 file CSV — `53 / 53` chặng `OK` 100%)

| Kịch bản | Số chặng (`n`) | Vận tốc hiệu dụng $v_{\text{eff}}$ ($\mu \pm \sigma$) | Độ lệch TB $\overline{\Delta t}$ | `scan_lat_max` (trung vị / đỉnh) |
| :--- | :---: | :---: | :---: | :---: |
| **`static`** (1 robot `/robot3`) | 6 | `0.172 ± 0.020 m/s` | `+4.12 s` | `81.2 ms` / `2694.2 ms` |
| **`dynamic`** (1 robot `/robot3`, cản 2–3s) | 6 | `0.178 ± 0.015 m/s` | `+3.45 s` | `116.9 ms` / `1146.6 ms` |
| **`multi2`** (2 robot `/robot3`, `/robot1`) | 14 | `0.177 ± 0.052 m/s` | `+3.72 s` | `73.7 ms` / `238.7 ms` |
| **`multi3`** (3 robot `/robot1`, `/robot2`, `/robot3`) | 27 | `0.164 ± 0.042 m/s` | `+1.13 s` | `58.5 ms` / `97.8 ms` |

*(Đo tài nguyên thực tế trên laptop `i7-12700H` 16 GB RAM khi cả 3 robot đang chạy đồng thời: CPU `16.9%`, tổng ROS 2/Nav2/Zenoh RSS `2.78 GB`.)*

---

## Ứng dụng Desktop App — Điều phối Đội xe AMR (V4 HMI)

Ứng dụng giám sát & điều phối đa robot theo phong cách **ISA-101 / Grafana** (giao diện tiếng Việt gọn nhẹ, hỗ trợ **Sáng / Tối**, kéo thả độ rộng khung, chọn/tải map mới, mở rộng **3 xe / 5 xe**, soi tia LiDAR theo yêu cầu và phát lại **Real-to-Sim 1×** từ dữ liệu 10 Hz thật). Tài liệu hướng dẫn đầy đủ tại [`docs/hmi_user_guide.txt`](docs/hmi_user_guide.txt).

![Giao diện Desktop App AMR Fleet Manager V4](assets/v4_hmi_desktop.jpg)

### Cài đặt & Mở nhanh trên mọi máy
- **Ubuntu / Linux (có hoặc không có ROS 2):**
  ```bash
  ./hmi/install_desktop_app.sh      # Cài 1 lần -> xuất hiện "AMR Fleet Manager" trong menu Ubuntu
  ./hmi/launch_desktop_app.sh       # Hoặc mở trực tiếp cửa sổ Desktop App độc lập
  ```
- **Windows (xem bản đồ, Phát lại 1× & phân tích CSV không cần ROS 2):** Cài `pip install pillow pyyaml numpy` rồi nhấp đúp [`hmi/launch_desktop_app.bat`](hmi/launch_desktop_app.bat).
- **Xem chung trong Wi-Fi / LAN phòng lab:** Mở trình duyệt trên máy khác vào `http://<IP-máy-trạm>:8080` (hỗ trợ nút *Install App* dạng PWA).

### Quy trình chạy thực tế 5 bước (Sim-to-Real)
1. Đặt robot vào các vị trí xuất phát theo sơ đồ chuẩn bên dưới (hỗ trợ chọn độc lập từng xe **`R1..R5`** ngay trên giao diện).
2. Mở **AMR Fleet Manager** → chọn các xe tham gia (`R1..R5`) → bấm **`Bật`** dòng `Zenoh tb` → bấm **`Bật`** dòng `V4 Localizer`.
3. Chọn từng thẻ robot kiểm tra `on-wall > 85%`, `eps < 4 cm`, `gated = 0` (có thể bấm **`Soi LiDAR`** đối chiếu tường).
4. Bấm **`Mô phỏng`** (nếu muốn kiểm tra trước) rồi bấm **`Khởi động`** để đội xe chạy — hệ thống tự ghi cả CSV tổng kết lẫn file quỹ đạo thật 10 Hz (`logs/fleet_traj_*.csv`).
5. Cần dừng khẩn bấm **`Dừng khẩn cấp`**. *(Thông số `range_correction` cho cả 5 robot `/robot1..5` đã cập nhật sẵn trong [`scripts/run_v4_localizers.sh`](scripts/run_v4_localizers.sh).)*

> [!IMPORTANT]
> **Cô lập topic `/<ns>/pose_kltn` để tránh xung đột với localizer trên Raspberry Pi (môi trường dùng chung lab):**
> - Mặc định, `run_v4_localizers.sh`, `central_dispatcher.py` và `fleet_hmi_server.py` sử dụng topic riêng **`/<ns>/pose_kltn`** (node `localizer_kltn`) thay vì `/<ns>/pose`.
> - **Lý do:** Nếu trên RPi của robot đang bật sẵn service `tb4-localizer.service` (ví dụ chạy bản đồ khác của thành viên/nhóm khác), việc chạy thêm localizer trên laptop ở chung topic `/<ns>/pose` sẽ gây `Publisher count: 2` làm robot giật nhảy tọa độ liên tục. Tách sang `/<ns>/pose_kltn` giúp chạy độc lập hoàn toàn mà **không cần SSH tắt hay ghi đè service trên RPi**.
> - **Khi muốn dùng trực tiếp localizer trên RPi (`/robotN/pose`):** Giữ **`V4 Localizer` trên laptop ở trạng thái Tắt**, chạy HMI với biến môi trường `KLTN_POSE_TOPIC=pose` và dispatcher với `--pose-topic pose`.

---

## Tổng hợp Kết quả Thực nghiệm (V3 AMCL vs. V4 `tb4_localizer`)

| Phiên bản & Cấu hình | Mẫu (`n`) | Thành công | Quãng đường | `CTE` TB ± SD | `CTE` Max | Mất định vị (`lost`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **V3 (AMCL 180 tia)** — Day 06 | `n = 4` (24 tasks) | `100%` | `258.80 m` | `2.13 ± 0.11 cm` | `4.20 cm` | 0 |
| **V4 chưa calib (`kltn_arena_v4`)** — Day 07 | `n = 1` (6 tasks) | `83.3%` | `54.40 m` | `10.88 cm` | `18.90 cm` | 9 |
| **V4 đã calib (`kltn_arena_v4_r2` + `[0,b,c]`)** — Day 08 | **`n = 6` (36 tasks)** | **`100%`** | **`380.22 m`** | **`1.62 ± 0.19 cm`** | **`2.60 cm`** | **`0`** |

*(Trên 5 lượt liên tiếp của V4 đã hiệu chỉnh với `42,973` lượt cập nhật LiDAR: `gated = 0`, `skipped = 0`, `icp-fail = 0`, `NIS<95% = 100%`, `eps` trung vị `2.1–2.5 cm`, `on-wall` trung vị `93–98%`.)*

### Minh họa tiêu biểu

**1. Sơ đồ đặt chuẩn 3 robot trên bản đồ chuẩn thước dây `kltn_arena_v4_r2` (quét bằng `/robot2`, `min_edge_clearance = 0.489 m`):**
![Sơ đồ đặt chuẩn 3 robot trên bản đồ chuẩn kltn_arena_v4_r2](assets/kltn_v4_r2_setup_guide.png)

**2. Minh họa động lưới điều phối 1 chiều `4×4` (3 robot chạy song song, 2 thùng mốc so le, chu trình Single-Load):**
![GIF tái hiện thực nghiệm 3 robot lưới 1 chiều 4x4](assets/kltn_boxes_v3_sim.gif)

---

## Nhật ký tiến độ (theo từng ngày)

| Ngày | Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh | Kết quả kiểm chứng |
| :--- | :--- | :--- |
| **2026-12-17** | Chuẩn bị hạ tầng lưu trữ, quy chuẩn quản lý mã nguồn và tài liệu đồng bộ qua Git. | Khởi tạo cấu trúc workspace `ROS2-Turtlebot4-Learning` và cấu hình `.gitignore` chuẩn cho `colcon`. |
| **2026-12-18 (Day 01)** | Làm quen tư duy phân tán ROS 2 Jazzy và vận hành TurtleBot 4 trên **mô phỏng Gazebo Harmonic** trước khi tiếp xúc phần cứng thật, giảm rủi ro cấu hình sai. | Cài đặt đủ bộ TurtleBot 4 + Gazebo; chạy thử `/battery_state`, Action `/undock`, `teleop_twist_keyboard` (`TwistStamped`), RViz2, SLAM Toolbox; hoàn thiện [`docs/day01_lab_checklist.txt`](docs/day01_lab_checklist.txt) và [`review/day01_review.md`](review/day01_review.md). |
| **2026-12-21 (Day 02)** | Chuyển từ mô phỏng sang **robot thật `/robot3` trên hạ tầng Wi-Fi + Zenoh**, nhằm thiết lập và kiểm chứng chuỗi tự hành thủ công cơ bản (**Driving → SLAM → AMCL → Nav2**) làm nền ổn định trước khi lập trình tự động hóa. | Quét & lưu bản đồ [`maps/lab_map.{yaml,pgm}`](maps/lab_map.yaml); định vị AMCL + tự hành Nav2 thành công nhờ wrapper [`scripts/nav2_robot.launch.py`](scripts/nav2_robot.launch.py) (bypass `collision_monitor`); viết [`scripts/send_nav_goal.py`](scripts/send_nav_goal.py) và sổ tay 5 Module [`review/day02_turtlebot4_lab_review.md`](review/day02_turtlebot4_lab_review.md). |
| **2026-12-22 (Day 03)** | Chuyển từ **click tay RViz2 sang giao chuỗi nhiệm vụ tự động bằng ROS 2 Package chuẩn**, đồng thời thu số liệu thực chứng đầu tiên về sai lệch thời gian di chuyển (bất định chuyển động) phục vụ thiết kế thuật toán điều phối đa robot. | Đóng gói [`ros2_ws/src/tb4_task_demo`](ros2_ws/src/tb4_task_demo) (`ament_python`, `--symlink-install`); khắc phục lỗi QoS `TRANSIENT_LOCAL` trên `amcl_pose` và `transform_tolerance: 2.0` trong `local_costmap`/`global_costmap`; hoàn tất chuỗi `A → B → C` (`+31%`, `+40%`, `+57%`); bổ sung [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) và sổ tay 4 Module [`review/day03_task_package_review.md`](review/day03_task_package_review.md). |
| **2026-12-24 (Day 04)** | Thực hiện bước nhảy từ **1 robot sang vận hành đồng thời 2–3 robot** trên cùng bản đồ `lab_map.yaml`, kiểm chứng giới hạn CycloneDDS/Wi-Fi/CPU/RAM của laptop, thu thập bộ dữ liệu CSV về bất định chuyển động & truyền thông, đồng thời khảo sát SLAM mở rộng khu vực sàn chạy lớn. | Cập nhật kiến trúc `tb_all.sh` cô lập từng robot; xử lý lỗi `MaxAutoParticipantIndex=120` ([`config/cyclonedds_multi.xml`](config/cyclonedds_multi.xml)) và phát bù `rplidar_link` trên `/robot2`; thu **18 file CSV (`53/53` chặng `OK` 100%)** across `static/dynamic/multi2/multi3`; đo tải 3 robot chạy song song chỉ `16.9% CPU` và `2.78 GB RSS`; quét & đo kích thước 2 bản đồ nháp mở rộng (`makerspace_draft_map` & vùng sàn thực nghiệm `4.7–5.4 m × 13.45 m ≈ 68.7 m²`); hoàn thiện [`docs/command_playbooks.txt`](docs/command_playbooks.txt) và sổ tay [`review/day04_multirobot_lab_review.md`](review/day04_multirobot_lab_review.md). |
| **2026-12-26 (Day 05)** | Chuyển từ chạy tuyến rời rạc sang **Điều phối Trung tâm (*Central Fleet Dispatcher*)** trên sàn mở rộng (`3×4` bước `1.20 m = 2 gạch 60 cm`), đối chứng trực tiếp Nav2 `FollowPath` (MPPI) với **Direct Grid Controller** (`Rotate → Straight`) và kiểm chứng khóa nút + phá deadlock trên 3 robot thật. | Xây dựng [`scripts/init_pose.py`](scripts/init_pose.py) (`nomotion_update` & `--auto-spin`), [`scripts/grid_path_follower.py`](scripts/grid_path_follower.py) và [`scripts/central_dispatcher.py`](scripts/central_dispatcher.py) (Node Lock + Step-Aside Deadlock Breaker); đối chứng 3 robot thật: MPPI (`6/6 OK`, `83.1 s`, `CTE` cua `25.8–26.2 cm`) vs `--direct` (`6/6 OK`, **`76.9 s`**, **`4.68 tasks/min`**, **`CTE` giảm 5–7× còn `2.9–8.5 cm`**); thu thêm **16 file CSV**; ghi nhận 4 lỗi mới vào [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) và hoàn thiện [`review/day05_central_dispatcher_review.md`](review/day05_central_dispatcher_review.md). |
| **2026-12-28 (Day 06)** | Nâng cấp toàn diện lên **bản V3 (Lưới 1 chiều `4×4` + Bộ 4 giải pháp chống trôi định vị + Chu trình Single-Load dừng 2s kèm tiếng bíp Create 3)**, quét bản đồ thực có 2 thùng mốc so le và thu bộ dữ liệu lặp lại có ý nghĩa thống kê (`n = 4`). | Quét bản đồ [`maps/kltn_arena_boxes.{yaml,pgm}`](maps/kltn_arena_boxes.yaml) và sinh lưới xoay khớp tường [`config/grid_kltn_boxes_4x4.yaml`](config/grid_kltn_boxes_4x4.yaml) (`min_clearance = 0.44 m`); triển khai [`config/amcl_kltn.yaml`](config/amcl_kltn.yaml) (`180` tia), [`scripts/slam_localize.launch.py`](scripts/slam_localize.launch.py), velocity ramp & bíp `/cmd_audio` trong [`scripts/central_dispatcher.py`](scripts/central_dispatcher.py); chạy **4 lượt liên tiếp trên 3 robot thật (`24/24 OK`, `258.80 m`)** đạt **`CTE = 2.13 ± 0.11 cm`** (0 trôi tích lũy, giảm 6.5× vs MPPI); phát hiện và giải mã lỗi *False-Positive Deadlock Breaker* (`2.5 s`) trên lưới 1 chiều; đóng gói script chạy 1 dòng (`run_v3_init.sh`, `run_v3_fleet.sh`, `stats_v3.sh`) và hoàn thiện [`review/day06_v3_directed_fleet_review.md`](review/day06_v3_directed_fleet_review.md). |
| **2026-12-29 (Day 07)** | Tích hợp & đối chứng **bản V4** sử dụng bộ định vị nhẹ **`tb4_localizer` (Anchor EKF + Cauchy ICP + Branch-and-Bound Global)** kèm 2 tối ưu khóa nút (`--deadlock-timeout 15.0`, `--early-release 0.70`), quét bản đồ khép kín `kltn_arena_v4` và thẩm định kiến trúc HMI. | Tích hợp `--pose-source localizer`, Stale Pose Watchdog `0.6 s`, `--deadlock-timeout`, `--early-release` và sửa bug `abort HOME` trong [`scripts/central_dispatcher.py`](scripts/central_dispatcher.py); đóng gói [`scripts/run_v4_localizers.sh`](scripts/run_v4_localizers.sh) và [`scripts/run_v4_fleet.sh`](scripts/run_v4_fleet.sh); thu **3 lượt thực nghiệm V4** (trên `kltn_arena_boxes`: `12/12 OK`, `CTE = 2.98 ± 0.15 cm`, loại bỏ hoàn toàn phân bố 2 đỉnh `T3/T6` và giảm trễ `R2` còn `5–7 s`; trên `kltn_arena_v4`: `5/6 OK`, phân tích rõ giới hạn *local minimum* của EKF và độ nhạy vùng kính tầm xa); cập nhật đầy đủ [`docs/command_playbooks.txt`](docs/command_playbooks.txt) (Day 02–07), [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) (19 lỗi) và hoàn thiện [`review/day07_v4_localizer_evaluation.md`](review/day07_v4_localizer_evaluation.md). |
| **2026-12-30 (Day 08)** | Hiệu chỉnh cự ly LiDAR 2D (`range_correction`) giải mã triệt để lỗi Day 07, quét bản đồ chuẩn thước dây bằng `/robot2`, thực nghiệm lặp lại V4 (`n = 6`, `36/36 OK`) và xây dựng **Desktop App HMI (ISA-101)** di động đa nền tảng. | Xây dựng [`scripts/calib_lidar.py`](scripts/calib_lidar.py) đo 6 mốc `0.60–7.25 m` cho 3 xe (`robot1: [0, 0.99801, -0.009510]`, `robot2: [0, 1.00040, -0.000316]`, `robot3: [0, 1.00608, -0.009683]`); quét map chuẩn [`maps/kltn_arena_v4_r2.yaml`](maps/kltn_arena_v4_r2.yaml) + lưới [`config/grid_kltn_v4_r2_4x4.yaml`](config/grid_kltn_v4_r2_4x4.yaml); chạy **6 lượt thực nghiệm (`36/36 OK`, `380.22 m`)** đạt **`CTE = 1.62 ± 0.19 cm` (`max 2.60 cm`, `-23.9%` vs V3 AMCL)** với `0` lần mất định vị (`42,973` fixes liên tiếp `gated = 0, NIS<95% = 100%`); tích hợp ghi quỹ đạo thật 10 Hz (`logs/fleet_traj_v4loc_20261230_161012.csv`, `5,748` dòng); đóng gói **Desktop App HMI** ([`hmi/`](hmi/), [`docs/hmi_user_guide.txt`](docs/hmi_user_guide.txt)) hỗ trợ Ubuntu/Windows/LAN, Sáng/Tối, kéo thả khung, chọn/tải map & mở rộng 5 xe; hoàn thiện [`review/day08_v4_calibration_hmi.md`](review/day08_v4_calibration_hmi.md). |

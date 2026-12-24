# ROS2-Turtlebot4-Learning

Kho lưu trữ tài liệu kỹ thuật, cấu hình, mã nguồn và kết quả thực nghiệm **ROS 2 Jazzy** trên nền tảng **TurtleBot 4 Standard**, được tổ chức và cập nhật theo từng ngày làm việc, phục vụ nghiên cứu điều hướng và điều phối đa robot.

---

## Thứ tự đọc tài liệu đề xuất

Để nắm trọn hệ thống từ phần cứng, hạ tầng mạng cho tới lập trình điều hướng tự động:

1. **Nền tảng phần cứng, mạng Zenoh, SLAM & Nav2 (từ gốc đến ngọn):**  
   → [`review/day02_turtlebot4_lab_review.md`](review/day02_turtlebot4_lab_review.md) *(Create 3 ↔ RPi ↔ Laptop, CycloneDDS + Zenoh, cú pháp lệnh `ros2`, cây TF `map → odom → base_link`, AMCL, Nav2, Lifecycle & QoS)*.
2. **Đóng gói ROS 2 Package, lập trình `ActionClient` & phân tích thực nghiệm:**  
   → [`review/day03_task_package_review.md`](review/day03_task_package_review.md) *(cấu trúc `tb4_task_demo`, `--symlink-install`, `ActionClient` gửi `/robot3/navigate_to_pose`, phân tích sai lệch thời gian di chuyển `A → B → C`)*.
3. **Sổ tay chẩn đoán & xử lý lỗi thực tế:**  
   → [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) *(7 lỗi thực tế đã gặp tại lab kèm lệnh kiểm tra và nguyên nhân gốc)*.
4. **Hướng dẫn chạy nhanh (Quickstart)** bên dưới và danh sách tài liệu gốc tại [`docs/references.txt`](docs/references.txt).

> Các file trong `review/day02_*` và `review/day03_*` được cấu trúc thành từng Module kèm prompt tự học theo trình tự *Giảng từ gốc → Đúc kết → Kiểm tra nắm ý → Ôn tập tổng hợp*.

---

## Cấu trúc thư mục

```text
ROS2-Learning/
├── README.md                                   # Tổng quan repo, thứ tự đọc tài liệu, quickstart & nhật ký theo ngày
├── assets/                                     # Ảnh chụp kết quả thực hành theo 3 giai đoạn (SLAM, AMCL, Nav2)
│   ├── slam_map_saved.jpg                      # Giai đoạn 1 (SLAM): Lưu thành công lab_map từ /robot3/map
│   ├── amcl_scan_aligned.jpg                   # Giai đoạn 2 (AMCL): RobotModel Ok, tia LaserScan khớp tường đen
│   └── nav2_active_ready.jpg                   # Giai đoạn 3 (Nav2): Localization + Navigation active, đủ Costmap
├── config/                                     # File cấu hình Nav2 đã tối ưu cho mạng Zenoh tại lab
│   └── nav2_robot3.yaml                        # Bypass collision_monitor + transform_tolerance: 2.0
├── docs/                                       # Tài liệu kỹ thuật & sổ tay thực hành
│   ├── command_playbooks.txt                   # Sổ lệnh đầy đủ chia rạch ròi theo từng kịch bản (Day 02 -> Day 04)
│   ├── troubleshooting_log.md                  # Sổ tay 7 lỗi thực tế & lệnh chẩn đoán chuẩn tại lab
│   ├── day01_lab_checklist.txt                 # Checklist chuẩn bị thực hành ROS 2 & TurtleBot 4
│   ├── day04_lab_runbook.txt                   # Ghi chú chạy nhanh riêng cho buổi lab Day 04
│   └── references.txt                          # Link tài liệu chính thức (ROS 2 Jazzy, TB4, Nav2)
├── maps/                                       # Bản đồ phòng lab quét bằng SLAM Toolbox trên /robot3
│   ├── lab_map.yaml                            # Metadata bản đồ (0.05 m/pixel, origin, thresholds)
│   └── lab_map.pgm                             # Ảnh OccupancyGrid (137 x 406 pixel ≈ 6.85m x 20.3m)
├── review/                                     # Bài giảng sâu theo từng Module & câu hỏi ôn tập (.md)
│   ├── day01_review.md                         # Day 01: Mô phỏng Gazebo Harmonic & nền tảng ROS 2
│   ├── day02_turtlebot4_lab_review.md          # Day 02: Thực tế /robot3 (Driving, SLAM, AMCL, Nav2)
│   └── day03_task_package_review.md            # Day 03: Package tb4_task_demo & thực nghiệm A -> B -> C
├── ros2_ws/src/                                # ROS 2 Workspace chứa các package tự phát triển
│   └── tb4_task_demo/                          # Package Python giao chuỗi nhiệm vụ Nav2 & đo sai số thời gian
│       ├── package.xml                         # Khai báo package & dependencies
│       ├── setup.py                            # Entry point: ros2 run tb4_task_demo task_runner
│       ├── config/waypoints_lab.yaml           # Tọa độ 3 điểm A, B, C trong khung 'map'
│       └── tb4_task_demo/task_runner.py        # Node ActionClient + đo t_est vs t_actual
└── scripts/                                    # Script tiện ích dùng chung cho nhiều robot (/robot1../robot5)
    ├── nav2_robot.launch.py                    # Wrapper Nav2 remap velocity_smoother -> /<ns>/cmd_vel
    └── send_nav_goal.py                        # Script độc lập gửi 1 mục tiêu tới /<ns>/navigate_to_pose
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

### Hình ảnh minh họa theo 3 giai đoạn

**1. SLAM — Lưu thành công bản đồ `lab_map` (`137 × 406 @ 0.05 m/pix`):**
![Lưu thành công bản đồ lab_map từ /robot3/map](assets/slam_map_saved.jpg)

**2. Localization (AMCL) — `RobotModel: Status Ok`, tia đỏ `LaserScan` khớp khít tường đen:**
![Định vị AMCL khớp tia LaserScan với tường bản đồ](assets/amcl_scan_aligned.jpg)

**3. Navigation (Nav2) — `Localization: active`, `Navigation: active`, `LaserScan: Status Ok`, đầy đủ Local & Global Costmap:**
![Trạng thái hoàn chỉnh trên RViz2: Localization active, Navigation active, LaserScan Ok](assets/nav2_active_ready.jpg)

---

## Nhật ký tiến độ (theo từng ngày)

| Ngày | Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh | Kết quả kiểm chứng |
| :--- | :--- | :--- |
| **2026-12-17** | Chuẩn bị hạ tầng lưu trữ, quy chuẩn quản lý mã nguồn và tài liệu đồng bộ qua Git. | Khởi tạo cấu trúc workspace `ROS2-Turtlebot4-Learning` và cấu hình `.gitignore` chuẩn cho `colcon`. |
| **2026-12-18 (Day 01)** | Làm quen tư duy phân tán ROS 2 Jazzy và vận hành TurtleBot 4 trên **mô phỏng Gazebo Harmonic** trước khi tiếp xúc phần cứng thật, giảm rủi ro cấu hình sai. | Cài đặt đủ bộ TurtleBot 4 + Gazebo; chạy thử `/battery_state`, Action `/undock`, `teleop_twist_keyboard` (`TwistStamped`), RViz2, SLAM Toolbox; hoàn thiện [`docs/day01_lab_checklist.txt`](docs/day01_lab_checklist.txt) và [`review/day01_review.md`](review/day01_review.md). |
| **2026-12-21 (Day 02)** | Chuyển từ mô phỏng sang **robot thật `/robot3` trên hạ tầng Wi-Fi + Zenoh**, nhằm thiết lập và kiểm chứng chuỗi tự hành thủ công cơ bản (**Driving → SLAM → AMCL → Nav2**) làm nền ổn định trước khi lập trình tự động hóa. | Quét & lưu bản đồ [`maps/lab_map.{yaml,pgm}`](maps/lab_map.yaml); định vị AMCL + tự hành Nav2 thành công nhờ wrapper [`scripts/nav2_robot.launch.py`](scripts/nav2_robot.launch.py) (bypass `collision_monitor`); viết [`scripts/send_nav_goal.py`](scripts/send_nav_goal.py) và sổ tay 5 Module [`review/day02_turtlebot4_lab_review.md`](review/day02_turtlebot4_lab_review.md). |
| **2026-12-22 (Day 03)** | Chuyển từ **click tay RViz2 sang giao chuỗi nhiệm vụ tự động bằng ROS 2 Package chuẩn**, đồng thời thu số liệu thực chứng đầu tiên về sai lệch thời gian di chuyển (bất định chuyển động) phục vụ thiết kế thuật toán điều phối đa robot. | Đóng gói [`ros2_ws/src/tb4_task_demo`](ros2_ws/src/tb4_task_demo) (`ament_python`, `--symlink-install`); khắc phục lỗi QoS `TRANSIENT_LOCAL` trên `amcl_pose` và `transform_tolerance: 2.0` trong `local_costmap`/`global_costmap`; hoàn tất chuỗi `A → B → C` (`+31%`, `+40%`, `+57%`); bổ sung [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) và sổ tay 4 Module [`review/day03_task_package_review.md`](review/day03_task_package_review.md). |

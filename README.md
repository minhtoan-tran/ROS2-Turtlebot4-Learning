# ROS2-Learning — Tài liệu Học tập & Thực nghiệm TurtleBot 4 (Nhóm KLTN)

Kho lưu trữ tài liệu, cấu hình, mã nguồn và nhật ký thực nghiệm **ROS 2 Jazzy** trên nền tảng **TurtleBot 4 Standard** (đồng bộ qua GitHub cho nhóm KLTN 3 thành viên: **Toàn – Đan – Trường**, định hướng điều phối 5 robot có xét bất định chuyển động & truyền thông theo *Zhe Liu et al., IEEE T-ASE 2021*).

---

## Lộ trình đọc nhanh cho thành viên trong nhóm (~30–45 phút)

Nếu bạn mới bắt đầu đọc repo này để nắm toàn bộ hệ thống đã dựng tại lab, hãy đọc theo đúng thứ tự 4 bước sau:

1. **Hiểu bức tranh phần cứng, mạng Zenoh, SLAM & Nav2 (từ gốc đến ngọn):**  
   → Đọc 5 Module trong [`review/day02_turtlebot4_lab_review.md`](review/day02_turtlebot4_lab_review.md) *(Create 3 ↔ RPi ↔ Laptop, CycloneDDS + Zenoh, cú pháp lệnh `ros2`, cây TF `map → odom → base_link`, AMCL, Nav2, Lifecycle & QoS)*.
2. **Hiểu cách đóng gói ROS 2 Package, lập trình `ActionClient` & số liệu thực nghiệm đầu tiên:**  
   → Đọc 4 Module trong [`review/day03_task_package_review.md`](review/day03_task_package_review.md) *(cấu trúc `tb4_task_demo`, `--symlink-install`, `ActionClient` gửi `/robot3/navigate_to_pose`, phân tích độ lệch thời gian `A → B → C`)*.
3. **Tránh lặp lại các lỗi thực tế tại lab (đọc trước khi chạy robot thật):**  
   → Xem sổ tay tra cứu nhanh [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) *(7 lỗi thực tế đã bắt đúng nguyên nhân gốc & cách xử lý)*.
4. **Thực hành chạy theo hướng dẫn Quickstart bên dưới** *(tài liệu tham khảo gốc có tại [`docs/references.txt`](docs/references.txt))*.

> **Mẹo ôn tập sâu:** Cả 2 file trong `review/day02_*` và `review/day03_*` đều có sẵn **Prompt giảng dạy từng Module** ở đầu file — các bạn có thể tải trực tiếp lên Gemini / Notebook để học theo từng phần rồi mới làm câu hỏi tổng hợp.

---

## Cấu trúc thư mục

```text
ROS2-Learning/
├── README.md                                   # Trang chủ onboarding nhóm, cấu trúc, quickstart & tiến độ
├── assets/                                     # Ảnh chụp kết quả thực hành & debug (RViz2, SLAM, Nav2)
│   ├── slam_map_saved.jpg                      # Lưu thành công bản đồ lab_map từ /robot3/map
│   ├── nav2_localization_rviz.jpg              # RViz2 đã định vị AMCL khớp bản đồ trên /robot3
│   └── nav2_path_costmap.jpg                   # Global Path + Local/Global Costmap trong Nav2
├── config/                                     # File cấu hình Nav2 đã tối ưu cho mạng Zenoh tại lab
│   └── nav2_robot3.yaml                        # Bypass collision_monitor + transform_tolerance: 2.0
├── docs/                                       # Tài liệu kỹ thuật & sổ tay thực hành
│   ├── troubleshooting_log.md                  # Sổ tay 7 lỗi thực tế & lệnh chẩn đoán chuẩn tại lab
│   ├── day01_lab_checklist.txt                 # Checklist chuẩn bị thực hành ROS 2 & TurtleBot 4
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

- **Hệ điều hành & ROS 2:** Ubuntu 24.04 + **ROS 2 Jazzy**, `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `zenoh-bridge-ros2dds v1.9.0`.
- **Namespace:** `/robot1` – `/robot5` (thực nghiệm kiểm chứng trên `/robot3`).
- **Quy tắc quan trọng:** `/<ns>/cmd_vel` dùng kiểu `geometry_msgs/msg/TwistStamped` (bắt buộc `-p stamped:=true` khi lái tay bằng `teleop_twist_keyboard`).

---

## Hướng dẫn chạy nhanh (Quickstart trên `/robot3`)

*(Trước khi chạy các bước dưới, đảm bảo Terminal 1 đã chạy `tb` và `ros2 topic list | grep /robot3/battery_state` có phản hồi.)*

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

### Hình ảnh minh họa

![Lưu thành công bản đồ lab_map từ /robot3/map](assets/slam_map_saved.jpg)

![Định vị AMCL thành công trên RViz2](assets/nav2_localization_rviz.jpg)

![Global Path và Local/Global Costmap trong Nav2](assets/nav2_path_costmap.jpg)

---

## Nhật ký tiến độ
- **2026-12-17:** Khởi tạo cấu trúc workspace `ROS2-Learning` trên Ubuntu và kết nối GitHub.
- **2026-12-18 (Day 01):** Cài đặt đủ bộ TurtleBot 4 (ROS 2 Jazzy) + Gazebo Harmonic; thực hành `/battery_state`, Action `/undock`, `teleop_twist_keyboard` (`TwistStamped`), RViz2, SLAM Toolbox; hoàn thiện `docs/day01_lab_checklist.txt` và `review/day01_review.md`.
- **2026-12-21 (Day 02 — Lab thực tế `/robot3`):** Kết nối robot thật qua Zenoh (`v1.9.0`), hoàn thành trọn chu trình **Driving → SLAM (`maps/lab_map.*`) → Localization (AMCL) → Navigation (Nav2)**; viết wrapper `scripts/nav2_robot.launch.py`, Action Client `scripts/send_nav_goal.py` và bài học 5 Module `review/day02_turtlebot4_lab_review.md`.
- **2026-12-22 (Day 03 — Package `tb4_task_demo` & Thực nghiệm `A → B → C`):** Đóng gói ROS 2 Python package `ros2_ws/src/tb4_task_demo`; xử lý dứt điểm lỗi QoS `TRANSIENT_LOCAL` trên `amcl_pose` và `transform_tolerance: 2.0` trong `local_costmap`/`global_costmap`; chạy trọn vòng `A → B → C` thu số liệu thực tế (`+31%`, `+40%`, `+57%`); bổ sung sổ tay lỗi `docs/troubleshooting_log.md` và bài học 4 Module `review/day03_task_package_review.md` để chia sẻ cho cả nhóm.

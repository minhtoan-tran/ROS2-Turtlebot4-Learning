# ROS2-Learning

Kho lưu trữ quá trình học tập, ghi chú và thực hành **ROS 2 Jazzy** & **TurtleBot 4 Standard** trên Ubuntu 24.04 (đồng bộ qua GitHub để theo dõi và cập nhật từ cả Ubuntu và Windows), làm nền tảng cho Khóa luận Tốt nghiệp điều phối đa robot.

---

## Cấu trúc thư mục

```text
ROS2-Learning/
├── README.md                               # Tổng quan repo, hướng dẫn chạy nhanh & nhật ký tiến độ
├── assets/                                 # Ảnh chụp kết quả thực hành & debug (RViz2, SLAM, Nav2)
│   ├── slam_map_saved.jpg                  # Terminal lưu bản đồ lab_map từ /robot3/map
│   ├── nav2_localization_rviz.jpg          # RViz2 đã định vị AMCL khớp bản đồ trên /robot3
│   └── nav2_path_costmap.jpg               # Global Path + Local/Global Costmap trong Nav2
├── config/                                 # File cấu hình ROS 2 / Nav2 tùy chỉnh
│   └── nav2_robot3.yaml                    # Tham số Nav2 tương thích Zenoh (tách collision_monitor)
├── docs/                                   # Ghi chú học tập & checklist dạng .txt (dễ đọc trên Windows)
│   ├── day01_lab_checklist.txt             # Checklist chuẩn bị thực hành ROS 2 & TurtleBot 4
│   └── references.txt                      # Tài liệu tham khảo chính thức
├── maps/                                   # Bản đồ quét thực tế bằng SLAM Toolbox
│   ├── lab_map.yaml                        # Metadata bản đồ (0.05 m/pixel, origin, thresholds)
│   └── lab_map.pgm                         # Ảnh lưới chiếm chỗ (OccupancyGrid) của phòng lab
├── review/                                 # Bộ tài liệu ôn tập & câu hỏi kiểm tra bản chất (.md)
│   ├── day01_review.md                     # Ôn tập Day 01 (mô phỏng Gazebo Harmonic & nền tảng)
│   └── day02_turtlebot4_lab_review.md      # Ôn tập thực hành thực tế trên /robot3 (Driving, SLAM, Nav2)
├── ros2_ws/src/                            # Mã nguồn các ROS 2 package học tập & thử nghiệm
└── scripts/                                # Script launch & điều khiển tiện ích
    ├── nav2_robot.launch.py                # Launch wrapper Nav2 remap cmd_vel_smoothed -> <ns>/cmd_vel
    └── send_nav_goal.py                    # Action Client Python gửi goal tới /<ns>/navigate_to_pose
```

---

## Kiến trúc thực nghiệm tại lab (ROS 2 Jazzy + Zenoh)

```text
[Laptop: ROS 2 Jazzy] ──(CycloneDDS trên lo)──> [Zenoh Peer: tb]
                                                       │
                                              Wi-Fi (TCP :7447)
                                                       │
[Create 3 Base] <──(CycloneDDS trên usb0)── [RPi: Zenoh Router]
```

- **RMW & Domain:** `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `zenoh-bridge-ros2dds v1.9.0`.
- **Namespace:** `/robot1` – `/robot5` (thực nghiệm bước đầu trên `/robot3`).
- **Điểm cần nhớ trên Jazzy:** `/robot3/cmd_vel` dùng kiểu `geometry_msgs/msg/TwistStamped` (bắt buộc `-p stamped:=true` khi chạy `teleop_twist_keyboard`).

---

## Hướng dẫn chạy nhanh trên `/robot3` (sau khi bật `tb`)

### 1. Tạo bản đồ (SLAM)
```bash
# Terminal 1: SLAM Toolbox
ros2 launch turtlebot4_navigation slam.launch.py namespace:=/robot3

# Terminal 2: RViz2
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot3

# Terminal 3: Lái tay quét map (TwistStamped)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/robot3/cmd_vel -p stamped:=true -p frame_id:=base_link -p speed:=0.2 -p turn:=0.35

# Terminal 4: Lưu bản đồ (nhớ truyền -t /robot3/map)
ros2 run nav2_map_server map_saver_cli -t /robot3/map -f maps/lab_map
```

### 2. Tự hành trên bản đồ đã lưu (Localization + Nav2)
*(Bắt buộc tắt `slam.launch.py` và `teleop_twist_keyboard` trước khi chạy.)*

```bash
# Terminal 1: Localization (map_server + AMCL)
ros2 launch turtlebot4_navigation localization.launch.py \
  namespace:=/robot3 map:="$(pwd)/maps/lab_map.yaml"

# Terminal 2: RViz2 -> đặt 2D Pose Estimate TRƯỚC khi bật Nav2
ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot3

# Terminal 3: Nav2 (dùng wrapper khắc phục nút thắt collision_monitor qua Zenoh)
ros2 launch scripts/nav2_robot.launch.py namespace:=/robot3

# (Tùy chọn) Gửi goal bằng Python Action Client thay vì click RViz2
python3 scripts/send_nav_goal.py --ns /robot3 --x 1.0 --y 0.0 --yaw-deg 0
```

---

## Hình ảnh kết quả thực hành trên `/robot3`

### 1. Lưu bản đồ SLAM (`lab_map`: 137 × 406 @ 0.05 m/pix)
![Lưu thành công bản đồ lab_map từ /robot3/map](assets/slam_map_saved.jpg)

### 2. Định vị AMCL (`2D Pose Estimate` khớp bản đồ trên RViz2)
![Định vị AMCL thành công trên RViz2](assets/nav2_localization_rviz.jpg)

### 3. Quy hoạch đường đi (Global Path) & Costmap trong Nav2
![Global Path và Local/Global Costmap trong Nav2](assets/nav2_path_costmap.jpg)

---

## Nhật ký tiến độ
- **2026-12-17:** Khởi tạo cấu trúc workspace `ROS2-Learning` trên Ubuntu và kết nối GitHub.
- **2026-12-18 (Day 01):** Cài đặt đủ bộ TurtleBot 4 (ROS 2 Jazzy) + Gazebo Harmonic; thực hành `/battery_state`, Action `/undock`, `teleop_twist_keyboard` (`TwistStamped`), RViz2, SLAM Toolbox & chẩn đoán thực tế (timeout `map_saver_cli`, `gpu_lidar` trên Intel Mesa); hoàn thiện `docs/day01_lab_checklist.txt` và `review/day01_review.md`.
- **2026-12-21 (Day 02 — Lab thực tế `/robot3`):** Kết nối robot thật qua Zenoh (`v1.9.0`), hoàn thành trọn chu trình **Driving → SLAM (`maps/lab_map.*`) → Localization (AMCL) → Navigation (Nav2)**; debug nguyên nhân gốc lỗi `create3_repub`, `tf_static` (`KEEP_LAST(1)`), `planner_server` lifecycle và `collision_monitor` chặn `cmd_vel`; viết wrapper `scripts/nav2_robot.launch.py`, Action Client `scripts/send_nav_goal.py` và bộ ôn tập `review/day02_turtlebot4_lab_review.md`.
- **2026-12-22 (Day 03 — Package `tb4_task_demo` & Thực nghiệm `A → B → C` trên `/robot3`):** Đóng gói ROS 2 Python package chuẩn `ros2_ws/src/tb4_task_demo` (`ament_python`, `colcon build --symlink-install`) giao tuần tự chuỗi nhiệm vụ qua Action `/robot3/navigate_to_pose`; xử lý dứt điểm lỗi QoS `TRANSIENT_LOCAL` trên `amcl_pose` và `Transform data too old` bằng `transform_tolerance: 2.0` trong `local_costmap`/`global_costmap`; thu được số liệu sai lệch thời gian thực tế (`A: +31%`, `B: +40%`, `C: +57%`) và hoàn thiện `review/day03_task_package_review.md`.

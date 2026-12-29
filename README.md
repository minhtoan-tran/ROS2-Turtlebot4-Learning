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
7. **Sổ tay chẩn đoán & xử lý lỗi thực tế:**  
   → [`docs/troubleshooting_log.md`](docs/troubleshooting_log.md) *(19 lỗi thực tế đã gặp kèm lệnh kiểm tra và nguyên nhân gốc)*.
8. **Sổ lệnh chạy rạch ròi theo từng kịch bản (Day 02 → Day 07):**  
   → [`docs/command_playbooks.txt`](docs/command_playbooks.txt), [`docs/drift_reduction_playbook.txt`](docs/drift_reduction_playbook.txt) và tài liệu gốc tại [`docs/references.txt`](docs/references.txt).

> Các file trong thư mục `review/` được biên soạn theo cấu trúc từng Module kỹ thuật, kèm **Prompt mẫu tự học chuyên sâu** (trọng tâm cơ chế, giả định, điều kiện biên và mở rộng tài liệu gốc) cùng danh mục link tham khảo chính thức.

---

## Cấu trúc thư mục

```text
ROS2-Learning/
├── README.md                                   # Tổng quan repo, thứ tự đọc tài liệu, quickstart & nhật ký theo ngày
├── assets/                                     # Ảnh chụp kết quả thực hành theo giai đoạn (SLAM, AMCL, Nav2, 3-robot)
│   ├── slam_map_saved.jpg                      # Giai đoạn 1 (SLAM): Lưu thành công lab_map từ /robot3/map
│   ├── amcl_scan_aligned.jpg                   # Giai đoạn 2 (AMCL): RobotModel Ok, tia LaserScan khớp tường đen
│   ├── nav2_active_ready.jpg                   # Giai đoạn 3 (Nav2): Localization + Navigation active, đủ Costmap
│   ├── multi3_plan.png                         # Giai đoạn 4 (Multi-robot): Sơ đồ 3 tuyến song song (/robot1, /robot2, /robot3)
│   ├── makerspace_draft_map.png                # Bản đồ nháp toàn khu Makerspace (13.40m x 27.85m, lưới tọa độ mét)
│   ├── kltn_arena_draft_map.png                # Bản đồ vùng sàn thực nghiệm tập trung (~4.7–5.4m x 13.45m, bỏ phần tia lọt)
│   ├── fleet_direct_trajectories.png           # Điều phối trung tâm 3 robot (--direct, phân khu R/P/C/D, 6/6 OK, 76.9s)
│   ├── fleet_direct_run2_trajectories.png      # Quỹ đạo lượt 2 với 4 lần Deadlock Breaker step-aside (6/6 OK, CTE 1.9–4.9cm)
│   ├── fleet_direct_run2.gif                   # Ảnh động GIF Day 05 lượt 2 (8x replay, có khoảng cách & góc lệch tường)
│   ├── kltn_boxes_v3_sim.gif                   # Ảnh động GIF Day 06 V3 tái hiện thực nghiệm Run 3 (4×4 1 chiều, 2 thùng mốc, CTE 1.97cm)
│   └── kltn_v4_setup_guide.png                 # Sơ đồ đặt chuẩn 3 robot trên bản đồ mới kltn_arena_v4 (lưới gạch 60×60 cm)
├── config/                                     # File cấu hình ROS 2 / Nav2 / AMCL / SLAM / DDS đã tối ưu cho hạ tầng lab
│   ├── nav2_robot3.yaml                        # Bypass collision_monitor + transform_tolerance: 2.0
│   ├── cyclonedds_multi.xml                    # CycloneDDS loopback với MaxAutoParticipantIndex=120 cho đa robot
│   ├── amcl_kltn.yaml                          # AMCL tinh chỉnh chống trôi (180 tia, update 0.10m/0.08rad, 2500 hạt)
│   ├── slam_localization_kltn.yaml             # Cấu hình slam_toolbox chế độ localization (scan-matching ~550 tia)
│   ├── localizer_kltn.yaml                     # File tham số thử nghiệm đối chứng cho tb4_localizer
│   ├── grid_kltn_boxes_4x4.yaml                # Tọa độ lưới 1 chiều 4×4 trên kltn_arena_boxes (min clearance 0.44m)
│   └── grid_kltn_v4_4x4.yaml                   # Tọa độ lưới 1 chiều 4×4 trên kltn_arena_v4 (min clearance 0.495m)
├── docs/                                       # Tài liệu kỹ thuật & sổ tay thực hành
│   ├── command_playbooks.txt                   # Sổ lệnh đầy đủ chia rạch ròi theo từng kịch bản (Day 02 -> Day 07)
│   ├── drift_reduction_playbook.txt            # Quy trình triển khai & đối chứng 4 giải pháp chống trôi định vị (Day 06)
│   ├── troubleshooting_log.md                  # Sổ tay 19 lỗi thực tế & lệnh chẩn đoán chuẩn tại lab
│   ├── day01_lab_checklist.txt                 # Checklist chuẩn bị thực hành ROS 2 & TurtleBot 4
│   ├── day04_lab_runbook.txt                   # Ghi chú chạy nhanh riêng cho buổi lab Day 04
│   └── references.txt                          # Link tài liệu chính thức (ROS 2 Jazzy, TB4, Nav2)
├── logs/                                       # Bộ dữ liệu thực nghiệm CSV (Day 04: 18; Day 05: 16; Day 06 V3: 4; Day 07 V4: 3)
├── maps/                                       # Bản đồ phòng lab quét bằng SLAM Toolbox trên /robot3
│   ├── lab_map.{yaml,pgm}                      # Bản đồ khu thực hành chính (137 x 406 px ≈ 6.85m x 20.30m)
│   ├── makerspace_draft_map.{yaml,pgm}         # Bản đồ nháp toàn khu Makerspace (268 x 557 px ≈ 13.40m x 27.85m)
│   ├── kltn_arena_draft_map.{yaml,pgm}         # Bản đồ nháp khu vực thực nghiệm mở rộng (255 x 467 px ≈ 12.75m x 23.35m)
│   ├── kltn_arena_boxes.{yaml,pgm}             # Bản đồ sân thực nghiệm V3 có 2 thùng carton mốc so le (216 x 357 px)
│   └── kltn_arena_v4.{yaml,pgm}                # Bản đồ sân thực nghiệm V4 tường khép kín có 2 thùng mốc (312 x 270 px)
├── review/                                     # Sổ tay kỹ thuật & bài giảng theo từng Module (.md)
│   ├── day01_review.md                         # Day 01: Mô phỏng Gazebo Harmonic & nền tảng ROS 2
│   ├── day02_turtlebot4_lab_review.md          # Day 02: Thực tế /robot3 (Driving, SLAM, AMCL, Nav2)
│   ├── day03_task_package_review.md            # Day 03: Package tb4_task_demo & thực nghiệm A -> B -> C
│   ├── day04_multirobot_lab_review.md          # Day 04: Đa robot đồng thời (2–3 xe), CycloneDDS & thống kê 18 CSV
│   ├── day05_central_dispatcher_review.md      # Day 05: Central Fleet Dispatcher, Direct Grid Controller & Deadlock Breaker
│   ├── day06_v3_directed_fleet_review.md       # Day 06: V3 Chống trôi định vị, Lưới 1 chiều 4×4, Thực nghiệm n=4 & Phân tích Deadlock
│   └── day07_v4_localizer_evaluation.md        # Day 07: V4 tb4_localizer, Tối ưu khóa nút, Đối sánh V1–V4 & Thẩm định HMI
├── ros2_ws/src/                                # ROS 2 Workspace chứa các package tự phát triển
│   └── tb4_task_demo/                          # Package Python giao chuỗi nhiệm vụ Nav2 & ghi log CSV bất định
│       ├── package.xml                         # Khai báo package & dependencies
│       ├── setup.py                            # Entry point: ros2 run tb4_task_demo task_runner
│       ├── config/waypoints_*.yaml             # Tọa độ tuyến cho /robot3, /robot1 và /robot2
│       └── tb4_task_demo/task_runner.py        # Node ActionClient + đo t_est/t_actual/scan_latency/battery -> CSV
└── scripts/                                    # Script tiện ích & điều phối trung tâm dùng chung cho nhiều robot (/robot1../robot5)
    ├── central_dispatcher.py                   # Central Fleet Dispatcher (MPPI / --direct / --pose-source localizer / --early-release)
    ├── grid_path_follower.py                   # Gửi quỹ đạo lưới cạnh thẳng (edge-by-edge) tới /<ns>/follow_path & đo CTE
    ├── init_pose.py                            # Tự nạp /initialpose + nomotion_update hoặc --auto-spin khóa AMCL không cần RViz2
    ├── nav2_robot.launch.py                    # Wrapper Nav2 remap velocity_smoother -> /<ns>/cmd_vel
    ├── slam_localize.launch.py                 # Wrapper chạy slam_toolbox chế độ localization theo namespace
    ├── send_nav_goal.py                        # Script độc lập gửi 1 mục tiêu tới /<ns>/navigate_to_pose
    ├── run_v3_init.sh                          # Script chạy 1 dòng khởi tạo & tự xoay khóa AMCL cho 3 robot bản V3
    ├── run_v3_fleet.sh                         # Script chạy 1 dòng kịch bản điều phối 3 robot V3 lưới 1 chiều 4×4
    ├── run_v4_localizers.sh                    # Script chạy 1 dòng bật 3 node tb4_localizer bản V4
    ├── run_v4_fleet.sh                         # Script chạy 1 dòng kịch bản điều phối 3 robot V4 (--early-release, --deadlock-timeout)
    └── stats_v3.sh                             # Script thống kê nhanh bảng chỉ số từ log CSV mới nhất / cả ngày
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

### Hình ảnh minh họa theo 4 giai đoạn

**1. SLAM — Lưu thành công bản đồ `lab_map` (`137 × 406 @ 0.05 m/pix`):**
![Lưu thành công bản đồ lab_map từ /robot3/map](assets/slam_map_saved.jpg)

**2. Localization (AMCL) — `RobotModel: Status Ok`, tia đỏ `LaserScan` khớp khít tường đen:**
![Định vị AMCL khớp tia LaserScan với tường bản đồ](assets/amcl_scan_aligned.jpg)

**3. Navigation (Nav2) — `Localization: active`, `Navigation: active`, `LaserScan: Status Ok`, đầy đủ Local & Global Costmap:**
![Trạng thái hoàn chỉnh trên RViz2: Localization active, Navigation active, LaserScan Ok](assets/nav2_active_ready.jpg)

**4. Multi-Robot (3 xe đồng thời) — Sơ đồ phân vùng tuyến chạy song song cho `/robot1`, `/robot3`, `/robot2`:**
![Sơ đồ 3 robot chạy song song trên bản đồ chung lab_map](assets/multi3_plan.png)

**5. SLAM Mở rộng — Bản đồ nháp toàn khu Makerspace (`13.40 m × 27.85 m`, diện tích trống ≈ `196.8 m²`):**
![Bản đồ nháp toàn khu Makerspace](assets/makerspace_draft_map.png)

**6. SLAM Mở rộng — Vùng sàn thực nghiệm tập trung (đã cắt bỏ phần tia lọt qua cửa/hành lang: rộng lọt lòng `4.7–5.4 m`, dài `13.45 m`, diện tích trống thực tế ≈ `68.7 m²`):**
![Bản đồ vùng sàn thực nghiệm tập trung](assets/kltn_arena_draft_map.png)

**7. Central Fleet Dispatcher (3 xe, lưới `3×4` bước `1.20 m = 2 gạch 60 cm`) — Chế độ `--direct` (`6/6 OK`, `76.9 s`, `CTE = 2.9–8.5 cm`, 2 lần khóa nút `LOCK 1 / LOCK 2`):**
![Sơ đồ phân khu và quỹ đạo 3 robot chế độ Direct Grid Controller](assets/fleet_direct_trajectories.png)

**8. Replay Lượt 2 Day 05 (GIF tốc độ `8×` — xuất phát lệch pha, `6/6 OK`, 0 va chạm, 4 lần `Deadlock Breaker`, kèm khoảng cách & độ nghiêng `+2.26°` so với tường lab):**
![GIF minh họa chuyển động 3 robot và 4 lần Deadlock Breaker](assets/fleet_direct_run2.gif)

**9. Hệ thống V3 Day 06 — Tái hiện thực nghiệm Run 3 (10× speed từ CSV thực đo: `6/6 OK`, `CTE = 1.97 cm`, lưới 1 chiều `4×4` xoay khớp tường + 2 thùng mốc, đúng trình tự phân công `R1:T1→T4`, `R2:T2→T6`, `R3:T5→T3`, trễ khởi động `11.5 s` của R2, dừng thao tác `2 s` + bíp và 1 lần Step-Aside ở `T6`):**
![GIF tái hiện thực nghiệm Run 3 hệ thống V3 lưới 1 chiều 4x4](assets/kltn_boxes_v3_sim.gif)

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

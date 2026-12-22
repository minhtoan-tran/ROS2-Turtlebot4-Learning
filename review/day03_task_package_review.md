# Tài liệu Học sâu & Ôn tập Day 03 — ROS 2 Package (`tb4_task_demo`), ActionClient & Thực nghiệm Bất định Chuyển động

> **Ngày thực hành:** 2026-12-22  
> **Phạm vi:** Đóng gói ROS 2 Python package chuẩn (`ament_python`, `colcon build --symlink-install`), lập trình `ActionClient` giao chuỗi nhiệm vụ `A → B → C` trên `/robot3` thật, phân tích số liệu sai lệch thời gian thực tế, và 3 lỗi debug quan trọng (LiDAR dừng trên dock, QoS `TRANSIENT_LOCAL` trên `amcl_pose`, `local_costmap.transform_tolerance`).

---

## Prompt mở đầu khi đưa vào Gemini Gem / Notebook

```text
Hãy dạy tôi toàn bộ nội dung trong file day03_task_package_review.md theo đúng trình tự từng Module (từ Module 1 đến Module 4).
Chưa kiểm tra tổng hợp vội — ở mỗi Module, hãy:
1. Giảng kỹ từ gốc (tại sao có nó, cơ chế hoạt động thế nào, gắn trực tiếp với code tb4_task_demo, số liệu A->B->C và lỗi thực tế tôi đã gặp hôm nay trên /robot3).
2. Đúc kết ngắn 2–3 ý cốt lõi nhất của Module đó.
3. Hỏi nhẹ 1 câu ngắn để kiểm tra xem tôi đã nắm bản chất Module đó chưa, rồi chờ tôi trả lời xong mới sang Module tiếp theo.
Chỉ sau khi xong cả 4 Module mới chuyển sang phần Ôn tập tổng hợp cuối bài.
Bắt đầu với Module 1.
```

---

## Module 1 — Cấu trúc một ROS 2 Python Package chuẩn (`ament_python` & `colcon`)

### 1.1. Tại sao không chạy mãi file Python rời (`python3 send_nav_goal.py`) mà phải đóng gói Package?
- Khi dự án lớn dần (nhiều node, file config YAML, file launch, custom message), chạy file rời sẽ rối đường dẫn và khó tái sử dụng.
- Đóng gói thành ROS 2 package giúp hệ thống gọi chuẩn `ros2 run <package> <node>`, quản lý thư viện phụ thuộc rõ ràng và dễ mở rộng/tái sử dụng trên mọi máy khi clone repo.

### 1.2. Vai trò từng file trong `ROS2-Learning/ros2_ws/src/tb4_task_demo/`
- `package.xml`: "chứng minh thư" của package — khai báo tên gói, tác giả và các gói phụ thuộc (`rclpy`, `nav2_msgs`, `geometry_msgs`, `action_msgs`, `python3-yaml`).
- `setup.py`: hướng dẫn Python đóng gói — mục `data_files` copy thư mục `config/*.yaml` vào `share/tb4_task_demo/config/`, còn `entry_points['console_scripts']` ánh xạ lệnh `task_runner` tới hàm `tb4_task_demo.task_runner:main`.
- `setup.cfg` & `resource/tb4_task_demo`: cấu hình chuẩn để `ament_index` của ROS 2 nhận diện package. Nhờ `ament_index`, trong code Python ta gọi `get_package_share_directory('tb4_task_demo')` để tự tìm đúng thư mục `config/waypoints_lab.yaml` mà **không cần ghi cứng đường dẫn** `/home/...`.
- `config/waypoints_lab.yaml`: tách **dữ liệu tọa độ** ra khỏi **mã nguồn Python** — muốn đổi đường đi chỉ cần sửa YAML, không đụng vào code.

### 1.3. Cơ chế `src/` – `build/` – `install/` và `--symlink-install`
- Trong `ros2_ws/`:
  - `src/`: nơi **duy nhất** bạn viết và sửa code/config.
  - `build/`: file trung gian khi biên dịch (không bao giờ sửa tay ở đây).
  - `install/`: nơi chứa sản phẩm đã cài đặt (phải chạy `source ros2_ws/install/setup.bash` ở mỗi terminal mới, nếu không sẽ báo `Package 'tb4_task_demo' not found`).
- Cờ `--symlink-install` khi chạy `colcon build --symlink-install`: thay vì copy file Python/YAML sang `install/`, nó tạo liên kết tượng trưng trỏ thẳng về `src/` → sửa `waypoints_lab.yaml` hoặc `task_runner.py` là chạy được ngay, không cần build lại!

---

## Module 2 — Bên trong `task_runner.py`: Parameters, Subscriber QoS & ActionClient

### 2.1. ROS Parameters (`declare_parameter` / `get_parameter`)
- Thay vì gán cứng `/robot3` hay tốc độ `0.20` trong code, `task_runner.py` khai báo 4 parameter: `namespace`, `nominal_speed`, `waypoints_file`, `dry_run`.
- Lúc chạy có thể ghi đè trực tiếp bằng `--ros-args -p namespace:=/robot3 -p nominal_speed:=0.20` hoặc `-p dry_run:=true` để kiểm tra logic tọa độ tại nhà trước khi chạy trên robot thật.

### 2.2. Bài học thực tế về QoS trên `/robot3/amcl_pose`
- **Lỗi đã gặp:** Ở lượt chạy đầu, `task_runner.py` dùng `create_subscription(..., 10)` (mặc định **`VOLATILE`**). Vì robot đứng yên trước khi chạy, `/robot3/amcl_pose` đã phát bản tin cuối từ lúc kéo `2D Pose Estimate` (với QoS **`TRANSIENT_LOCAL`**), nên subscriber `VOLATILE` không nhận được pose ban đầu, rơi về `(0, 0)` và tính nhầm `d = 4.41 m` thay vì `2.34 m`.
- **Cách sửa:** Tạo `QoSProfile(depth=1, reliability=RELIABLE, durability=TRANSIENT_LOCAL)` cho subscription `/<ns>/amcl_pose` → lập tức đọc chính xác vị trí xuất phát ngay khi robot đứng yên.

### 2.3. Vòng đời gọi ROS 2 Action (`ActionClient`), cơ chế `spin` và đo thời gian chuẩn
1. `wait_for_server(timeout_sec=10.0)`: chờ `bt_navigator` sẵn sàng.
2. Tạo `NavigateToPose.Goal()` với `frame_id = 'map'`, tọa độ `(x, y)` và đổi góc `yaw` (rad) sang **Quaternion 2D**: $q_x = 0,\; q_y = 0,\; q_z = \sin(\text{yaw}/2),\; q_w = \cos(\text{yaw}/2)$. *(ROS 2 biểu diễn hướng bằng Quaternion 4 thành phần để tránh lỗi khóa khớp trục *gimbal lock* trong 3D; với robot di chuyển phẳng quanh trục $Z$, chỉ cần $q_z, q_w$.)*
3. `send_goal_async(goal, feedback_callback=...)`: gửi goal bất đồng bộ, nhận `goal_handle` xem Nav2 có `accepted` không; trong lúc chạy, `feedback_callback` liên tục nhận `distance_remaining`.
4. `handle.get_result_async()`: chờ Nav2 trả kết quả cuối (`GoalStatus.STATUS_SUCCEEDED = 4`, `STATUS_ABORTED = 6`). Nếu `FAIL`, script chủ động `break` dừng chuỗi để đảm bảo an toàn.
5. **Cơ chế `spin` trong `rclpy`:**
   - `rclpy.spin_once(self, timeout_sec=0.1)`: xử lý từng callback rời trong vòng lặp chờ `/amcl_pose` (tối đa 2 giây).
   - `rclpy.spin_until_future_complete(self, future)`: chờ chặn (blocking) tới khi gửi goal hoặc nhận kết quả xong — phù hợp khi điều khiển **tuần tự 1 robot**; khi mở rộng điều khiển **nhiều robot song song**, cần chuyển sang `MultiThreadedExecutor` hoặc callback bất đồng bộ không chặn.
6. **Tại sao đo thời gian bằng `time.monotonic()` thay vì `time.time()`?** `time.time()` (đồng hồ tường) có thể bị nhảy lùi/tới nếu NTP đồng bộ lại giờ hệ thống; `time.monotonic()` luôn tăng đơn điệu nên đo khoảng thời gian (`t_actual = time.monotonic() - t0`) luôn chính xác tuyệt đối.

---

## Module 3 — Phân tích Số liệu Thực nghiệm `A → B → C` & Bất định Chuyển động

Kết quả thực tế đo trên **`/robot3`** (môi trường tĩnh, `v_nom = 0.20 m/s`, `lab_map.yaml`):

| Chặng | Đường chim bay $d$ | Đường thực Nav2 (`remaining`) | $t_{\text{est}} = d / v_{\text{nom}}$ | $t_{\text{actual}}$ | Độ lệch $\Delta t$ | Vận tốc hiệu dụng $v_{\text{eff}}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Start → A** (đường thẳng) | 2.11 m | ~2.16 m | 10.5 s | **13.8 s** | **+3.3 s (+31%)** | ~0.157 m/s |
| **A → B** (rẽ góc 90°) | 2.01 m | ~2.04 m | 10.0 s | **14.1 s** | **+4.0 s (+40%)** | ~0.145 m/s |
| **B → C** (vòng dãy bàn) | 3.14 m | ~4.08 m | 15.7 s | **24.7 s** | **+9.0 s (+57%)** | ~0.165 m/s |

### 3 rút ra cốt lõi cho bài toán điều phối đa robot
1. **Đường đi thực tế ≠ khoảng cách Euclidean:** Ở chặng `B → C`, do phải vòng qua dãy bàn, quãng đường thực (`4.08 m`) dài hơn đường chim bay (`3.14 m`) tới **+30%**.
2. **Vận tốc hiệu dụng luôn thấp hơn vận tốc trần:** Dù đặt `v_nom = 0.20 m/s`, vận tốc hiệu dụng thực tế $v_{\text{eff}} = d_{\text{path}} / t_{\text{actual}}$ chỉ đạt **0.145–0.165 m/s** (~72–82% vận tốc danh định) do tăng/giảm tốc và thời gian xoay đầu 90° tại chỗ (~3–4s ở chặng `B`).
3. **Bằng chứng trực tiếp của *motion uncertainty*:** Ngay cả khi **chỉ có 1 robot chạy trong phòng trống không vật cản động**, thời gian hoàn thành thực tế đã chậm hơn ước lượng $d / v_{\text{nom}}$ từ **+31% đến +57%**. Khi mở rộng lên nhiều robot tránh nhau ở giao lộ, hàm chi phí phân nhiệm cần dựa trên **độ dài đường đi trên bản đồ + hệ số/phân phối bất định thời gian** thay vì khoảng cách chim bay thuần túy.

---

## Module 4 — Debug thực tế Day 03 (3 lỗi lớn đã bắt đúng nguyên nhân gốc)

1. **Kéo `2D Pose Estimate` nhưng không hiện robot & `LaserScan` trống:**
   - *Kiểm tra:* `/robot3/dock_status` báo `is_docked: true`, `/robot3/scan` = 0 Hz.
   - *Bản chất:* Khi đậu trên dock, TurtleBot 4 tắt motor LiDAR tiết kiệm điện; không có `/scan` thì AMCL không phát `map → odom`. Cần `undock` (hoặc `/robot3/start_motor`) trước.
2. **Đế Create 3 mất liên lạc (`wheel_status`, `battery_state` và SUBSCRIBER `cmd_vel` biến mất):**
   - *Kiểm tra:* `ros2 topic info -v /robot3/cmd_vel` mất `SUBSCRIPTION` của `zenoh_bridge_ros2dds`.
   - *Bản chất:* Create 3 bị treo/mất kết nối USB tạm thời; cần khởi động lại đế Create 3 (đợi đèn trắng ổn định) và bật lại `tb` 1 lần, kiểm tra lại `/robot3/battery_state` trước khi chạy Nav2.
3. **Chặng `B` liên tục `ABORTED` (`status=6`) với lỗi `Transform data too old when converting from map to odom`:**
   - *Kiểm tra log Nav2:* Độ lệch thực tế chỉ **`0.47 giây`**, nhưng `controller_server` vẫn `ABORT` dù đã sửa `FollowPath.transform_tolerance`.
   - *Bản chất:* Khi biến đổi điểm cuối quỹ đạo từ khung `map` sang khung `odom` của `local_costmap`, `controller_server` gọi `costmap_ros_->getTransformTolerance()`. Vì `nav2.yaml` gốc **không khai báo** trường này nên C++ `Costmap2DROS` dùng mặc định cứng **`0.3 giây`**!
   - *Khắc phục:* Thêm `transform_tolerance: 2.0` vào cả `local_costmap` và `global_costmap` trong `config/nav2_robot3.yaml` (và tắt RViz2 khi chạy tự động để giảm tải CPU/GPU Intel, tránh RViz2 crash `exit code -11`). Kết quả: `/robot3` chạy trọn vòng `A → B → C` thành công 100%!

---

## Phần Ôn tập tổng hợp (chỉ làm SAU KHI đã học xong cả 4 Module)

1. Giải thích tại sao khi search `waypoints_lab.yaml` thấy 3 file, bạn chỉ được sửa file trong `src/`, và `--symlink-install` hoạt động ra sao?
2. Tại sao lỗi `d = 4.41 m` ở chặng đầu của `task_runner.py` lại biến mất ngay khi đổi QoS của `/robot3/amcl_pose` sang `TRANSIENT_LOCAL`?
3. Từ bảng số liệu `A → B → C` (+31%, +40%, +57%), hãy giải thích tại sao một thuật toán phân nhiệm đa robot dùng khoảng cách Euclidean $d / v_{\text{nom}}$ sẽ đưa ra quyết định phân công kém tối ưu trên đội 5 TurtleBot 4 thật?
4. Tại sao sửa `FollowPath.transform_tolerance` chưa hết lỗi `Transform data too old`, mà phải thêm `transform_tolerance: 2.0` vào `local_costmap` và `global_costmap`?

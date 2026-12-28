# Sổ tay Kỹ thuật — Day 03: Xây dựng ROS 2 Package (`tb4_task_demo`), Lập trình `ActionClient` & Thực nghiệm Bất định Chuyển động

> **Ngày thực nghiệm:** 2026-12-22  
> **Nền tảng kiểm chứng:** ROS 2 Jazzy (`ament_python`, `colcon`), package `tb4_task_demo`, TurtleBot 4 Standard (`/robot3`) trên bản đồ `lab_map.yaml`.  
> **Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh:** Ở Day 02, robot mới được điều khiển ở mức **thủ công** (click chuột từng mục tiêu `Nav2 Goal` trên RViz2). Tuy nhiên, một hệ thống điều phối đa robot thực tế đòi hỏi bộ điều phối trung tâm bằng phần mềm tự động giao chuỗi nhiệm vụ, theo dõi tiến độ và đánh giá thời gian hoàn thành. Do đó, Day 03 thực hiện bước chuyển từ **vận hành giao diện sang lập trình tự động hóa** bằng một ROS 2 Python package chuẩn (`tb4_task_demo`) gọi Action `/robot3/navigate_to_pose`, đồng thời **đo trực tiếp sai lệch giữa thời gian dự kiến ($d/v$) và thời gian thực tế** — tạo dữ liệu thực chứng đầu tiên về bất định chuyển động cho tầng thuật toán phân nhiệm đa robot về sau.

---

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 03 dưới đây lần lượt theo từng Module (Module 1 đến Module 4) và dừng lại sau mỗi Module để trao đổi:
1. Giải thích cơ chế nền tảng (đóng gói ament_python/colcon, lập trình ActionClient bất đồng bộ, QoS TRANSIENT_LOCAL, transform_tolerance trong Nav2 Costmap và phân tích sai lệch thời gian di chuyển), chỉ rõ giả định và điều kiện biên.
2. Tóm lược 2–3 luận điểm kỹ thuật cốt lõi của Module.
3. Đề xuất các nguồn tài liệu chính thức (ROS 2 Jazzy docs, Nav2 Costmap 2D docs, rclpy API) để đọc mở rộng.
4. Đặt 1 câu hỏi kiểm tra hiểu bản chất trước khi chuyển sang Module kế tiếp.
```

---

## Module 1 — Kiến trúc Đóng gói Phần mềm ROS 2 (`ament_python`, `colcon` & `ament_index`)

### 1.1. Từ script độc lập sang ROS 2 Package chuẩn
Chạy các file Python rời (`python3 send_nav_goal.py`) chỉ phù hợp cho kiểm thử nhanh một chức năng đơn lẻ. Khi hệ thống mở rộng sang nhiều node, file cấu hình `.yaml` và launch file dùng chung, việc đóng gói theo chuẩn **ROS 2 Package (`ament_python`)** giải quyết 3 bài toán kỹ thuật:
1. **Quản lý phụ thuộc tường minh (`package.xml`):** Khai báo rõ các gói cần thiết (`rclpy`, `nav2_msgs`, `geometry_msgs`, `action_msgs`, `python3-yaml`) để công cụ `rosdep` và `colcon` kiểm tra nhất quán giữa các máy.
2. **Định vị tài nguyên không phụ thuộc đường dẫn cứng (`ament_index`):** Tệp đánh dấu `resource/<pkg_name>` kết hợp khai báo `data_files` trong `setup.py` đăng ký package vào hệ thống chỉ mục `ament_index`. Nhờ đó, mã nguồn gọi `get_package_share_directory('tb4_task_demo')` để tự định vị `config/waypoints_lab.yaml` trên bất kỳ máy nào mà không hardcode `/home/...`.
3. **Chuẩn hóa giao diện thực thi (`entry_points`):** Khai báo `console_scripts` trong `setup.py` cho phép gọi chuẩn `ros2 run tb4_task_demo task_runner` và tự động tích hợp với cơ chế `--ros-args` của ROS 2.

### 1.2. Cấu trúc không gian làm việc (`src/` – `build/` – `install/`) và `--symlink-install`
- **Nguyên tắc phân tách thư mục của `colcon`:**
  - `src/`: mã nguồn gốc — **vị trí duy nhất được phép chỉnh sửa**.
  - `build/`: tệp trung gian sinh ra trong quá trình biên dịch/đóng gói.
  - `install/`: môi trường thực thi hoàn chỉnh (overlay); mỗi terminal mới phải nạp `source ros2_ws/install/setup.bash` để cập nhật biến môi trường `AMENT_PREFIX_PATH` và `PYTHONPATH` (nếu thiếu sẽ báo `Package 'tb4_task_demo' not found`).
- **Bản chất của `colcon build --symlink-install`:** Thay vì sao chép tệp Python và YAML vào `install/`, `colcon` tạo liên kết tượng trưng (*symbolic link*) trỏ thẳng về `src/`. Khi chỉnh tọa độ trong `waypoints_lab.yaml` hoặc sửa logic trong `task_runner.py`, thay đổi có hiệu lực ngay lập tức mà không cần build lại *(chỉ cần build lại khi thêm file mới hoặc sửa `setup.py`/`package.xml`)*.

> **Giá trị thực tiễn khi vận hành & phát triển:**  
> - Tách biệt dữ liệu tọa độ (`waypoints_lab.yaml`) khỏi mã nguồn (`task_runner.py`) giúp đổi kịch bản thử nghiệm ngoài hiện trường trong vài giây mà không có rủi ro làm hỏng code.  
> - Luôn kiểm tra tính hợp lệ của dữ liệu đầu vào bằng chế độ kiểm thử không phần cứng (`-p dry_run:=true`) trước khi cho robot thật di chuyển.

---

## Module 2 — Lập trình Node Điều phối trong `rclpy` (Parameters, QoS, ActionClient & Executor)

### 2.1. Quản lý cấu hình bằng ROS Parameters
`SequentialTaskRunner` khai báo 4 tham số (`declare_parameter`): `namespace`, `nominal_speed`, `waypoints_file`, và `dry_run`. Mô hình này cho phép cùng một mã nguồn chạy được cho nhiều robot khác nhau (`/robot1` .. `/robot5`) và nhiều kịch bản tốc độ chỉ bằng cờ CLI `--ros-args -p ...`.

### 2.2. Bài học thực tế về cấu hình QoS khi lập trình Subscriber (`/amcl_pose`)
- **Bản chất vấn đề:** Topic `/<ns>/amcl_pose` được AMCL phát với `Durability = TRANSIENT_LOCAL` (chỉ cập nhật khi robot di chuyển quá ngưỡng `update_min_d`/`update_min_a` hoặc khi nhận `initialpose`).
- **Hệ quả nếu dùng mặc định:** Lệnh `create_subscription(..., 10)` trong `rclpy` mặc định tạo subscriber với `Durability = VOLATILE`. Khi robot đang đứng yên trước khi khởi chạy `task_runner`, subscriber `VOLATILE` không nhận được bản tin đã lưu trong cache của AMCL → không đọc được vị trí xuất phát → tính sai khoảng cách chặng đầu (`4.41 m` từ gốc `(0,0)` thay vì `2.34 m` thực tế).
- **Chuẩn lập trình:** Luôn kiểm tra QoS thực tế của topic mục tiêu bằng `ros2 topic info -v <topic>` và cấu hình tường minh `QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)`.

### 2.3. Biểu diễn hướng bằng Quaternion 2D và đo thời gian đơn điệu
- **Chuyển đổi góc hướng (`yaw` → Quaternion):** ROS 2 sử dụng Quaternion đơn vị $(q_x, q_y, q_z, q_w)$ trong `geometry_msgs/msg/Pose` để tránh suy biến khóa khớp trục (*gimbal lock*) và nội suy góc mượt trong không gian 3D. Đối với robot mặt phẳng quay quanh trục thẳng đứng $Z$ một góc $\theta$ (rad):
  $$q_x = 0,\quad q_y = 0,\quad q_z = \sin\!\left(\frac{\theta}{2}\right),\quad q_w = \cos\!\left(\frac{\theta}{2}\right)$$
- **Đo thời gian thực thi bằng `time.monotonic()`:** Không dùng `time.time()` (đồng hồ hệ thống có thể thay đổi bước khi NTP đồng bộ lại giờ) để đo khoảng thời gian tác vụ; `time.monotonic()` đảm bảo tăng đơn điệu nên `t_actual = time.monotonic() - t0` không bị ảnh hưởng bởi điều chỉnh đồng hồ hệ thống.

### 2.4. Vòng đời `ActionClient` và giới hạn của cơ chế `spin` chặn (Blocking Spin)
1. **Chu trình chuẩn gọi `/<ns>/navigate_to_pose`:** `wait_for_server()` → `send_goal_async(goal, feedback_callback)` → kiểm tra `goal_handle.accepted` → `goal_handle.get_result_async()` → kiểm tra mã trạng thái `GoalStatus` (`SUCCEEDED = 4`, `CANCELED = 5`, `ABORTED = 6`).
2. **Phân biệt cơ chế thực thi (Executor):**
   - Trong `task_runner.py`, ta dùng `rclpy.spin_once(self, timeout_sec=0.1)` để chờ `/amcl_pose` trong cửa sổ 2 giây và `rclpy.spin_until_future_complete(self, future)` để chờ hoàn tất từng mục tiêu.
   - **Điều kiện biên kiến trúc:** `spin_until_future_complete` là cơ chế **chặn tuần tự** — rất gọn và dễ kiểm soát cho 1 robot chạy chuỗi `A → B → C`, nhưng **không thể dùng** khi điều phối **nhiều robot chạy song song** trong cùng một node. Để điều khiển đồng thời 5 robot, cần chuyển sang mô hình bất đồng bộ thuần túy (`future.add_done_callback(...)`) kết hợp `MultiThreadedExecutor` và `ReentrantCallbackGroup`.

> **Giá trị thực tiễn khi vận hành & mở rộng:**  
> - Hiểu rõ ranh giới giữa *blocking spin* (1 robot tuần tự) và *non-blocking callback + MultiThreadedExecutor* (đa robot song song) giúp thiết kế đúng kiến trúc bộ điều phối trung tâm ngay từ đầu, tránh phải viết lại toàn bộ node khi mở rộng từ 1 lên 5 robot.

---

## Module 3 — Phân tích Thực nghiệm `A → B → C` & Mô hình Bất định Chuyển động

### 3.1. Bảng số liệu đo trực tiếp trên `/robot3` (`v_nom = 0.20 m/s`, môi trường tĩnh)

| Chặng | Quãng đường chim bay $d$ | Quãng đường Nav2 thực tế $L_{\text{path}}$ | Thời gian dự kiến $t_{\text{est}} = d / v_{\text{nom}}$ | Thời gian thực tế $t_{\text{actual}}$ | Độ lệch $\Delta t$ | Vận tốc hiệu dụng $v_{\text{eff}} = L_{\text{path}} / t_{\text{actual}}$ |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Start → A** (đường thẳng thoáng) | 2.11 m | ~2.16 m | 10.5 s | **13.8 s** | **+3.3 s (+31%)** | ~0.157 m/s |
| **A → B** (rẽ góc 90°, xoay hướng) | 2.01 m | ~2.04 m | 10.0 s | **14.1 s** | **+4.0 s (+40%)** | ~0.145 m/s |
| **B → C** (vòng qua dãy bàn) | 3.14 m | ~4.08 m | 15.7 s | **24.7 s** | **+9.0 s (+57%)** | ~0.165 m/s |

### 3.2. Phân rã vật lý nguồn gốc sai lệch thời gian di chuyển
Từ log thời gian thực của từng chặng, thời gian hoàn thành một nhiệm vụ di chuyển thực tế không tuân theo $d / v_{\text{nom}}$ mà chịu chi phối bởi 4 thành phần:
$$T_{\text{actual}} = T_{\text{rotate}} + T_{\text{accel/decel}} + \frac{L_{\text{path}}}{v_{\text{cruise}}} + \varepsilon_{\text{uncertainty}}$$
1. **Sai lệch hình học ($L_{\text{path}} > d$):** Khi có vật cản cố định (dãy bàn ở chặng `B → C`), đường đi thực tế trên đồ thị bản đồ (`4.08 m`) dài hơn khoảng cách Euclidean (`3.14 m`) tới **+30%**.
2. **Chi phí xoay hướng tại chỗ ($T_{\text{rotate}}$):** Ở chặng `A → B`, dấu thời gian log cho thấy `remaining` gần như giữ nguyên trong **3–4 giây đầu** khi robot xoay đầu 90° tại chỗ trước khi tiến lên — chiếm gần 30% tổng thời gian chặng.
3. **Suy giảm vận tốc hiệu dụng ($v_{\text{eff}} < v_{\text{nom}}$):** Do giới hạn gia tốc của `velocity_smoother`, giảm tốc khi vào cua và tinh chỉnh vào vùng dung sai đích (`xy_goal_tolerance: 0.25 m`, `yaw_goal_tolerance: 0.25 rad`), vận tốc hiệu dụng thực tế chỉ đạt **0.145–0.165 m/s** (~72–82% vận tốc danh định `0.20 m/s`).
4. **Nhiễu & bất định ($\varepsilon_{\text{uncertainty}}$):** Độ trễ truyền thông Wi-Fi/Zenoh, thời gian tính toán lại quỹ đạo khi gặp vật cản động hoặc xung đột giao lộ giữa nhiều robot.

> **Giá trị thực tiễn cho bài toán phân nhiệm đa robot:**  
> - Ngay trong điều kiện lý tưởng (1 robot, phòng tĩnh), ước lượng ngây thơ $d / v_{\text{nom}}$ đã sai lệch từ **+31% đến +57%**. Do đó, hàm chi phí của bộ phân nhiệm đa robot cần dùng **độ dài đường đi khả thi trên bản đồ ($L_{\text{path}}$)**, **vận tốc hiệu dụng thực nghiệm ($v_{\text{eff}}$)**, chi phí đổi hướng và thành phần bất định thời gian thay vì khoảng cách chim bay thuần túy.

---

## Module 4 — Phân tích Chuyên sâu các Sự cố Thời gian thực trên Hạ tầng Lab (Day 03)

### 4.1. Lỗi `Transform data too old when converting from map to odom` (nguyên nhân `ABORT` ở chặng `B`)
- **Bằng chứng log:** Khi robot giảm tốc sát đích `B`, `controller_server` ném lỗi `Transform data too old when converting from map to odom` và `Failed to transform end pose to global frame` với độ lệch chỉ **`0.47 giây`** (`Data time: 7585.721s`, `Transform time: 7585.252s`), dù đã tăng `FollowPath.transform_tolerance` lên `1.5 s`.
- **Cơ chế C++ bên trong Nav2:** Trước khi tính vận tốc, `nav2_controller::ControllerServer` gọi hàm biến đổi điểm cuối đường đi từ khung `map` sang khung `odom` của `local_costmap` và lấy ngưỡng dung sai thời gian từ **`costmap_ros_->getTransformTolerance()`** (thuộc `local_costmap`, không phải plugin `FollowPath`). Vì `nav2.yaml` mặc định không khai báo trường này, lớp `Costmap2DROS` áp dụng giá trị mặc định cứng **`0.3 giây`**. Trên mạng Wi-Fi + Zenoh có jitter `0.45–0.75 giây`, ngưỡng `0.3 s` liên tục bị vượt qua dẫn tới `ABORT` đột ngột.
- **Biện pháp khắc phục:** Khai báo tường minh `transform_tolerance: 2.0` cho cả `local_costmap` và `global_costmap` trong `config/nav2_robot3.yaml`; sau cấu hình này, robot hoàn thành ổn định chuỗi `A → B → C`.

### 4.2. Liên hệ giữa trạng thái phần cứng, cảm biến và ổn định hệ thống
1. **Chế độ tiết kiệm điện LiDAR trên dock:** Khi `is_docked: true`, TurtleBot 4 tự dừng motor LiDAR (`/scan` = 0 Hz). Vì AMCL chỉ cập nhật và phát `map → odom` khi nhận được dữ liệu quét LiDAR, việc kéo `2D Pose Estimate` khi robot chưa rời dock (hoặc chưa bật motor bằng `/robot3/start_motor`) sẽ không thể định vị.
2. **Giám sát sức khỏe Create 3 qua đồ thị ROS 2:** Dấu hiệu chắc chắn nhất khi Create 3 bị treo hoặc đứt kết nối `usb0` là sự biến mất đồng thời của `/battery_state`, `/wheel_status` và `SUBSCRIPTION` của `zenoh_bridge_ros2dds` trên `/cmd_vel` (dù `/scan` từ RPi vẫn có thể còn).
3. **Tối ưu tài nguyên tính toán trên laptop:** `RViz2` (đồ họa 3D OpenGL) tiêu tốn lượng lớn CPU/GPU và có thể crash (`SIGSEGV`, exit code `-11`) trên GPU tích hợp khi tải cao; việc tắt `RViz2` sau khi đã hoàn tất `2D Pose Estimate` không ảnh hưởng tới Localization/Nav2 mà còn giảm độ trễ xử lý TF đáng kể — yếu tố sống còn khi mở rộng lên nhiều robot cùng chạy trên 1 máy tính.

---

## Phần Ôn tập tổng hợp (thực hiện sau khi hoàn thành cả 4 Module)

1. Giải thích mối quan hệ giữa `package.xml`, `setup.py`, `ament_index` và cơ chế `--symlink-install` trong vòng đời phát triển một package `ament_python`.
2. Phân tích tại sao việc dùng `create_subscription(..., 10)` mặc định cho `/robot3/amcl_pose` lại gây sai số đo khoảng cách ở chặng đầu tiên, và giải thích vai trò của `time.monotonic()` cùng Quaternion 2D trong `task_runner.py`.
3. Dựa trên công thức phân rã $T_{\text{actual}}$ và số liệu thực nghiệm `A → B → C` (`+31%`, `+40%`, `+57%`), phân tích những yếu tố nào cần đưa vào hàm ước lượng chi phí thời gian cho hệ thống điều phối nhiều TurtleBot 4.
4. Tại sao lỗi `Transform data too old when converting from map to odom` vẫn xảy ra ở độ lệch `0.47 s` sau khi đã tăng `FollowPath.transform_tolerance`, và tại sao việc đặt `transform_tolerance: 2.0` trong `local_costmap` lại khắc phục được lỗi này?

# Tài liệu Học sâu & Ôn tập Day 02 — TurtleBot 4 thực tế (`/robot3`)

> **Ngày thực hành:** 2026-12-21  
> **Phạm vi:** Toàn bộ kiến thức từ gốc đến ngọn của buổi thực hành trên robot thật `/robot3` (Phần cứng & mạng Zenoh, cú pháp ROS 2, Driving, SLAM, Localization/AMCL, Navigation/Nav2 và 3 lỗi debug thực tế).

---

## Prompt mở đầu khi đưa vào Gemini Gem / Notebook

```text
Hãy dạy tôi toàn bộ nội dung trong file day02_turtlebot4_lab_review.md theo đúng trình tự từng Module (từ Module 1 đến Module 5).
Chưa kiểm tra tổng hợp vội — ở mỗi Module, hãy:
1. Giảng kỹ từ gốc (tại sao có nó, cơ chế hoạt động thế nào, gắn trực tiếp với các lệnh và lỗi tôi đã gặp trên /robot3).
2. Đúc kết ngắn 2–3 ý cốt lõi nhất của Module đó.
3. Hỏi nhẹ 1 câu ngắn để kiểm tra xem tôi đã nắm bản chất Module đó chưa, rồi chờ tôi trả lời xong mới sang Module tiếp theo.
Chỉ sau khi xong cả 5 Module mới chuyển sang phần Ôn tập tổng hợp cuối bài.
Bắt đầu với Module 1.
```

---

## Module 1 — Kiến trúc phần cứng & Mạng thực tế tại lab (Create 3, RPi, CycloneDDS, Zenoh)

### 1.1. Ba lớp phần cứng của một con TurtleBot 4 Standard
- **Đế iRobot Create 3 (tầng dưới — "đôi chân"):**
  - Chứa 2 động cơ bánh xe, encoder đếm vòng quay (tạo `odom`), IMU, cảm biến va chạm (`bumper`), cảm biến rơi bánh (`wheel_drop`), và cảm biến hồng ngoại (IR) để tự vào dock sạc.
  - Create 3 chạy firmware ROS 2 (FastDDS) nhưng tài nguyên tính toán nhỏ, chỉ lo điều khiển bánh xe & an toàn cơ bản — **không chạy** SLAM hay Nav2.
- **Raspberry Pi 4 (tầng giữa — "cầu nối cảm biến"):**
  - Nối với Create 3 qua cáp USB (`usb0`, mạng nội bộ `192.168.186.x`).
  - Đọc LiDAR 2D (`/scan`), camera OAK-D, chạy node trung gian `create3_repub` (chuyển tiếp dữ liệu Create 3 ra namespace `/robot3/...`) và `robot_state_publisher` (phát khung hình học thân xe).
- **Laptop của bạn (tầng trên — "bộ não trung tâm"):**
  - Ubuntu 24.04 + **ROS 2 Jazzy**. Chạy các phần mềm nặng: RViz2, SLAM Toolbox, AMCL, Nav2, và sau này là thuật toán phân nhiệm đa robot cho KLTN.

### 1.2. Tại sao phải dùng `CycloneDDS` + `zenoh-bridge-ros2dds`?
- **DDS là gì?** Trong ROS 2, các chương trình (Node) không gọi hàm trực tiếp của nhau mà gửi/nhận tin nhắn qua một lớp trung gian gọi là **DDS** (giống hệ thống bưu điện tự động). **`rmw_cyclonedds_cpp` (CycloneDDS)** là một cài đặt DDS rất ổn định.
- **Tại sao không cho CycloneDDS chạy thẳng qua Wi-Fi lab?**  
  DDS mặc định dùng gói tin quảng bá (*UDP multicast*) để các máy tự tìm thấy nhau. Với 5 robot + nhiều laptop trên Wi-Fi lab, multicast gây bão mạng, rớt gói và thậm chí đẩy hàng trăm service của laptop xuống làm treo đế Create 3 (đèn vòng đỏ đứng yên).
- **Giải pháp của lab (`/home/ton/ros2_ws/turtlebot4_zenoh_setup`):**
  ```text
  [Laptop: ROS 2 Jazzy] ──(CycloneDDS khóa trên lo)──> [Zenoh Peer: lệnh tb]
                                                               │
                                                      Wi-Fi (TCP :7447)
                                                               │
  [Create 3 Base] <──(CycloneDDS khóa trên usb0)── [RPi: Zenoh Router]
  ```
  - Laptop khóa CycloneDDS chỉ chạy nội bộ (`lo`, `127.0.0.1`). RPi khóa CycloneDDS chỉ chạy trên dây `usb0`.
  - Hai đầu cầu **`zenoh-bridge-ros2dds v1.9.0`** (cùng phiên bản) nối nhau qua đúng 1 kết nối TCP cổng `7447` tới IP của robot (`10.11.63.171–175` cho `/robot1`–`/robot5`).
  - File `laptop/zenoh_both.json5` chỉ cho đi qua các interface khớp regex `^/robot[0-9]+/.*$` và chặn `service_servers: ["^$"]` để không đẩy service nặng từ laptop xuống Create 3.
- **Hệ quả quan trọng cần hiểu:** Khi chỉ bật `tb`, gõ `ros2 node list` trên laptop chỉ thấy `/zenoh_bridge_ros2dds` dù `ros2 topic list` thấy đủ 31 topics của `/robot3` — vì toàn bộ node thực đang chạy bên RPi/Create 3, còn `/zenoh_bridge_ros2dds` đóng vai trò đại diện (proxy) trên laptop.

---

## Module 2 — Cú pháp lệnh ROS 2 & Điều khiển cơ bản (Driving)

### 2.1. Quy luật chung của mọi câu lệnh `ros2`
Mọi lệnh ROS 2 đều theo khung:
```text
ros2 <đối_tượng> <hành_động> <tên> [--ros-args -r <đổi_tên> -p <tham_số>]
```
- **4 loại đối tượng giao tiếp cốt lõi:**
  - `node`: một tiến trình thực hiện một nhiệm vụ (ví dụ `amcl`, `planner_server`).
  - `topic`: kênh truyền dữ liệu 1 chiều liên tục (Pub → Sub), ví dụ `/robot3/scan`, `/robot3/odom`, `/robot3/cmd_vel`.
  - `service`: hỏi – đáp đồng bộ 1 lần, xong ngay (Client ↔ Server), ví dụ `/robot3/start_motor`.
  - `action`: tác vụ chạy dài có gửi tiến độ (feedback), có thể hủy giữa chừng và trả kết quả cuối, ví dụ `/robot3/undock`, `/robot3/dock`, `/robot3/navigate_to_pose`.
- **Các cờ trong `--ros-args`:**
  - `-r cũ:=mới` (*remap*): đổi tên topic/TF mà node dùng (ví dụ `-r cmd_vel:=/robot3/cmd_vel`, `-r /tf:=/robot3/tf`).
  - `-p tên:=giá_trị` (*parameter*): truyền tham số cấu hình lúc chạy (ví dụ `-p speed:=0.2 -p turn:=0.35`).
- **`ros2 launch <gói> <file.launch.py> arg:=val`:** Khởi chạy đồng loạt nhiều node kèm file cấu hình `.yaml` và luật remap định sẵn.

### 2.2. Tại sao `/robot3/cmd_vel` trên ROS 2 Jazzy cần `-p stamped:=true`?
- Trên ROS 2 Humble cũ, `cmd_vel` dùng `geometry_msgs/msg/Twist` (chỉ có vận tốc thẳng `linear.x` và vận tốc góc `angular.z`).
- Trên **ROS 2 Jazzy**, `/robot3/cmd_vel` dùng **`geometry_msgs/msg/TwistStamped`** (có thêm `header.stamp` và `frame_id`). Lý do: khi truyền qua mạng Wi-Fi có độ trễ, có dấu thời gian giúp bộ điều khiển biết lệnh nào quá cũ để bỏ qua, an toàn hơn. (Topic `/robot3/cmd_vel_unstamped` chỉ để tương thích ngược.)
- Do đó lệnh lái tay chuẩn là:
  ```bash
  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
    -r cmd_vel:=/robot3/cmd_vel -p stamped:=true -p frame_id:=base_link \
    -p speed:=0.2 -p turn:=0.35
  ```

### 2.3. Cơ chế Dock / Undock
- `/robot3/dock` của Create 3 dùng **cảm biến hồng ngoại (IR)** cục bộ trước mặt dock (kiểm tra bằng `ros2 topic echo /robot3/dock_status` → `dock_visible: true/false`), **không dùng bản đồ**. Muốn về dock từ xa trong KLTN phải dùng Nav2 lái tới điểm chờ trước dock rồi mới gọi `/robot3/dock`.

---

## Module 3 — Bản đồ (SLAM), Định vị (AMCL) và Cây tọa độ TF (`map → odom → base_link`)

### 3.1. Tại sao cần tách 2 giai đoạn: SLAM (vẽ bản đồ) → Localization/AMCL (định vị)?
- **Giai đoạn 1 — SLAM (`slam_toolbox`):** Dùng khi **chưa có bản đồ**. Robot vừa di chuyển vừa ghép các tia LiDAR (`/robot3/scan`) dựa trên odometry (`/robot3/odom`) và đóng vòng lặp (*loop closure*) để vẽ ra bản đồ lưới chiếm chỗ (`/robot3/map`, `0.05 m/ô`).
  - Lưu bản đồ bằng `map_saver_cli` (bắt buộc truyền `-t /robot3/map` vì có namespace): sinh ra `maps/lab_map.yaml` (metadata: `resolution`, `origin`, `occupied_thresh`, `free_thresh`) và `maps/lab_map.pgm` (ảnh xám: trắng = trống, đen = tường, xám = chưa biết).
  - **Vẽ xong bắt buộc tắt `slam.launch.py`** trước khi sang bước định vị.
- **Giai đoạn 2 — Localization (`map_server` + `amcl`):** Dùng khi **đã có bản đồ tĩnh `lab_map.yaml`**.
  - `map_server`: đọc `lab_map.yaml` và phát lại lên `/robot3/map`.
  - **AMCL** (*Adaptive Monte Carlo Localization* — bộ lọc hạt): trả lời câu hỏi *"Robot đang đứng ở đâu trên bản đồ có sẵn?"*. Khi bạn kéo `2D Pose Estimate` (`/robot3/initialpose`), AMCL rải hàng trăm hạt giả thuyết (chấm xanh lá) quanh vị trí đó; khi robot đi hơn `0.25 m` hoặc xoay hơn `0.2 rad` (~11.5°), các hạt nào khớp với tia LiDAR thật sẽ được giữ lại và hội tụ chặt quanh thân xe.

### 3.2. Bản chất cây TF `map → odom → base_link → rplidar_link`
- **TF (Transform)** là hệ thống quản lý vị trí & hướng giữa các hệ trục tọa độ của robot theo thời gian.
- **Khung tĩnh (`/robot3/tf_static`):** Quan hệ cứng không đổi theo thời gian, ví dụ `base_link → rplidar_link` (vị trí gắn LiDAR so với tâm xe).
- **Khung động (`/robot3/tf`):**
  - `odom → base_link`: do Create 3 tính từ encoder bánh xe + IMU. **Ưu điểm:** cập nhật nhanh, cực mượt, liên tục. **Nhược điểm:** bị trôi (*drift*) dần do trượt bánh.
  - `map → odom`: do SLAM (lúc vẽ map) hoặc AMCL (lúc tự hành) phát ra để **bù độ trôi của `odom`**.
- **Tại sao không để SLAM/AMCL phát thẳng `map → base_link`?**  
  Vì SLAM/AMCL tính chậm hơn và mỗi lần khớp lại bản đồ/đóng vòng lặp sẽ có bước nhảy đột ngột. Nếu phát thẳng `map → base_link`, bộ điều khiển bám quỹ đạo cục bộ sẽ bị giật. Tách `map → odom → base_link` giúp điều khiển cục bộ luôn mượt theo `odom`, còn tọa độ toàn cục trên `map` vẫn chính xác nhờ `map → odom`.
- **Tại sao không được chạy SLAM và AMCL cùng lúc?** Vì cả hai cùng phát `map → odom` lên `/robot3/tf`, gây xung đột TF khiến robot nhảy loạn xạ trên bản đồ.

---

## Module 4 — Kiến trúc tự hành (Nav2), Lifecycle Node và Lập trình gửi Goal

### 4.1. Luồng xử lý bên trong Nav2
Khi bạn gửi một mục tiêu đích (bằng nút `Nav2 Goal` trên RViz2 hoặc qua Action `/robot3/navigate_to_pose`):
1. `bt_navigator` (Behavior Tree): điều phối toàn bộ kịch bản đi tới đích và gọi recovery (xoay/lùi/xóa costmap) nếu bị kẹt.
2. `global_costmap` & `local_costmap`: kết hợp bản đồ tĩnh `/robot3/map` với tia LiDAR thời gian thực `/robot3/scan`, phình to vùng đệm an toàn (*inflation*) quanh vật cản.
3. `planner_server`: tìm đường đi toàn cục (*Global Path* — đường đỏ trên RViz2) trên `global_costmap`.
4. `controller_server`: bám theo đường đỏ và tránh vật cản động trên `local_costmap` → xuất `/robot3/cmd_vel_nav`.
5. `velocity_smoother`: làm mượt gia tốc/vận tốc để xe không giật → xuất `/robot3/cmd_vel_smoothed`.
6. *(Mặc định Jazzy)* `collision_monitor` nhận `cmd_vel_smoothed` → xuất `/robot3/cmd_vel`. *(Tại lab qua Zenoh, ta đã remap thẳng `velocity_smoother` → `/robot3/cmd_vel` trong `scripts/nav2_robot.launch.py` để gỡ nút thắt.)*

### 4.2. Lifecycle Node (`unconfigured → inactive → active`)
- Các node Nav2 là **Lifecycle Node** (có vòng đời quản lý bởi `lifecycle_manager_navigation`), không tự chạy ngay khi bật mà chuyển từng trạng thái theo thứ tự để đảm bảo an toàn (chỉ `active` khi bản đồ và TF sẵn sàng).
- **Bài học thực tế:** Nếu bật `nav2.launch.py` *trước* khi kéo `2D Pose Estimate`, `planner_server` chờ `map → odom` bị timeout và kẹt ở `inactive` → toàn bộ chuỗi node phía sau cũng `inactive` → bấm `Nav2 Goal` không có tác dụng.

### 4.3. Gửi Goal bằng code Python (`scripts/send_nav_goal.py`)
- Là bước đệm trực tiếp cho KLTN: thay vì click tay từng robot trên RViz2, thuật toán phân nhiệm đa robot sẽ tạo `ActionClient` gọi vào `/<ns>/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`), gửi tọa độ `(x, y)` + góc `yaw` đổi sang quaternion `(0, 0, sin(yaw/2), cos(yaw/2))` trong khung `map`, và theo dõi tiến độ qua `feedback_callback`.

---

## Module 5 — QoS & 3 Case Debug thực tế từ nguyên nhân gốc

### 5.1. QoS (Quality of Service) cốt lõi cần nắm
- **Reliability:** `RELIABLE` (đảm bảo không mất gói, gửi lại nếu rớt — dùng cho `map`, `cmd_vel`, `action`) vs. `BEST_EFFORT` (ưu tiên tốc độ mới nhất, bỏ qua gói rớt — dùng cho cảm biến `/scan`).
- **Durability:**
  - `VOLATILE` (như radio trực tiếp): subscriber mở sau không nhận lại tin cũ.
  - `TRANSIENT_LOCAL` (như bảng thông báo dán tường): publisher giữ lại tin cũ (`History: KEEP_LAST(N)`) để subscriber mở sau vẫn đọc được (dùng cho `/map`, `/tf_static`).

### 5.2. Tổng hợp 3 lỗi thực tế đã gặp & cách chẩn đoán trên `/robot3`
1. **`/robot3/dock` treo mãi ở `Goal accepted` (`EXECUTING`):**
   - *Chẩn đoán:* So `/robot3/dock_status` (đóng băng timestamp cũ) với `/robot3/_do_not_use/dock_status` (vẫn nhảy giây mới).
   - *Bản chất:* Create 3 vẫn khỏe, nhưng lớp chuyển tiếp `create3_repub` trên RPi bị kẹt kênh dock. Đặt tay robot khớp chân sạc là xong, không ảnh hưởng lái/SLAM/Nav2.
2. **`RobotModel` trên RViz2 báo đỏ `No transform from [bump_* / button_* / cliff_*]`:**
   - *Chẩn đoán:* `ros2 topic info -v /robot3/tf_static` cho thấy `zenoh_bridge_ros2dds` giữ cache `TRANSIENT_LOCAL` với `History: KEEP_LAST (1)`.
   - *Bản chất:* Bridge chỉ giữ đúng 1 gói `tf_static` cuối cùng → các khớp tĩnh phụ phát ở gói trước bị thiếu trong RViz2 mở sau. Không ảnh hưởng Nav2 miễn còn `rplidar_link`, `base_link`, `odom`, `map`.
3. **Nav2 vẽ đường đỏ, `Feedback: active`, nhưng robot đứng yên:**
   - *Chẩn đoán:* Đo đồng thời 3 topic trong đường ống vận tốc → `/robot3/cmd_vel_nav` (50 gói) → `/robot3/cmd_vel_smoothed` (50 gói) → `/robot3/cmd_vel` (**0 gói**).
   - *Bản chất:* `collision_monitor` chặn toàn bộ lệnh đầu ra qua Zenoh. Khắc phục sạch bằng wrapper `scripts/nav2_robot.launch.py` + `config/nav2_robot3.yaml` nối thẳng `velocity_smoother` → `/robot3/cmd_vel` (`local_costmap` & `controller_server` vẫn tránh vật cản bình thường).

---

## Phần Ôn tập tổng hợp (chỉ làm SAU KHI đã học xong cả 5 Module)

1. Vẽ lại bằng lời toàn bộ đường đi của 1 lệnh di chuyển từ lúc bạn bấm `Nav2 Goal` trên RViz2 cho tới khi 2 bánh xe Create 3 quay (đi qua những node, topic và cầu nối mạng nào?).
2. Tại sao phải tắt SLAM trước khi bật AMCL, và tại sao cả hai đều không phát thẳng `map → base_link`?
3. Giải thích khác biệt giữa `VOLATILE` và `TRANSIENT_LOCAL` bằng ví dụ thực tế của `/robot3/scan` và `/robot3/tf_static` hôm nay.
4. Khi mở rộng lên 5 robot (`/robot1` .. `/robot5`) chạy cùng 1 bản đồ `lab_map.yaml` cho KLTN, điểm giới hạn lớn nhất của kiến trúc Nav2 độc lập từng xe là gì (khi 2 xe đi ngược chiều trong lối hẹp), và bài toán phân nhiệm có xét bất định (*Liu et al., 2021*) sẽ cần lấy những dữ liệu thực tế nào từ mỗi robot?

# Ôn tập Ngày 01 — TurtleBot 4 thực tế (Driving, SLAM, Navigation trên `/robot3`)

> **Ngày thực hành:** 2026-12-21  
> **Mục tiêu:** Nắm vững luồng ROS 2 Jazzy + Zenoh + CycloneDDS, điều khiển, tạo bản đồ (SLAM) và tự hành (Localization + Nav2) trên robot thật `/robot3`, làm nền tảng cho KLTN điều phối 5 robot TurtleBot 4.

---

## Prompt mẫu để tải file này lên Gemini Web ôn tập tương tác

```text
Hãy đóng vai một giảng viên hướng dẫn Robotics/ROS 2 nghiêm khắc nhưng dễ hiểu.
Dựa trên file ghi chú thực hành ngày 01 đính kèm, hãy kiểm tra mức độ hiểu bản chất của tôi qua từng câu hỏi một (chỉ hỏi 1 câu mỗi lượt, không đưa đáp án trước).
Sau mỗi câu trả lời của tôi:
1. Đánh giá ngắn gọn đúng/thiếu/nhầm ở đâu (theo bản chất kỹ thuật, không nịnh).
2. Nếu tôi trả lời mơ hồ, hãy hỏi xoáy thêm 1 câu phụ để tôi tự hiểu gốc vấn đề.
3. Chuyển sang câu tiếp theo, ưu tiên nối kiến thức hôm nay với bài toán điều phối đa robot (5 TurtleBot 4) của KLTN.
Bắt đầu bằng Câu 1.
```

---

## 1. Tóm tắt kiến trúc & kết quả thực hành hôm nay

### 1.1. Kiến trúc mạng Laptop ↔ TurtleBot 4
- **Hệ điều hành & ROS 2:** Ubuntu 24.04 + **ROS 2 Jazzy**, RMW **`rmw_cyclonedds_cpp`**, `ROS_DOMAIN_ID=0`.
- **Cơ chế cô lập mạng qua Eclipse Zenoh (`zenoh-bridge-ros2dds v1.9.0`):**
  ```text
  [Laptop: ROS 2 Jazzy] ──(CycloneDDS trên lo)──> [Zenoh Peer: tb]
                                                         │
                                                Wi-Fi (TCP :7447)
                                                         │
  [Create 3 Base] <──(CycloneDDS trên usb0)── [RPi: Zenoh Router]
  ```
- **Tại sao `ros2 node list` trên laptop chỉ thấy `/zenoh_bridge_ros2dds` (trước khi bật SLAM/Nav2)?**  
  Các node thực (`create3_repub`, `rplidar_composition`, `robot_state_publisher`, ...) chạy trong RPi/Create 3 ở mạng `usb0` cô lập. Laptop chỉ thấy một proxy duy nhất là `/zenoh_bridge_ros2dds` chuyển tiếp các topic/service/action khớp regex `^/robot[0-9]+/.*$` (`laptop/zenoh_both.json5`). Điều này ngăn bão multicast DDS qua Wi-Fi và ngăn đẩy ~170 service của laptop xuống làm treo Create 3.

### 1.2. Phần 1 — Driving your TurtleBot 4
- **Khác biệt quan trọng trên ROS 2 Jazzy:**
  - `/robot3/cmd_vel` dùng kiểu **`geometry_msgs/msg/TwistStamped`** (có `header.stamp` và `frame_id`, chống lệnh trễ mạng).
  - `/robot3/cmd_vel_unstamped` dùng kiểu `geometry_msgs/msg/Twist`.
  - Khi lái bằng `teleop_twist_keyboard` vào `/robot3/cmd_vel`, bắt buộc truyền `-p stamped:=true -p frame_id:=base_link`.
- **Cơ chế Dock / Undock:**
  - Action `/robot3/dock` và `/robot3/undock` của Create 3 dùng **cảm biến hồng ngoại (IR)** cục bộ trước mặt dock (kiểm chứng bằng `dock_visible: true/false` trên `/robot3/dock_status`), **không dùng bản đồ**. Muốn về dock từ xa phải dùng Nav2 lái tới trước mặt dock rồi mới gọi `/robot3/dock`.

### 1.3. Phần 2 — Generating a Map (SLAM)
- **Node:** `/robot3/slam_toolbox` (chạy trên laptop qua `turtlebot4_navigation slam.launch.py namespace:=/robot3`).
- **Luồng dữ liệu:** Subscribe `/robot3/scan` (~8 Hz) + `/robot3/tf` (`odom → base_link`) + `/robot3/tf_static` (`base_link → rplidar_link`) → chạy scan-matching & loop-closure → Publish `/robot3/map` (`OccupancyGrid`, `0.05 m/pixel`, QoS `TRANSIENT_LOCAL`) và phát biến đổi **`map → odom`**.
- **Lưu bản đồ:** Khi có namespace, bắt buộc truyền `-t /robot3/map` cho `map_saver_cli`.
  - Kết quả đã lưu: `ROS2/Turtlebot4-learning/maps/lab_map.yaml` + `lab_map.pgm` (`137 × 406` pixel ≈ `6.85 m × 20.3 m`).

### 1.4. Phần 3 — Navigation (Localization + Nav2)
- **Tách biệt 2 tầng (bắt buộc tắt SLAM trước khi bật Localization để tránh 2 nguồn cùng phát `map → odom`):**
  1. **Localization (`localization.launch.py`):** `map_server` (phát `/robot3/map`) + `amcl` (bộ lọc hạt nhận `/robot3/scan`, `/robot3/odom`, `/robot3/initialpose` → phát `map → odom`).
  2. **Navigation (`nav2_robot.launch.py`):** `global_costmap` / `local_costmap` → `planner_server` (đường toàn cục) → `controller_server` (bám đường & tránh vật cản cục bộ) → `velocity_smoother` → `/robot3/cmd_vel` → Create 3.
- **Định vị ban đầu (`2D Pose Estimate`):** Không cần kéo khít 100%; chỉ cần khớp tương đối theo tia `LaserScan` và tường đen, khi robot di chuyển quá ngưỡng `update_min_d = 0.25 m` hoặc `update_min_a = 0.2 rad` (~11.5°), AMCL sẽ tự hội tụ.
- **Giao tiếp lập trình cho KLTN:** Script `ROS2/Turtlebot4-learning/proj/send_nav_goal.py` gửi tọa độ `(x, y, yaw)` trong khung `map` trực tiếp tới Action `/robot3/navigate_to_pose`.

---

## 2. Ba lỗi thực tế đã Debug từ nguyên nhân gốc hôm nay

| # | Hiện tượng | Lệnh chẩn đoán đã dùng | Nguyên nhân gốc | Cách xử lý |
| :--- | :--- | :--- | :--- | :--- |
| **1** | Gửi `/robot3/dock` báo `Goal accepted` rồi treo mãi ở `EXECUTING` | `ros2 topic echo /robot3/dock_status --once` so với `/robot3/_do_not_use/dock_status`, kiểm tra `/robot3/dock/_action/status` | Đế Create 3 vẫn sống, nhưng node trung gian `create3_repub` trên RPi bị kẹt kênh chuyển tiếp `dock` / `dock_status` | Đặt tay robot khớp chân tiếp điểm lên dock khi cần sạc (không ảnh hưởng tới lái tay, SLAM hay Nav2) |
| **2** | `RobotModel` trên RViz2 báo đỏ `No transform from [bump_* / button_* / ...]` | `ros2 topic info -v /robot3/tf_static` | `zenoh-bridge-ros2dds` giữ cache `TRANSIENT_LOCAL` của `/robot3/tf_static` với `History: KEEP_LAST (1)` → các gói static transform phát trước bị mất khi RViz2 mở sau | Không ảnh hưởng Nav2 miễn còn `rplidar_link`, `base_link`, `odom`, `map` |
| **3** | Nav2 vẽ đường đỏ, `Feedback: active`, nhưng robot đứng yên (và lần đầu `planner_server` kẹt `inactive`) | `ros2 lifecycle get`, đo đồng thời `/robot3/cmd_vel_nav`, `/robot3/cmd_vel_smoothed`, `/robot3/cmd_vel` | (a) Bật Nav2 trước khi có `2D Pose Estimate` làm `planner_server` kẹt `inactive`. (b) `collision_monitor` nhận 50 gói `cmd_vel_smoothed` nhưng xuất **0 gói** ra `/robot3/cmd_vel` | (a) Đặt `2D Pose Estimate` trước rồi mới bật Nav2. (b) Tạo `nav2_robot.launch.py` + `nav2_robot3.yaml` remap thẳng `cmd_vel_smoothed → cmd_vel` |

---

## 3. Bộ 10 câu hỏi kiểm tra bản chất

1. **Kiến trúc Zenoh:** Nếu bỏ `zenoh-bridge-ros2dds` và cho 5 con TurtleBot 4 chạy CycloneDDS trực tiếp qua Wi-Fi lab, những rủi ro kỹ thuật nào có thể xảy ra?
2. **Namespace & Regex:** Tại sao trong `zenoh_both.json5` lại phải chặn `service_servers: ["^$"]` và chỉ cho phép `^/robot[0-9]+/.*$`?
3. **`TwistStamped` vs `Twist`:** Thêm `header.stamp` vào `cmd_vel` giải quyết bài toán thực tế gì khi điều khiển robot qua mạng Wi-Fi có độ trễ hoặc rớt gói?
4. **Cây TF `map → odom → base_link`:** Tại sao trong ROS 2 người ta tách riêng khung `odom` và khung `map` mà không để SLAM/AMCL phát thẳng `map → base_link`?
5. **Xung đột TF:** Điều gì xảy ra nếu bạn quên tắt `slam.launch.py` mà bật luôn `localization.launch.py` (AMCL)?
6. **QoS thực tế:** Giải thích sự khác nhau giữa `VOLATILE` và `TRANSIENT_LOCAL`, và giải thích tại sao `KEEP_LAST(1)` trên `/robot3/tf_static` lại gây mất khớp tĩnh trong RViz2.
7. **Lifecycle Node:** Trong Nav2, vì sao phải dùng *Lifecycle Node* (`unconfigured → inactive → active`) thay vì node ROS 2 thông thường? Liên hệ với lỗi `planner_server` bị kẹt `inactive` hôm nay.
8. **Đường ống `cmd_vel`:** Trình bày vai trò của từng khâu trong chuỗi `planner_server → controller_server → velocity_smoother → collision_monitor → Create 3`. Khi ta bỏ qua `collision_monitor`, robot có còn tự tránh vật cản không? Vì sao?
9. **Docking vs Navigation:** Trong KLTN có bài toán robot hết pin tự về sạc, bạn sẽ thiết kế luồng kết hợp giữa `/robotN/battery_state`, `/robotN/navigate_to_pose`, `/robotN/dock_status` và `/robotN/dock` như thế nào?
10. **Mở rộng lên 5 robot (KLTN):** Với script `send_nav_goal.py` vừa viết, nếu có 5 robot (`/robot1` .. `/robot5`) cùng chạy Nav2 trên 1 bản đồ chung `lab_map.yaml`, đâu là giới hạn lớn nhất của Nav2 độc lập từng xe khi 2 robot đi ngược chiều nhau trong hành lang hẹp? (Gợi ý: liên hệ tới bài toán điều phối đa robot & bất định chuyển động trong *Liu et al., IEEE T-ASE 2021*.)

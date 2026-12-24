# Sổ tay Chẩn đoán & Xử lý Lỗi Thực tế (TurtleBot 4 — ROS 2 Jazzy + Zenoh)

Tài liệu tổng hợp **7 lỗi thực tế đã gặp và xử lý dứt điểm từ nguyên nhân gốc** trong quá trình thực nghiệm trên `/robot3` (21–22/12/2026), kèm lệnh chẩn đoán chuẩn và cách khắc phục.

---

## Bảng tra cứu nhanh

| # | Hiện tượng | Lệnh kiểm tra chuẩn | Nguyên nhân gốc | Cách xử lý |
| :--- | :--- | :--- | :--- | :--- |
| **1** | Bật `tb robot3` rồi nhưng `ros2 topic list` không thấy `/robot3/...` | `ss -tnp \| grep 7447` và `ping <ROBOT_IP>` | Robot chưa bật/chưa khởi động xong (45–60s), hoặc IP robot chưa khớp trong danh sách `ROBOTS` của `laptop/tb_all.sh` | Kiểm tra nguồn robot (đợi đèn trắng sáng), kiểm tra IP trong `laptop/tb_all.sh` rồi khởi động lại `tb <robot>` (ví dụ `tb robot3` hoặc `tb robot1 robot3`) |
| **2** | Kéo `2D Pose Estimate` nhưng không hiện robot & không thấy `LaserScan` | `ros2 topic echo /robot3/dock_status --once` và `ros2 topic echo /robot3/scan --once` | Robot đang ở trên dock (`is_docked: true`), chế độ tiết kiệm điện tự tắt motor LiDAR (`/scan` = 0 Hz) nên AMCL không phát `map → odom` | Cho robot rời dock (`undock`), hoặc bật motor LiDAR bằng `ros2 service call /robot3/start_motor std_srvs/srv/Empty "{}"` |
| **3** | `RobotModel` trên RViz2 báo đỏ `No transform from [bump_* / button_* / cliff_*]` | `ros2 topic info -v /robot3/tf_static` | `zenoh_bridge_ros2dds` giữ cache `TRANSIENT_LOCAL` của `/robot3/tf_static` với `History: KEEP_LAST (1)` → mất các gói khớp tĩnh phát trước | **Không ảnh hưởng** tới SLAM hay Nav2 miễn `rplidar_link`, `base_link`, `odom`, `map` còn đủ; có thể bỏ qua |
| **4** | Bật Nav2 nhưng `Navigation: inactive`, bấm `Nav2 Goal` không phản hồi | `ros2 lifecycle get /robot3/planner_server` | Bật `nav2` *trước* khi kéo `2D Pose Estimate` → `planner_server` chờ `map → odom` bị timeout và kẹt ở `inactive` | Luôn kéo `2D Pose Estimate` trước khi bật Nav2; hoặc kích hoạt lại nhanh: `ros2 service call /robot3/lifecycle_manager_navigation/manage_nodes nav2_msgs/srv/ManageLifecycleNodes "{command: 0}"` |
| **5** | Nav2 vẽ đường đỏ, `Feedback: active`, nhưng robot đứng yên tại chỗ | Đo đồng thời `/robot3/cmd_vel_nav`, `/robot3/cmd_vel_smoothed`, `/robot3/cmd_vel` | Node `collision_monitor` chặn đầu ra (`cmd_vel_smoothed` có 50 gói nhưng `/robot3/cmd_vel` có **0 gói**) khi chạy qua Zenoh | Luôn chạy Nav2 qua wrapper [`scripts/nav2_robot.launch.py`](../scripts/nav2_robot.launch.py) + [`config/nav2_robot3.yaml`](../config/nav2_robot3.yaml) để remap thẳng `velocity_smoother` → `/<ns>/cmd_vel` |
| **6** | Robot đang chạy tới gần đích thì đột ngột dừng (`status=6 ABORTED`) | Xem log Terminal Nav2: `Transform data too old when converting from map to odom` | `local_costmap` & `global_costmap` mặc định dùng `transform_tolerance = 0.3s`, quá chặt so với độ trễ TF qua Wi-Fi/Zenoh (`0.45–0.75s`) | Đã thêm `transform_tolerance: 2.0` vào `local_costmap` và `global_costmap` trong [`config/nav2_robot3.yaml`](../config/nav2_robot3.yaml); tắt RViz2 khi chạy tự động để giảm tải CPU |
| **7** | Đế Create 3 mất phản hồi (`battery_state` & `wheel_status` biến mất, `cmd_vel` mất subscriber) | `ros2 topic info -v /robot3/cmd_vel` (mất `SUBSCRIPTION` của `zenoh_bridge_ros2dds`) | Đế Create 3 bị treo (đèn đỏ đứng yên) hoặc mất kết nối USB tạm thời | Kiểm tra đèn vòng Create 3 (đỏ nhấp nháy = hết pin → đặt lên dock; đỏ đứng yên → khởi động lại đế Create 3, đợi đèn trắng sáng ổn định 45–60s rồi bật lại `tb` 1 lần) |

---

## Lưu ý nhỏ khi code Python ROS 2 với TurtleBot 4
- **Topic `/<ns>/cmd_vel` trên ROS 2 Jazzy là `TwistStamped`** (không phải `Twist`). Khi chạy `teleop_twist_keyboard` bắt buộc thêm `-p stamped:=true -p frame_id:=base_link`.
- **Topic `/<ns>/amcl_pose` dùng QoS `TRANSIENT_LOCAL`:** Nếu tạo subscriber bằng mặc định (`VOLATILE`), khi robot đang đứng yên sẽ không nhận được vị trí ban đầu. Xem cách cấu hình đúng `QoSProfile(durability=DurabilityPolicy.TRANSIENT_LOCAL)` trong [`ros2_ws/src/tb4_task_demo/tb4_task_demo/task_runner.py`](../ros2_ws/src/tb4_task_demo/tb4_task_demo/task_runner.py).
- **RViz2 crash (`exit code -11`):** Có thể xảy ra trên GPU Intel khi tải nặng; RViz2 tắt **không ảnh hưởng** tới Localization hay Nav2. Khi chạy kịch bản tự động (`task_runner`), có thể tắt RViz2 sau khi đặt `2D Pose Estimate` để máy nhẹ hơn và TF ổn định hơn.

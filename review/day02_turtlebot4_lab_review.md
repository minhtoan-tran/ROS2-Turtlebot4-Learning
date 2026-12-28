# Sổ tay Kỹ thuật — Day 02: Hạ tầng ROS 2 Jazzy, Mạng Zenoh, SLAM, AMCL và Kiến trúc Nav2 trên TurtleBot 4

> **Ngày thực nghiệm:** 2026-12-21  
> **Nền tảng kiểm chứng:** Ubuntu 24.04, ROS 2 Jazzy, CycloneDDS (`rmw_cyclonedds_cpp`), Eclipse Zenoh (`zenoh-bridge-ros2dds v1.9.0`), TurtleBot 4 Standard (`/robot3`).  
> **Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh:** Sau khi nắm nền tảng trên mô phỏng (Day 01), Day 02 là bước chuyển giao trực tiếp sang **robot thật trên hạ tầng mạng thực tế (Wi-Fi + Zenoh + namespace `/robot3`)**. Mục tiêu của buổi này là chứng minh và làm chủ trọn vẹn chuỗi vận hành thủ công cơ bản của một robot tự hành ngoài đời thật (**Kết nối mạng → Lái tay → Dựng bản đồ SLAM → Định vị AMCL → Tự hành Nav2**), đồng thời nhận diện các khác biệt thực tế so với mô phỏng (độ trễ mạng, QoS qua cầu Zenoh, xung đột `collision_monitor`). Đây là tầng nền tảng bắt buộc phải ổn định trước khi viết mã điều phối tự động ở Day 03.

---

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 02 dưới đây lần lượt theo từng Module (Module 1 đến Module 5) và dừng lại sau mỗi Module để trao đổi:
1. Giải thích cơ chế nền tảng (phần cứng phân tầng, DDS vs. Zenoh, cây TF2, SLAM Toolbox, AMCL, Nav2 Lifecycle & QoS), chỉ rõ giả định, đánh đổi thiết kế và điều kiện biên gắn với các lỗi thực tế trong bài.
2. Tóm lược 2–3 luận điểm kỹ thuật cốt lõi của Module.
3. Đề xuất các nguồn tài liệu chính thức (ROS 2 Jazzy docs, Nav2 docs, REP-105, Eclipse Zenoh docs) hoặc tài liệu học thuật gốc để đọc mở rộng.
4. Đặt 1 câu hỏi kiểm tra hiểu bản chất (trọng tâm vào cơ chế hoặc tình huống debug biên) trước khi sang Module kế tiếp.
```

---

## Module 1 — Kiến trúc Phần cứng Phân tầng & Hạ tầng Truyền thông (DDS vs. Zenoh)

### 1.1. Phân tầng phần cứng của TurtleBot 4 Standard
Một hệ thống TurtleBot 4 vận hành trong phòng thí nghiệm được tổ chức theo mô hình 3 tầng tính toán tách biệt rõ chức năng:

| Tầng | Phần cứng | Vai trò cốt lõi | Giao tiếp vật lý |
| :--- | :--- | :--- | :--- |
| **Tầng chấp hành (Base)** | iRobot Create 3 (MCU nhúng) | Điều khiển vòng kín 2 động cơ vi sai, đọc encoder + IMU tạo odometry (`/odom`), cảm biến an toàn (`bumper`, `cliff`, `wheel_drop`), thu tín hiệu hồng ngoại (IR) cho docking | USB-C Ethernet (`usb0`, subnet `192.168.186.x`) tới RPi |
| **Tầng cảm biến & biên (Edge)** | Raspberry Pi 4 | Đọc cảm biến băng thông cao (LiDAR 2D `/scan`, camera OAK-D), chạy `robot_state_publisher` (URDF → `tf_static`), `create3_repub` (chuyển tiếp dữ liệu Create 3 ra namespace `/robotN`), và router mạng | Wi-Fi lab (`wlan0`, TCP `:7447`) tới Laptop |
| **Tầng tính toán trung tâm** | Laptop (Ubuntu 24.04 + ROS 2 Jazzy) | Chạy các thuật toán nặng: trực quan hóa (`RViz2`), dựng bản đồ (`slam_toolbox`), định vị (`AMCL`), hoạch định & điều khiển (`Nav2`), và điều phối đa robot | Loopback nội bộ (`lo`, `127.0.0.1`) tới Zenoh peer |

### 1.2. Cơ chế DDS Discovery và lý do phải cô lập mạng bằng Zenoh
- **Bản chất của DDS (Data Distribution Service):** ROS 2 không dùng máy chủ trung tâm (*master*) như ROS 1 mà dựa trên chuẩn middleware DDS (ở đây dùng `rmw_cyclonedds_cpp`). Mặc định, mọi node DDS tự động tìm nhau qua giao thức **SPDP/SEDP** (*Simple Participant/Endpoint Discovery Protocol*) bằng gói tin **UDP multicast**.
- **Giới hạn vật lý trên mạng Wi-Fi đa robot:** Trên chuẩn Wi-Fi (IEEE 802.11), lưu lượng multicast không có cơ chế xác nhận (ACK) và bị phát ở tốc độ cơ bản thấp nhất để mọi thiết bị đều nghe được. Khi chạy đồng thời nhiều robot và nhiều node Nav2/RViz2 trên cùng mạng Wi-Fi:
  1. Gói tin discovery multicast gây nghẽn băng thông và tăng độ trễ/rớt gói.
  2. Mỗi node/service trên laptop trở thành một thực thể DDS mà MCU Create 3 phải lưu trong bảng discovery hữu hạn → có thể làm quá tải và treo Create 3 (biểu hiện: đèn vòng đỏ đứng yên).
- **Kiến trúc giải pháp (DDS cô lập + Zenoh Unicast TCP Bridge):**
  ```text
  [Laptop: ROS 2 Jazzy] ──(CycloneDDS khóa trên lo)──> [Zenoh Peer: lệnh tb]
                                                               │
                                                      Wi-Fi (TCP :7447)
                                                               │
  [Create 3 Base] <──(CycloneDDS khóa trên usb0)── [RPi: Zenoh Router]
  ```
  - **Cô lập miền DDS:** Laptop chỉ cho CycloneDDS chạy trên loopback `lo` (`cyclonedds_laptop.xml`); RPi chỉ cho CycloneDDS chạy trên `usb0` (`cyclonedds_rpi.xml`). Không có gói multicast DDS nào lọt ra Wi-Fi.
  - **Cầu nối cô lập từng robot (`zenoh-bridge-ros2dds v1.9.0` qua `laptop/tb_all.sh`):** Thay vì dùng 1 bridge chung cho tất cả robot, script `laptop/tb_all.sh` khởi chạy **1 tiến trình `zenoh-bridge-ros2dds` độc lập cho từng robot** (*isolated fault domain* — 1 robot rớt mạng/reboot không làm gián đoạn `odom`/`scan` của các robot khác). Mỗi bridge nối TCP cổng `7447`, lọc chặt `allow` theo đúng `^/<robot>/.*$` và chặn `service_servers: ["^$"]` để không đẩy service nội bộ của laptop xuống Create 3. Có thể chọn đích danh robot cần dùng (`tb robot3` hoặc `tb robot1 robot3`) thay vì mở toàn bộ 5 robot (`tb`).

> **Giá trị thực tiễn khi vận hành & debug:**  
> - Khi `ros2 node list` trên laptop chỉ hiện `/zenoh_bridge_ros2dds` nhưng `ros2 topic list` vẫn đủ 31 topic của `/robot3`, đó là **hành vi bình thường** vì bridge đóng vai trò proxy cho toàn bộ node bên trong RPi/Create 3.  
> - Khi mất dữ liệu robot, chẩn đoán đúng tầng từ dưới lên: kiểm tra kết nối TCP `:7447` (`ss -tnp | grep 7447`) → kiểm tra ping IP robot → kiểm tra xem topic của RPi (`/scan`) và Create 3 (`/battery_state`, `/odom`) cái nào còn sống để khoanh vùng lỗi nằm ở Wi-Fi, RPi hay Create 3.

---

## Module 2 — Mô hình Giao tiếp ROS 2, Cú pháp CLI & Chuẩn Điều khiển trên Jazzy

### 2.1. Bốn cơ chế giao tiếp và quy tắc lựa chọn kiến trúc

| Cơ chế | Mô hình trao đổi | Đặc trưng | Ví dụ thực tế trên TurtleBot 4 |
| :--- | :--- | :--- | :--- |
| **Topic** | Publish / Subscribe (1 chiều, bất đồng bộ, nhiều-nhiều) | Luồng dữ liệu liên tục theo tần số | `/robot3/scan` (~8 Hz), `/robot3/odom` (~23 Hz), `/robot3/cmd_vel` |
| **Service** | Request / Response (đồng bộ, ngắn hạn, 1-1) | Thực thi nhanh và trả kết quả ngay, không có tiến độ trung gian | `/robot3/start_motor`, `/robot3/lifecycle_manager_navigation/manage_nodes` |
| **Action** | Goal / Feedback / Result (bất đồng bộ, dài hạn, hủy được) | Xây dựng trên 3 service ẩn (`send_goal`, `cancel_goal`, `get_result`) + 2 topic ẩn (`feedback`, `status`) | `/robot3/undock`, `/robot3/dock`, `/robot3/navigate_to_pose` |
| **Parameter** | Cấu hình động/tĩnh gắn với từng Node | Tách dữ liệu cấu hình khỏi mã nguồn | `speed`, `stamped`, `transform_tolerance` |

### 2.2. Cấu trúc chuẩn của lệnh ROS 2 CLI
Mọi lệnh vận hành và chẩn đoán đều tuân theo cấu trúc thống nhất:
```text
ros2 <nhóm_đối_tượng> <hành_động> [tham_số] [--ros-args -r <tên_cũ>:=<tên_mới> -p <tham_số>:=<giá_trị>]
```
- **`-r` (Remapping):** Định tuyến lại tên topic/TF khi chạy đa robot mà không cần sửa code (ví dụ: `-r cmd_vel:=/robot3/cmd_vel`, `-r /tf:=/robot3/tf`).
- **`-p` (Parameter override):** Ghi đè tham số node lúc khởi chạy.
- **`ros2 launch`:** Khởi chạy đồng bộ đồ thị nhiều node kèm namespace (`PushRosNamespace`), file cấu hình `.yaml` và quy tắc remap.

### 2.3. Chuẩn `TwistStamped` trên ROS 2 Jazzy và cơ chế Docking cục bộ
- **Lý do chuyển từ `Twist` sang `TwistStamped`:** Trên ROS 2 Jazzy, `/robot3/cmd_vel` nhận `geometry_msgs/msg/TwistStamped` (chứa thêm `header.stamp` và `frame_id`), trong khi `/robot3/cmd_vel_unstamped` chỉ để tương thích ngược. Dấu thời gian (`stamp`) cho phép tầng điều khiển phát hiện và loại bỏ các gói lệnh vận tốc bị trễ quá ngưỡng trên mạng không dây, đảm bảo an toàn chuyển động.
- **Cơ chế Action `/robot3/dock`:** Docking của Create 3 là hành vi điều khiển phản hồi cục bộ dựa trên **cảm biến hồng ngoại (IR)** thu chùm tia định hướng phát từ trạm sạc (tầm hiệu quả ~0.5–1.5 m phía trước dock, phản ánh qua trường `dock_visible` trên `/robot3/dock_status`), hoàn toàn độc lập với bản đồ SLAM/Nav2.

> **Giá trị thực tiễn khi vận hành & debug:**  
> - Quên `-p stamped:=true` khi chạy `teleop_twist_keyboard` vào `/robot3/cmd_vel` sẽ gây lỗi không khớp kiểu message (*type mismatch*) khiến robot đứng yên.  
> - Khi thiết kế bài toán tự động về sạc từ xa, bắt buộc tách làm 2 pha: Nav2 đưa robot tới điểm chờ trước dock (`dock_visible: true`) → gọi Action `/robot3/dock`.

---

## Module 3 — Hệ tọa độ TF (Chuẩn REP-105), Bản đồ (SLAM) và Định vị (AMCL)

### 3.1. Chuẩn cây hệ tọa độ REP-105 (`map → odom → base_link → sensor_link`)
Trong ROS 2, thư viện `tf2` duy trì một **cây có hướng không chu trình** (mỗi hệ tọa độ con chỉ có **duy nhất 1 hệ tọa độ cha** tại một thời điểm) chia thành 2 kênh:
- **`/tf_static` (Quan hệ cứng, bất biến):** Hình học cố định trên thân robot do `robot_state_publisher` phát từ mô hình URDF (ví dụ `base_link → rplidar_link`).
- **`/tf` (Quan hệ động, biến thiên theo thời gian):**
  - **`odom → base_link`:** Do Create 3 tích phân từ encoder bánh xe và IMU. Đặc tính: **liên tục, tần số cao, mượt**, nhưng tích lũy sai số (*drift*) theo quãng đường do trượt bánh.
  - **`map → odom`:** Do thuật toán định vị toàn cục (SLAM hoặc AMCL) phát ra để **bù độ trôi tích lũy của `odom`**. Đặc tính: **chính xác toàn cục dài hạn**, nhưng có thể thay đổi gián đoạn (*discrete jump*) mỗi khi hiệu chỉnh vị trí hoặc đóng vòng lặp.

**Tại sao chuẩn REP-105 không cho SLAM/AMCL phát thẳng `map → base_link`?**  
Nếu phát thẳng `map → base_link`, mọi bước nhảy hiệu chỉnh của SLAM/AMCL sẽ làm vị trí tức thời của thân xe nhảy đột ngột, gây mất ổn định bộ điều khiển bám quỹ đạo cục bộ (`controller_server`). Tách chuỗi `map → odom → base_link` cho phép bộ điều khiển cục bộ chạy mượt trên khung `odom`, đồng thời vẫn bảo toàn vị trí chính xác trên khung `map` thông qua phép hợp biến đổi $T_{\text{map} \to \text{base}} = T_{\text{map} \to \text{odom}} \cdot T_{\text{odom} \to \text{base}}$.

### 3.2. Phân tách hai pha: Dựng bản đồ (SLAM) vs. Định vị trên bản đồ tĩnh (AMCL)

| Tiêu chí | SLAM (`slam_toolbox`) | Localization (`map_server` + `AMCL`) |
| :--- | :--- | :--- |
| **Điều kiện sử dụng** | Chưa có bản đồ môi trường | Đã có bản đồ tĩnh (`lab_map.yaml` + `.pgm`) |
| **Thuật toán cốt lõi** | **Graph-based SLAM:** tối ưu đồ thị pose bằng bài toán bình phương tối thiểu phi tuyến (*Ceres Solver*) kết hợp *scan-matching* và *loop closure* (đóng vòng lặp) | **Adaptive Monte Carlo Localization (Particle Filter):** duy trì tập $N$ hạt giả thuyết ($500 \le N \le 2000$) qua 3 bước: *Prediction* (theo mô hình động học vi sai `odom`) → *Correction* (so khớp tia LiDAR với trường khả năng `likelihood_field` của bản đồ) → *Resampling* (theo KLD-sampling) |
| **Đầu ra chính** | `/robot3/map` (`OccupancyGrid`, `0.05 m/ô`) + TF `map → odom` | `/robot3/amcl_pose`, `/robot3/particle_cloud` + TF `map → odom` |

- **Ngưỡng cập nhật của AMCL:** Theo cấu hình `localization.yaml`, AMCL chỉ thực hiện bước cập nhật lọc hạt khi robot dịch chuyển quá `update_min_d = 0.25 m` hoặc xoay quá `update_min_a = 0.2 rad` (~11.5°). Vì vậy khi khởi tạo bằng `2D Pose Estimate` (`/robot3/initialpose`), chỉ cần khớp tương đối theo tường bao, sau đó robot di chuyển/xoay nhẹ là chùm hạt sẽ tự hội tụ.
- **Bản chất file bản đồ lưu bởi `map_saver_cli`:**
  - `lab_map.pgm`: ảnh xám biểu diễn xác suất chiếm chỗ từng ô lưới (trắng = trống, đen = vật cản, xám = chưa biết).
  - `lab_map.yaml`: tham số ánh xạ từ pixel sang mét (`resolution: 0.05`, tọa độ góc dưới-trái `origin`, ngưỡng phân loại `occupied_thresh: 0.65`, `free_thresh: 0.196`).

> **Giá trị thực tiễn khi vận hành & debug:**  
> - **Tuyệt đối không chạy đồng thời SLAM và AMCL** vì cả hai cùng publish `map → odom`, vi phạm quy tắc 1-cha của cây TF và làm khung tọa độ giật loạn xạ.  
> - Khi bàn ghế trong phòng xê dịch nhẹ hằng ngày, **không cần quét lại bản đồ**: AMCL vẫn bám vững vào khung tường/cột cố định, còn vật cản mới sẽ được Costmap cập nhật trực tiếp từ tia LiDAR `/scan`.

---

## Module 4 — Kiến trúc Tự hành Nav2, Costmap 2D & Vòng đời Lifecycle Node

### 4.1. Luồng xử lý dữ liệu và điều khiển trong Nav2
Khi nhận mục tiêu qua Action `/robot3/navigate_to_pose`:
1. **`bt_navigator` (Behavior Tree):** Điều phối toàn bộ máy trạng thái hành vi (lập đường → bám đường → kích hoạt recovery như xóa costmap/lùi/xoay khi kẹt).
2. **Costmap 2D (`global_costmap` trên khung `map`, `local_costmap` cửa sổ trượt `3m × 3m` trên khung `odom`):**
   - Ghép 3 lớp: `StaticLayer` (từ `/map`) + `ObstacleLayer`/`VoxelLayer` (từ `/scan` thời gian thực) + `InflationLayer` (phình vùng đệm an toàn theo bán kính `inflation_radius: 0.45 m` và hệ số suy giảm mũ `cost_scaling_factor: 4.0`).
   - Thang giá trị ô lưới: `0` (tự do), `1–252` (chi phí tăng dần gần vật cản), `253` (*inscribed* — tâm xe chạm mép vật cản), `254` (*lethal* — va chạm chắc chắn), `255` (chưa biết).
3. **`planner_server`:** Tìm đường đi toàn cục tối ưu trên `global_costmap` (đường đỏ trên RViz2).
4. **`controller_server` (MPPI Controller — `nav2_mppi_controller::MPPIController`):** Tối ưu điều khiển dự báo theo mô hình lấy mẫu (`batch_size: 2000` quỹ đạo, chân trời `time_steps: 56`, `model_dt: 0.05 s`) trên `local_costmap` để bám đường đỏ và né vật cản động → xuất `/robot3/cmd_vel_nav` (20 Hz).
5. **`velocity_smoother`:** Giới hạn vận tốc & gia tốc (`max_velocity: [0.26, 0.0, 1.0]`, `max_accel: [2.5, 0.0, 3.2]`) giúp chuyển động êm → xuất `/robot3/cmd_vel_smoothed`.
6. **`collision_monitor` → `/robot3/cmd_vel`:** Lớp kiểm tra an toàn cuối trong Nav2 Jazzy mặc định. *(Khi vận hành qua Zenoh tại lab, nút thắt này được xử lý bằng wrapper `scripts/nav2_robot.launch.py` remap thẳng đầu ra `velocity_smoother` → `/<ns>/cmd_vel`, trong khi `local_costmap` và MPPI Controller vẫn thực hiện tránh vật cản đầy đủ.)*

### 4.2. Quản lý trạng thái bằng Lifecycle Node (Managed Nodes)
Khác với node thông thường chạy ngay khi khởi động, các server của Nav2 tuân theo máy trạng thái chuẩn ROS 2 Lifecycle (`unconfigured → inactive → active → finalized`) do `lifecycle_manager_navigation` điều phối tuần tự:
- **Configure (`unconfigured → inactive`):** Nạp tham số, cấp phát bộ nhớ, tạo publisher/subscriber nhưng **chưa xử lý điều khiển**.
- **Activate (`inactive → active`):** Bắt đầu kích hoạt bộ lập đường, bộ điều khiển và phát lệnh vận tốc khi toàn bộ điều kiện tiên quyết (bản đồ, TF) đã sẵn sàng.

> **Giá trị thực tiễn khi vận hành & debug:**  
> - Bật `nav2` *trước* khi kéo `2D Pose Estimate` sẽ làm `planner_server` chờ TF `map → odom` bị timeout và dừng chuỗi kích hoạt ở `inactive`. Thứ tự bắt buộc luôn là: **Localization → `2D Pose Estimate` (có `map → odom`) → Nav2**.  
> - Khi một chuỗi Nav2 bị hạ về `inactive` (do bond timeout), kiểm tra bằng `ros2 lifecycle get <node>` và khôi phục nhanh bằng service `ManageLifecycleNodes {command: 0}`.

---

## Module 5 — Chính sách QoS (RxO) và Phân tích Nguyên nhân Gốc các Sự cố Thực tế

### 5.1. Nguyên lý tương thích QoS (Request vs. Offered — RxO)
Trong DDS/ROS 2, một cặp Publisher–Subscriber chỉ kết nối và truyền dữ liệu khi chính sách QoS tương thích theo nguyên tắc **"Bên cung cấp (Publisher) phải đạt mức cam kết tối thiểu bằng hoặc cao hơn bên yêu cầu (Subscriber)"**:

| Thuộc tính QoS | Publisher = `RELIABLE` | Publisher = `BEST_EFFORT` | Ứng dụng thực tế |
| :--- | :---: | :---: | :--- |
| **Subscriber = `RELIABLE`** | Khớp | **KHÔNG KHỚP** (mất dữ liệu) | Lệnh điều khiển (`cmd_vel`), bản đồ (`map`), Action |
| **Subscriber = `BEST_EFFORT`** | Khớp | Khớp | Dữ liệu cảm biến tốc độ cao (`scan`, `imu`) |

| Thuộc tính Durability | Publisher = `TRANSIENT_LOCAL` | Publisher = `VOLATILE` | Ứng dụng thực tế |
| :--- | :---: | :---: | :--- |
| **Subscriber = `TRANSIENT_LOCAL`** | Khớp (nhận lại cache) | **KHÔNG KHỚP** | Dữ liệu tĩnh/ít đổi (`map`, `tf_static`, `amcl_pose`) |
| **Subscriber = `VOLATILE`** | Khớp (chỉ nhận tin mới) | Khớp | Dữ liệu thời gian thực liên tục (`odom`, `scan`) |

### 5.2. Tổng kết 3 tình huống Root-Cause Debugging trên `/robot3`

| Tình huống | Dấu hiệu đo được | Nguyên nhân gốc | Bài học kiến trúc |
| :--- | :--- | :--- | :--- |
| **1. `/robot3/dock` treo mãi ở `EXECUTING`** | `/robot3/dock_status` đóng băng timestamp cũ, trong khi `/robot3/_do_not_use/dock_status` vẫn nhảy giây mới | Node trung gian `create3_repub` trên RPi bị kẹt kênh chuyển tiếp dock dù Create 3 vẫn khỏe | Biết đối chiếu giữa topic gốc (`_do_not_use`) và topic republish giúp tách bạch ngay lỗi phần cứng Create 3 vs. lỗi phần mềm RPi |
| **2. `RobotModel` báo đỏ nhiều khớp tĩnh** | `ros2 topic info -v /robot3/tf_static` cho thấy `zenoh_bridge_ros2dds` giữ `TRANSIENT_LOCAL` với `History: KEEP_LAST (1)` | Bridge chỉ lưu cache đúng 1 gói `tf_static` cuối cùng; các gói tĩnh phát trước đó không đến được RViz2 mở sau | Không phải mọi cảnh báo đỏ trên RViz2 đều ảnh hưởng điều hướng — cần xác định rõ các frame thiết yếu (`map`, `odom`, `base_link`, `rplidar_link`) |
| **3. Nav2 vẽ đường đỏ nhưng robot đứng yên** | Đo đồng thời 3 chặng: `cmd_vel_nav` (50 gói) → `cmd_vel_smoothed` (50 gói) → `/robot3/cmd_vel` (**0 gói**) | `collision_monitor` chặn đầu ra trên kênh Zenoh | Luôn đo kiểm từng mắt xích dọc theo đường ống dữ liệu (*pipeline probing*) thay vì đoán mò |

---

## Phần Ôn tập tổng hợp (thực hiện sau khi hoàn thành cả 5 Module)

1. Trình bày đầy đủ đường đi của một lệnh tự hành từ lúc gửi `NavigateToPose` cho tới khi bánh xe Create 3 quay (nêu rõ các node, topic, kiểu dữ liệu, cầu nối mạng và tầng phần cứng đi qua).
2. Dựa trên chuẩn REP-105, giải thích tại sao tách `map → odom → base_link` là bắt buộc trong điều hướng tự hành và điều gì xảy ra nếu SLAM và AMCL chạy đồng thời.
3. Sử dụng ma trận tương thích RxO, giải thích tại sao `RobotModel` bị mất khớp tĩnh trên `/robot3/tf_static` khi đi qua Zenoh `KEEP_LAST(1)` và cách kiểm tra nhanh lỗi QoS bằng `ros2 topic info -v`.
4. Phân tích lý do `controller_server` dùng MPPI trên `local_costmap` (khung `odom`) trong khi `planner_server` dùng `global_costmap` (khung `map`), và vai trò của Lifecycle Node trong việc đảm bảo an toàn khởi động.

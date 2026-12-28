# Day 01 — Nền tảng ROS 2 Jazzy & Mô phỏng TurtleBot 4 (17–18/12/2026)

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 01 dưới đây theo từng mục (từ Mục 1 đến Mục 4) và dừng lại sau mỗi mục để trao đổi:
1. Giải thích bản chất kiến trúc (Node, DDS, Topic/Service/Action, TF, QoS, sim_time) và lý do kỹ thuật gắn với các lệnh/lỗi thực tế trong tài liệu.
2. Tóm lược 2–3 luận điểm cốt lõi cần nắm chắc trước khi chuyển sang robot thật.
3. Gợi ý các trang tài liệu chính thức của ROS 2 Jazzy, Nav2 hoặc TurtleBot 4 tương ứng để đọc mở rộng.
4. Đặt 1 câu hỏi kiểm tra mức độ hiểu bản chất trước khi sang mục tiếp theo.
```

---

## 1. Bối cảnh, Ý nghĩa & Những gì đã làm thực tế trong Day 01
- **Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh:** Trước khi làm việc trực tiếp trên robot thật ngoài hiện trường (nơi mọi sai sót về lệnh hay cấu hình đều có rủi ro va chạm hoặc treo phần cứng), cần dựng hoàn chỉnh môi trường **ROS 2 Jazzy + mô phỏng Gazebo Harmonic** để nắm vững tư duy kiến trúc phân tán (Node, Topic, Service, Action), làm quen giao diện điều khiển TurtleBot 4 (`TwistStamped`, `/undock`, RViz2, SLAM) và kiểm chứng sự tương thích của hệ điều hành/đồ họa trên laptop.
- **Môi trường:** Ubuntu 24.04.5 LTS, **ROS 2 Jazzy**, đã cài đủ bộ gói `ros-jazzy-turtlebot4-desktop`, `ros-jazzy-turtlebot4-navigation`, `ros-jazzy-turtlebot4-simulator`.
- **Mục tiêu dài hạn:** Làm chủ nền tảng ROS 2 và đội robot **TurtleBot 4 Standard** (LiDAR 2D, camera OAK-D, RPi 4, đế Create 3, dock sạc tự động) phục vụ nghiên cứu điều hướng và điều phối đa robot.
- **Thực hành đã chạy thành công trên mô phỏng Gazebo Harmonic:**
  1. Khởi chạy mô phỏng nhà kho (`turtlebot4_gz.launch.py`) và quan sát TurtleBot 4 HMI.
  2. Đọc dữ liệu cảm biến pin (`/battery_state`) — hiểu chuẩn `percentage` từ `0.0` đến `1.0` (`1.0` = 100%), dòng xả âm (`-0.15 A`), và thời gian mô phỏng `/clock`.
  3. Gọi Action `/undock` để robot tự rời dock sạc.
  4. Điều khiển lái tay bằng `teleop_twist_keyboard` (phát hiện chi tiết quan trọng của Jazzy: phải có `-p stamped:=true` vì `/cmd_vel` dùng `TwistStamped`).
  5. Mở RViz2 (`view_robot.launch.py`) quan sát mô hình robot, TF, LiDAR.
  6. Bật SLAM Toolbox (`slam.launch.py use_sim_time:=true`) và chẩn đoán thực tế 2 lỗi cực hay gặp.

---

## 2. Kiến trúc phân tán: ROS 2 vận hành qua các Node liên kết

**ROS 2 không tổ chức thành một tiến trình nguyên khối duy nhất**, mà là một **mạng lưới các tiến trình độc lập gọi là Node** giao tiếp với nhau thông qua middleware **DDS**. Mỗi Node đảm nhiệm một chức năng tách biệt (ví dụ: đọc LiDAR, điều khiển bánh xe, thực hiện SLAM, hiển thị RViz2).

### 3 cơ chế giao tiếp giữa các Node (nhìn ngay từ những gì bạn vừa chạy hôm nay)

| Cơ chế | Bản chất | Ví dụ thực tế bạn vừa chạy | Khi nào dùng? |
| :--- | :--- | :--- | :--- |
| **Topic** (Pub / Sub) | Luồng dữ liệu **liên tục, 1 chiều** (ai cần thì đăng ký nghe) | `/scan` (LiDAR 19 Hz), `/battery_state`, `/cmd_vel` (lệnh vận tốc), `/map`, `/clock` | Dữ liệu cảm biến, trạng thái, lệnh điều khiển liên tục |
| **Service** (Request / Response) | Gọi 1 phát → **chờ kết quả ngay** (nhanh, ngắn) | `/slam_toolbox/save_map` (gọi lưu bản đồ → trả về thành công/thất bại) | Tác vụ ngắn, bật/tắt chế độ, lưu file, cấu hình |
| **Action** (Goal + Feedback + Result) | Gọi 1 mục tiêu **chạy lâu**, có **phản hồi tiến độ** và **hủy được giữa chừng** | `/undock`, `/dock` (robot mất vài giây lùi ra / tìm dock sạc) | Di chuyển tới điểm đích (Nav2), Dock/Undock, tác vụ dài |

### 2 mảnh ghép đi kèm bắt buộc phải hiểu
- **TF2 (Hệ tọa độ):** Robot có nhiều bộ phận (`base_link`, `rplidar_link`, `odom`, `map`). TF2 cho biết vị trí tương đối giữa các hệ tọa độ để SLAM biết tia LiDAR bắn ra từ đâu trên thân xe và xe đang ở đâu trên bản đồ.
- **QoS (Quality of Service):** Quy tắc "hợp đồng truyền tin" giữa Publisher và Subscriber (ví dụ: `RELIABLE` vs `BEST_EFFORT`; `VOLATILE` vs `TRANSIENT_LOCAL`). Ví dụ `/map` dùng `TRANSIENT_LOCAL` (giữ bản đồ gần nhất cho node vào sau đọc lại), còn `/scan` hay dùng `BEST_EFFORT` (ưu tiên dữ liệu mới nhất, bỏ qua gói cũ).

---

## 3. Quy tắc nhớ lệnh ROS 2 (không cần học thuộc lòng)

Mọi lệnh CLI của ROS 2 đều theo đúng **1 cấu trúc ngữ pháp duy nhất**:

```text
ros2  <đối_tượng>  <hành_động>  [tham_số]
```

1. **Chạy chương trình (tạo ra các Node):**
   - `ros2 run <tên_gói> <tên_node>` → chạy **1 node đơn lẻ** (VD: `ros2 run teleop_twist_keyboard teleop_twist_keyboard`).
   - `ros2 launch <tên_gói> <file_launch.py>` → chạy **cả cụm nhiều node + cầu nối + cấu hình cùng lúc** (VD: `turtlebot4_gz.launch.py`, `slam.launch.py`, `view_robot.launch.py`).
   - Truyền tham số/đổi tên topic: thêm `--ros-args -p <tên_param>:=<giá_trị> -r <topic_cũ>:=<topic_mới>`.

2. **Quan sát & chẩn đoán mạng lưới Node (bộ công cụ debug sống còn):**
   - `ros2 node list` → đang có những Node nào sống?
   - `ros2 topic list` → có những kênh Topic nào?
   - `ros2 topic echo <topic> --once` → xem 1 gói tin thật đang chạy trên topic đó.
   - `ros2 topic hz <topic>` → topic đang phát bao nhiêu lần/giây (Hz)?
   - `ros2 topic info <topic> --verbose` → ai đang Pub/Sub và **QoS** là gì?
   - `ros2 service list` / `ros2 service call <srv> <kiểu> "<dữ_liệu>"` → gọi Service.
   - `ros2 action list` / `ros2 action send_goal <act> <kiểu> "<dữ_liệu>"` → gửi mục tiêu Action.
   - `rqt_graph` → vẽ sơ đồ trực quan các Node và đường nối Topic đang hoạt động.

---

## 4. 3 bài học Debug thực chiến đã đụng hôm nay (cực quý!)
1. **ROS 2 Jazzy dùng `TwistStamped` cho `/cmd_vel`:** Khác với Humble cũ (`Twist`), trên Jazzy phải chạy `teleop_twist_keyboard --ros-args -p stamped:=true`, nếu không kiểu message không khớp và robot đứng im.
2. **`map_saver_cli` timeout 2 giây vs Service `/slam_toolbox/save_map`:** Khi mô phỏng chạy chậm (RTF ~23%), `map_saver_cli` chờ `/map` quá 2 giây là báo lỗi `Failed to spin map subscription`. Gọi thẳng service `/slam_toolbox/save_map` lưu ngay lập tức; và luôn kiểm tra kích thước file `.pgm` (60 bytes = bản đồ trống `7×7`!).
3. **Lỗi `gpu_lidar` trả về toàn `0.164 m` trên Gazebo Harmonic:** Do laptop chưa cài driver NVIDIA (`nvidia-smi` không có) nên Gazebo chạy trên Intel Mesa bị lỗi depth buffer. **Không ảnh hưởng robot thật ở lab** (dùng RPLiDAR vật lý), nhưng về nhà nên chạy `sudo ubuntu-drivers autoinstall` + reboot để dùng RTX 3060 cho cả Gazebo và AI/RL sau này.

---

## 5. Câu hỏi ôn tập & Gợi ý tìm hiểu sâu thêm

1. **Kiến trúc Node:** Khi bạn lái TurtleBot 4 bằng bàn phím và thấy tia LiDAR dịch chuyển trong RViz2, hãy kể tên (hoặc mô tả vai trò) ít nhất 3 Node đang tham gia và chúng nối với nhau qua những Topic nào?
2. **Topic vs. Service vs. Action:** Vì sao điều khiển vận tốc dùng **Topic** (`/cmd_vel`), lưu bản đồ dùng **Service** (`/slam_toolbox/save_map`), còn vào/ra dock sạc lại dùng **Action** (`/dock`, `/undock`)? Nếu đổi ngược lại (ví dụ dùng Service để lái tay) thì chuyện gì xảy ra?
3. **Mô phỏng vs. Robot thật:** Vì sao khi chạy `slam.launch.py` ở nhà ta phải thêm `use_sim_time:=true`, còn ngày mai lên lab chạy TurtleBot 4 thật thì **không được** dùng `use_sim_time:=true`?
4. **Quy trình Debug:** Giả sử ngày mai lên lab bạn gõ `ros2 topic list` nhưng **chỉ thấy `/parameter_events` và `/rosout`**, không thấy bất kỳ topic nào của TurtleBot 4. Theo tư duy hệ thống ROS 2, bạn sẽ kiểm tra 3 nguyên nhân nào đầu tiên theo thứ tự ưu tiên?
5. **QoS & `TwistStamped`:** Giải thích ngắn gọn vì sao `teleop_twist_keyboard` thiếu `-p stamped:=true` lại không làm robot chạy, và vì sao trong RViz2 cần đặt `/map` là `Transient Local` thay vì `Volatile`?
6. **Gắn với KLTN (5 TurtleBot 4):** Nếu ngày mai ở lab bật **cả 5 con TurtleBot 4 cùng một mạng Wi-Fi**, điều gì sẽ xảy ra nếu tất cả 5 con đều publish vào chung một topic tên `/cmd_vel` và `/scan`? ROS 2 giải quyết chuyện đó bằng cơ chế gì?

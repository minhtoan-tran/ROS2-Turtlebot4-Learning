# Day 05 — Điều phối Trung tâm Đa Robot, Bám Quỹ đạo Lưới & Xử lý Deadlock Thực tế (2026-12-26)

> **Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh:**  
> Ở Day 04, hệ thống đã chứng minh 3 robot có thể chạy song song ổn định trên cùng hạ tầng ROS 2 + Zenoh, nhưng mới dừng ở mức **3 tiến trình độc lập chạy tuyến cố định** (chưa có tầng điều phối chung, chưa bám làn lưới kho, và chưa xử lý xung đột tại giao lộ).  
> Day 05 đánh dấu bước chuyển sang **kiến trúc Điều phối Trung tâm (*Central Fleet Dispatcher*)** trên sàn mở rộng (`4.7–5.4 m × 13.45 m`, bước lưới `1.20 m = 2 viên gạch 60 cm`): xây dựng bộ tự định vị AMCL (`init_pose.py`), đối chứng thực nghiệm trực tiếp giữa **Nav2 `FollowPath` (MPPI)** và **Direct Grid Controller (`Rotate-in-Place → Straight-Line + LiDAR Safety Stop`)**, đồng thời kiểm chứng thực tế cơ chế **khóa nút (`Node Reservation Lock`)** và **phá bế tắc (`Step-Aside Deadlock Breaker`)** trên 3 robot TurtleBot 4 thật.

---

## Prompt hướng dẫn tự học trên Gemini Web

> Hãy đóng vai giảng viên Robotics & Hệ thống Đa Robot. Dựa trên tài liệu kỹ thuật Day 05 dưới đây, hãy giảng dạy lần lượt **từng Module (từ Module 1 đến Module 4)**. Với mỗi Module:
> 1. Giải thích sâu bản chất toán học/kỹ thuật và trả lời rõ *"tại sao"* gắn liền với dữ liệu thực nghiệm trong bài.
> 2. Đúc kết 3 ý cốt lõi ngắn gọn dễ nhớ.
> 3. Đặt 1–2 câu hỏi nhẹ kiểm tra hiểu bản chất rồi chờ mình trả lời trước khi sang Module kế tiếp.
> 4. Sau khi xong cả 4 Module mới tổng hợp bức tranh toàn cảnh nối với các kiến thức Day 02–04.

---

## Module 1: Khắc phục sai số đặt tay ban đầu & Cơ chế tự hội tụ AMCL (`init_pose.py`)

### 1.1. Bản chất Particle Filter khi khởi tạo bằng `2D Pose Estimate`
- Bản chất AMCL (Adaptive Monte Carlo Localization) sử dụng bộ lọc hạt (*Particle Filter*). Tin nhắn gửi lên `/<ns>/initialpose` chỉ rải một đám mây hạt phân bố chuẩn $\mathcal{N}(\mu, \Sigma)$ quanh vị trí ước lượng ban đầu.
- Khi robot đứng yên, odometry không thay đổi vượt ngưỡng cập nhật (`update_min_d = 0.25 m`, `update_min_a = 0.2 rad ≈ 11.5°`), nên AMCL **chưa thực hiện chu trình đo – cập nhật trọng số – tái lấy mẫu (*resampling*)**.

### 1.2. Hai cơ chế tự động hóa trong `scripts/init_pose.py`
1. **Chế độ tĩnh (`request_nomotion_update`):** Khi robot đã được đặt đúng vị trí & hướng trên dấu sàn, gọi lặp lại service `/<ns>/request_nomotion_update` (5 lần) ép AMCL cập nhật trọng số hạt theo tia LiDAR hiện tại mà không cần di chuyển bánh xe.
2. **Chế độ xoay tự khóa (`--auto-spin`):** Khi đặt tay có sai số vị trí/hướng, mở rộng ma trận hiệp phương sai (`cov_xy = 0.15–0.25 m²`, `cov_yaw = 0.20–0.25 rad²`) rồi xoay chậm tại chỗ (`0.40 rad/s` trong `16 s ≈ 366°`).
   - **Giới hạn vật lý đo được trên sàn rộng:** Khi chỉ xoay tại chỗ trên hành lang rộng dài (tâm LiDAR không tịnh tiến), độ lệch chuẩn vị trí có ngưỡng sàn `std_xy ≈ 0.18–0.23 m`; ngay khi robot tịnh tiến `0.5–1.0 m`, AMCL lập tức khóa xuống `< 0.05 m`.

---

## Module 2: Tại sao `NavigateToPose` / MPPI đánh võng ở khúc cua & Bài học về `FollowPath`

### 2.1. Hạn chế của `NavigateToPose` trong kho phân loại lưới
- `NavigateToPose` giao toàn quyền cho `planner_server` tìm đường ngắn nhất trên không gian tự do → robot cắt chéo sàn thay vì bám làn 1 chiều.

### 2.2. Hai bài học thực nghiệm khi gọi trực tiếp `/<ns>/follow_path` (MPPI)
1. **Lỗi vòng khép kín (điểm đầu trùng điểm cuối):** Khi gửi một `nav_msgs/Path` dạng vòng kín (`pts[0] == pts[-1]`), `PathHandler` của MPPI thấy đích nằm ngay dưới chân robot (`< 0.25 m`) nên cắt cụt (*prune*) toàn bộ đường dẫn → robot đứng im rồi `FAIL(6)` sau đúng `movement_time_allowance = 10.0 s`. **Khắc phục:** Luôn chia lộ trình thành các **cạnh thẳng đơn điệu (`edge-by-edge`)**.
2. **Cua rộng & dừng lệch góc của MPPI:** MPPI tối ưu quỹ đạo cong cho không gian mở, kết hợp dung sai mặc định `xy_goal_tolerance = 0.25 m`, `yaw_goal_tolerance = 14.3°`. Kết quả đo thực tế trên 3 robot:
   - Đoạn đi thẳng (`T2`, `T3`): sai số bám làn `CTE` rất tốt (`1.6 – 1.8 cm`).
   - Đoạn có cua vuông góc 90° (`T4`, `T5`): MPPI lùi/đánh võng rộng làm `CTE` vọt lên **`25.8 – 26.2 cm`**.
3. **Vết ma `local_costmap` (*Ghost Obstacles*):** Khi kiểm tra `/robot1` đứng yên `FAIL(6)` ở `10.1 s`, đo trực tiếp `/robot1/local_costmap/costmap` phát hiện **`1616 / 2500` ô (65%) bị tô lethal** (`center_cost = 78`) do vết ma tích tụ; sau khi gọi `/robot1/local_costmap/clear_entirely_local_costmap`, `center_cost` về `0` và xe chạy bình thường ngay lập tức.

---

## Module 3: Direct Grid Controller (`Rotate-in-Place → Straight-Line`) & Đối chứng Thực nghiệm

### 3.1. Thiết kế bộ điều khiển động học trực tiếp (`central_dispatcher.py --direct`)
- **Ghép pose mượt `20 Hz` (không bị giật như `amcl_pose`):** Thay vì đóng vòng điều khiển trực tiếp bằng `/<ns>/amcl_pose` (chỉ phát khi xe dịch `> 0.25 m`), node ghép trực tiếp transform `T(map → odom)` từ `/<ns>/tf` với `odom → base_link` (`20 Hz`) từ `/<ns>/odom`:
  $$x = t_x + o_x \cos\psi_{mo} - o_y \sin\psi_{mo}, \quad y = t_y + o_x \sin\psi_{mo} + o_y \cos\psi_{mo}, \quad \psi = \text{wrap}_\pi(\psi_{mo} + \psi_{ob})$$
- **2 pha tách bạch cho từng cạnh `1.20 m`:**
  1. **Pha `ROTATE`:** Dừng tịnh tiến (`v = 0`), xoay tại chỗ bằng bộ điều khiển tỷ lệ có ngưỡng thắng ma sát tĩnh (`|w| ∈ [0.16, 0.55] rad/s`) tới khi sai số góc `|e_yaw| ≤ 3.4°`.
  2. **Pha `DRIVE`:** Đi thẳng bám tâm nút đích (`v ≤ 0.22 m/s`, giảm tốc êm khi vào gần, dừng chuẩn trong bán kính `7 cm`), kết hợp **LiDAR Safety Stop** (xoay góc tia `rplidar_link` thêm `+π/2` về `base_link`, dừng khẩn nếu có `≥ 4` tia trong vùng `0.20–0.45 m`, góc `±30°` trước mũi xe).
  3. **Pha `ALIGN_HOME`:** Khi xong hết đơn và về ô đỗ, tự xoay mũi về thẳng `-90° ± 4°`.

### 3.2. Bảng đối chứng thực nghiệm trên 3 TurtleBot 4 thật (cùng 6 nhiệm vụ `T1–T6`, lưới `3×4` bước `1.20 m`)

| Chỉ số thực nghiệm | Nav2 `FollowPath` (MPPI) | **`Direct` (`Rotate → Straight`) — Lượt 1** | **`Direct` (lệch pha + Deadlock Breaker) — Lượt 2** |
| :--- | :---: | :---: | :---: |
| **Tỷ lệ hoàn thành** | `6 / 6 OK` | **`6 / 6 OK`** | **`6 / 6 OK`** |
| **Makespan** | `83.1 s` | **`76.9 s` (-7.5%)** | `159.9 s` *(4 lần step-aside)* |
| **Throughput** | `4.33 tasks/min` | **`4.68 tasks/min` (+8.1%)** | `2.25 tasks/min` |
| **`CTE` trên chặng cua 90° (`T4 / T5`)** | `25.8 – 26.2 cm` | **`3.7 – 5.3 cm` (giảm 5–7×)** | **`2.2 – 4.9 cm`** |
| **Tài nguyên yêu cầu** | Cần đủ cụm Nav2 (~0.55 GB/xe) | **Chỉ cần Localization (AMCL)** | **Chỉ cần Localization (AMCL)** |

---

## Module 4: Phát hiện phần cứng LiDAR, Deadlock 2 chiều & Hướng nâng cấp KLTN

### 4.1. Phát hiện phần cứng quan trọng trên TurtleBot 4 Standard khung cao
- Mặt quét RPLIDAR ở độ cao `z = 19.3 cm` nằm đúng khoảng rỗng giữa **4 thanh trụ mảnh (`~1 cm`)** của khung TurtleBot 4 khác → tia LiDAR 2D dễ xuyên qua khe trụ và không nhận diện chắc chắn robot hàng xóm như tường đặc trong `local_costmap`.
- **Hệ quả kiến trúc:** Không thể dựa vào cảm biến tránh vật cản cục bộ của từng robot để chống va chạm đa robot; **bắt buộc phải có tầng điều phối trung tâm chia sẻ tọa độ & khóa không gian**.

### 4.2. Thực nghiệm chứng minh: Từ *Motion Uncertainty* → *Swap Conflict Deadlock* → *Step-Aside*
- Trong lượt 2 chế độ `--direct`, sai lệch thời gian chuyển động thực tế (*motion uncertainty*) khiến `/robot1` tiến vào `(1, 1)` đúng lúc `/robot2` đứng ở `(0, 1)` và cả hai cùng muốn đổi chỗ cho nhau:
  - `/robot2` giữ `(0, 1)` chờ `(1, 1)`; `/robot1` giữ `(1, 1)` chờ `(0, 1)` → **Deadlock 2 chiều vĩnh viễn** dưới cơ chế chờ khóa đơn giản.
- Sau khi bổ sung **Deadlock Breaker (`Step-Aside`)** (chờ khóa `> 2.5 s` thì tự né sang 1 ô lân cận trống), hệ thống đã tự phá bế tắc thành công **4 lần liên tiếp** và hoàn thành `6/6 OK` với `0` va chạm.
- **Đánh đổi cần cải thiện ở giai đoạn thuật toán nâng cao:** Phá deadlock phản ứng thụ động (*step-aside*) đảm bảo an toàn (`6/6 OK`) nhưng làm robot phải lùi đi lùi lại, kéo `Makespan` từ `76.9 s` lên `159.9 s`. Đây chính là động lực trực tiếp để triển khai **hoạch định không gian–thời gian có dự đoán bất định (*Prediction – Planning – Coordination*)** ở giai đoạn tiếp theo.

### 4.3. Vấn đề tích lũy trôi `odom` trên sàn gạch bóng
- Khi robot thực hiện nhiều cú xoay 90° (`> 15` lần trong lượt 2) trên sàn gạch bóng giữa không gian trống ít vật cản gần, AMCL tích lũy nhẹ sai số vị trí thật.
- **Giải pháp công nghiệp vs. giải pháp tại lab:** Hệ thống kho thương mại dùng **QR/AprilTag dán tâm từng ô lưới dưới sàn** để reset sai số về `< 2 mm` ở mỗi nút; tại lab có thể giảm trôi rõ rệt bằng cách đặt **2–3 khối Chute vật lý cố định** quét vào map SLAM (tạo mốc LiDAR gần cự ly `1–2 m`) hoặc dùng camera OAK-D đọc AprilTag định kỳ.

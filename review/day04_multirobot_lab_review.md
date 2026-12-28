# Sổ tay Kỹ thuật — Day 04: Vận hành Đa Robot Đồng thời (2–3 TurtleBot 4), Tối ưu CycloneDDS & Thu thập Bộ dữ liệu Bất định (18 CSV)

> **Ngày thực nghiệm:** 2026-12-24  
> **Nền tảng kiểm chứng:** Ubuntu 24.04 (Intel Core i7-12700H 20 luồng, 16 GB RAM), ROS 2 Jazzy, `tb_all.sh` (per-robot Zenoh bridge v1.9.0), `cyclonedds_multi.xml`, 3 robot TurtleBot 4 Standard (`/robot1`, `/robot2`, `/robot3`) trên bản đồ chung `lab_map.yaml`.  
> **Bối cảnh & Ý nghĩa trong bức tranh toàn cảnh:** Sau khi tự động hóa thành công chuỗi nhiệm vụ cho 1 robot ở Day 03, Day 04 thực hiện bước nhảy quyết định từ **đơn robot sang đa robot đồng thời (1 → 2 → 3 robot)** trên cùng bản đồ và cùng hạ tầng mạng. Mục tiêu kép của buổi này là: (1) kiểm chứng giới hạn thực tế của phần cứng laptop, CycloneDDS và Wi-Fi khi nhiều robot cùng chạy song song; và (2) thu thập bộ dữ liệu có cấu trúc (**18 file CSV, 53 chặng di chuyển**) phản ánh trực tiếp bất định chuyển động (*motion uncertainty*) và bất định truyền thông (*communication uncertainty*) để làm cơ sở định lượng cho tầng mô phỏng và thuật toán điều phối đa robot.

---

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 04 dưới đây lần lượt theo từng Module (Module 1 đến Module 4) và dừng lại sau mỗi Module để trao đổi:
1. Giải thích cơ chế nền tảng (cô lập fault domain qua per-robot Zenoh bridge, RTPS/CycloneDDS ParticipantIndex, TF static cache KEEP_LAST(1), đo bất định chuyển động & truyền thông đa robot), chỉ rõ giả định, đánh đổi và điều kiện biên khi mở rộng lên 5 robot.
2. Tóm lược 2–3 luận điểm kỹ thuật cốt lõi của Module.
3. Đề xuất các nguồn tài liệu chính thức (CycloneDDS docs, Eclipse Zenoh ROS 2 plugin docs, ROS 2 QoS & TF2 docs) để đọc mở rộng.
4. Đặt 1 câu hỏi kiểm tra hiểu bản chất trước khi chuyển sang Module kế tiếp.
```

---

## Module 1 — Kiến trúc Cầu nối Cô lập (`tb_all.sh`) & Giới hạn Participant của CycloneDDS

### 1.1. Chuyển từ 1 bridge chung sang kiến trúc Cô lập Lỗi (*Isolated Fault Domain*)
- **Hạn chế của 1 tiến trình bridge chung:** Khi dùng 1 `zenoh-bridge-ros2dds` duy nhất cho nhiều robot, sự cố mạng hoặc khởi động lại ở 1 robot có thể làm gián đoạn hoặc treo luồng `odom`/`scan` của toàn bộ các robot còn lại.
- **Giải pháp `tb_all.sh`:** Khởi chạy **1 tiến trình `zenoh-bridge-ros2dds` độc lập cho mỗi robot** (`tb robot3`, `tb robot1 robot3`, `tb robot1 robot2 robot3`), mỗi tiến trình gắn bộ lọc regex chặt `^/<robot>/.*$` và chặn hoàn toàn `service_servers: ["^$"]` / `action_servers: ["^$"]`.
- **Ưu điểm thực tiễn:** Có thể bật thêm robot mới (`tb robot1`, `tb robot2`) ở tab riêng mà **không làm gián đoạn các robot đang chạy**, đồng thời tránh kết nối nhầm vào robot khác trong phòng thí nghiệm.

### 1.2. Giới hạn `MaxAutoParticipantIndex` trong CycloneDDS Unicast
- **Cơ chế phân bổ cổng trong chuẩn RTPS/DDS:** Khi cấu hình `<AllowMulticast>false</AllowMulticast>` và `<ParticipantIndex>auto</ParticipantIndex>` trên loopback `127.0.0.1`, mỗi DDS DomainParticipant phải đăng ký một chỉ số nguyên `ParticipantIndex` duy nhất để ánh xạ sang cặp cổng UDP unicast riêng.
- **Nguyên nhân lỗi khi lên ≥ 2 robot:** Mỗi robot chạy `localization` + `nav2` (`use_composition: False`) sinh ra khoảng **12–15 DDS participants**. Khi không khai báo `<MaxAutoParticipantIndex>`, CycloneDDS áp trần mặc định rất thấp (chỉ đủ cho ~1 robot) → bất kỳ node nào mở thêm (như `task_runner`, `tb robot2`, `amcl`) đều lập tức báo `Failed to find a free participant index for domain 0` và thoát với `exit code -6`.
- **Khắc phục chuẩn (`config/cyclonedds_multi.xml`):** Khai báo `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>` trong khối `<Discovery>` (cho phép tới 120 participants trên `127.0.0.1`, đủ gánh thoải mái 5 robot đồng thời) và đặt `export CYCLONEDDS_URI="file://$HOME/New_Era/ROS2-Learning/config/cyclonedds_multi.xml"` trước khi khởi chạy mọi node.

> **Giá trị thực tiễn khi vận hành đa robot:**  
> - Luôn dùng chung **một cấu hình `CYCLONEDDS_URI` duy nhất** (`cyclonedds_multi.xml`) cho toàn bộ các terminal khi chạy từ 2 robot trở lên để đảm bảo tất cả participant nhìn thấy nhau trong cùng phạm vi chỉ số discovery.

---

## Module 2 — Thiết kế Đo kiểm Bất định & Giới hạn Phép đo Thời gian thực

### 2.1. Nâng cấp `task_runner.py` thu thập đồng thời Motion & Communication Metrics
Node `sequential_task_runner` được mở rộng để ghi tự động 16 trường dữ liệu vào `logs/<robot>_<scenario>_YYYYMMDD_HHMMSS.csv` sau mỗi lượt chạy:
- **Nhóm chuyển động:** `d_euclidean_m`, `d_path_m` (lấy từ `distance_remaining` hợp lệ đầu tiên của Nav2), `t_est_s`, `t_actual_s` (đo bằng `time.monotonic()`), `delta_t_s`, `v_eff_mps`.
- **Nhóm truyền thông:** `scan_latency_mean_ms` và `scan_latency_max_ms` từ `/<ns>/scan` (QoS `qos_profile_sensor_data`).
- **Nhóm năng lượng:** `battery_start_pct`, `battery_end_pct` từ `/<ns>/battery_state`.

### 2.2. Đánh giá khoa học phép đo độ trễ: One-Way Delay vs. Ping RTT
- **Hạn chế của phép đo một chiều (`time.time() - scan.header.stamp`):** So sánh đồng hồ **Laptop** với đồng hồ **Raspberry Pi**. Nếu 2 đồng hồ lệch nhau một hằng số $\delta_{\text{clk}}$ (thực nghiệm hôm nay ghi nhận $\delta_{\text{clk}} \approx -5\text{ ms}$, tức đồng hồ RPi nhanh hơn Laptop ~5 ms), giá trị trung bình sẽ bị dịch hằng số (thậm chí âm).
- **Cách sử dụng đúng về mặt khoa học:**
  - Dùng `scan_latency_max_ms` để phát hiện **đột biến trễ (*network spikes* / jitter)** trong suốt quá trình robot di chuyển.
  - Dùng **Ping RTT** (`ping -c 30 <ROBOT_IP>`) để đo độ trễ mạng hai chiều không phụ thuộc đồng bộ đồng hồ: kết quả đo thực tế trên Wi-Fi lab cho **`0% packet loss`, `RTT min/avg/max/mdev = 9.1 / 51.4 / 293.5 / 61.6 ms`**.

---

## Module 3 — Phân tích Thống kê 18 File CSV (53 Chặng) & Đường cong Tải 1 → 2 → 3 Robot

### 3.1. Tổng hợp dữ liệu thực nghiệm (`53 / 53` chặng `OK` 100%, `0 FAIL`)

| Kịch bản | Số chặng (`n`) | Vận tốc hiệu dụng $v_{\text{eff}}$ ($\mu \pm \sigma$) | Độ lệch TB $\overline{\Delta t}$ | `scan_lat_max` (trung vị / đỉnh) |
| :--- | :---: | :---: | :---: | :---: |
| **`static`** (1 robot `/robot3`, `v_nom=0.20`) | 6 | `0.172 ± 0.020 m/s` | `+4.12 s` | `81.2 ms` / **`2694.2 ms`** |
| **`dynamic`** (1 robot `/robot3`, cản nhẹ 2–3s) | 6 | `0.178 ± 0.015 m/s` | `+3.45 s` | `116.9 ms` / **`1146.6 ms`** |
| **`multi2`** (2 robot `/robot3`, `/robot1`) | 14 | `0.177 ± 0.052 m/s` | `+3.72 s` | `73.7 ms` / `238.7 ms` |
| **`multi3`** (3 robot `/robot1`, `/robot2`, `/robot3`) | 27 | `0.164 ± 0.042 m/s` | `+1.13 s` | `58.5 ms` / `97.8 ms` |

**Các nhận định định lượng rút ra từ dữ liệu thực tế:**
1. **Bất định truyền thông xuất hiện theo dạng xung đột biến (*heavy-tailed spikes*):** Đa số thời gian độ trễ đỉnh dưới `100–240 ms`, nhưng đột ngột xuất hiện các xung trễ **`1.15 s`** và **`2.69 s`** trên Wi-Fi lab. Đúng chặng gặp xung `2.69 s`, thời gian hoàn thành kéo dài thêm `+4.4 s` — khẳng định giá trị thực tế của việc đặt `transform_tolerance: 2.0` trong `local_costmap`/`global_costmap`.
2. **Chi phí xoay hướng chi phối mạnh các chặng ngắn:** Ở chặng `R1_B` (chỉ dài `1.01 m` nhưng phải quay đầu 180° từ `+90°` sang `-90°`), vận tốc hiệu dụng tụt xuống chỉ còn **`0.064 m/s`** (`t_actual = 15.9 s`), làm độ lệch chuẩn $\sigma(v_{\text{eff}})$ trong `multi2`/`multi3` tăng gấp đôi (`±0.042–0.052 m/s`) so với đường dài thẳng.

### 3.2. Đường cong tài nguyên phần cứng (Laptop `i7-12700H`, 20 luồng, 16 GB RAM)

| Quy mô hệ thống | Tải CPU thực đo | Tổng RAM RSS (ROS 2 + AMCL + Nav2 + Zenoh) | Ghi chú cấu phần RAM / 1 robot |
| :--- | :---: | :---: | :--- |
| **2 robot** (+ 2 cửa sổ RViz2) | ~10.4% | `1.65 GB` | `rviz2`: ~215–291 MB; trọn bộ `Nav2` (10 node): ~450 MB; `amcl+map_server`: ~84 MB; `zenoh`: ~40 MB |
| **3 robot** (đang chạy đồng thời) | **16.9%** (`83.1% idle`) | **`2.78 GB`** | Tổng không mở RViz2 chỉ ~`0.57 GB`/robot; máy còn trống `6.8 GB` |
| **Dự phóng 5 robot** (tắt RViz2) | ~28–35% | **~2.9–3.2 GB** | Hoàn toàn nằm gọn trong khả năng CPU/RAM laptop; nút thắt cần lưu ý khi lên 5 robot là **tranh chấp Wi-Fi** và **xung đột giao lộ** |

- **Đánh đổi kiến trúc cho sân thoáng (Nav2 vs. Localization + Bộ bám quỹ đạo gọn):** Nếu chạy 5 robot trên sân thoáng đã có bộ điều phối trung tâm cấp waypoint không va chạm, có thể cân nhắc thay dàn `Nav2` (10 node, MPPI 2000 quỹ đạo) bằng `AMCL` (hoặc `slam_toolbox` chế độ `localization`) kết hợp bộ bám waypoint gọn (Pure Pursuit / PID + lớp phanh khẩn cấp theo `/scan`) để giảm thêm tải CPU và làm thời gian di chuyển ổn định hơn; đánh đổi là mất khả năng tự lách vật cản phức tạp của `local_costmap`.

---

## Module 4 — Root-Cause Debugging Đa Robot (2 Sự cố Điển hình Day 04)

1. **`Failed to find a free participant index for domain 0` khi bật robot thứ 2 / thứ 3:**
   - *Dấu hiệu:* `rmw_cyclonedds_cpp` hoặc `zenoh-bridge-ros2dds` crash ngay khi khởi tạo node mới.
   - *Nguyên nhân:* `cyclonedds_laptop.xml` mặc định không nâng `MaxAutoParticipantIndex`.
   - *Khắc phục:* Tạo và dùng chung `config/cyclonedds_multi.xml` với `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>`.
2. **RViz2 của `/robot2` không hiện `LaserScan` dù `/robot2/scan` đang phát đều & đồng hồ khớp (`+0.015 s`):**
   - *Chẩn đoán:* Kiểm tra trực tiếp `/robot2/tf_static` (`TRANSIENT_LOCAL`) thấy chỉ có 24 khớp của Create 3 (`cliff_*`, `bump_*`), **`has_rplidar=False`** do `zenoh-bridge-ros2dds` giữ `KEEP_LAST(1)` làm ghi đè gói của `robot_state_publisher`.
   - *Khắc phục sạch trên laptop (không can thiệp RPi):* Đọc tọa độ cơ khí chuẩn bằng `tf2_echo base_link rplidar_link` từ `/robot3` (`x=-0.040, y=0.0, z=0.193, yaw=90°`) và chạy `tf2_ros static_transform_publisher` phát bù vào `/robot2/tf_static` → tia LiDAR hiện ngay lập tức, AMCL và Nav2 chạy trọn vòng `OK` 100%.

---

## Phần Ôn tập tổng hợp (thực hiện sau khi hoàn thành cả 4 Module)

1. Giải thích tại sao `tb_all.sh` (1 Zenoh bridge/robot) vượt trội hơn 1 bridge chung khi vận hành 3–5 robot, và vì sao CycloneDDS unicast cần `<MaxAutoParticipantIndex>120</MaxAutoParticipantIndex>`.
2. Tại sao giá trị trung bình của `scan_latency_ms` trong CSV lại xuất hiện số âm (`-5 ms`), và ta nên kết hợp `scan_latency_max_ms` với `ping` RTT như thế nào để đánh giá chính xác bất định truyền thông?
3. Từ số liệu 53 chặng và phép đo RAM/CPU (`16.9%` CPU, `2.78 GB` RSS cho 3 robot), hãy đánh giá nút thắt lớn nhất khi mở rộng từ 3 lên 5 robot nằm ở đâu (RAM, CPU, Wi-Fi hay điều phối giao lộ)?
4. Trình bày 3 bước chẩn đoán đã dùng để phát hiện `/robot2` mất khớp tĩnh `base_link → rplidar_link` và giải thích vì sao dùng `static_transform_publisher` trên laptop khắc phục được mà không cần động vào cấu hình robot.

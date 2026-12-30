# Sổ tay Kỹ thuật Day 08 — Hiệu chỉnh Cự ly LiDAR (`range_correction`), Bản đồ Chuẩn & Ứng dụng Giám sát Đội xe AMR (V4 HMI)

> **Mục tiêu buổi làm việc:** Xác minh nguyên nhân gốc của suy giảm định vị V4 ở Day 07 bằng đo kiểm định lượng LiDAR 2D trên 3 robot thật (`/robot1`, `/robot2`, `/robot3`), hiệu chỉnh tham số `range_correction = [0.0, b, c]`, quét lại bản đồ chuẩn thước dây, thực nghiệm lặp lại `n = 6` lượt (`36/36` nhiệm vụ) và đóng gói ứng dụng giám sát/điều phối Desktop App (ISA-101) di động đa nền tảng.

---

## Module 1: Chẩn đoán loại trừ & Hiệu chỉnh Cự ly LiDAR 2D (`range_correction`)

### 1.1. Kiểm chứng loại trừ 3 giả thuyết phần mềm trước khi đo cảm biến
Sử dụng công cụ [`scripts/calib_lidar.py`](../scripts/calib_lidar.py) (`--mode clock`) đo trực tiếp trên 3 cầu Zenoh độc lập:
- **Xung đột publisher `/<ns>/pose`:** Cả 3 xe đều có `0` publisher trước khi bật localizer → loại trừ khả năng service nền trên RPi xung đột.
- **Đủ cảm biến `/imu` & đồng bộ đồng hồ nội bộ robot:** Cả 3 xe đều có `/imu`; độ lệch nội bộ `stamp(odom) - stamp(scan)` nằm trong khoảng `-18.3 ms` đến `-34.2 ms` (ổn định).

### 1.2. Bản chất vật lý của sai số bậc hai trên RPLiDAR A1M8 và phương pháp đo
RPLiDAR A1M8 đo khoảng cách bằng nguyên lý **tam giác đạc quang học (optical triangulation)**: sai lệch góc nhỏ ở hệ thấu kính/đầu thu tạo ra sai số khoảng cách tăng **phi tuyến theo bậc hai của cự ly** ($r_{\text{true}} \approx b \cdot r_{\text{lidar}} + c \cdot r_{\text{lidar}}^2$).
- **Thiết lập đo:** Tấm Formex trắng mờ phẳng (rộng ~1.8 m, dư phủ cửa sổ lấy mẫu `±3°` là `0.63 m` ở `6 m`) đặt khít đường ron gạch mốc `0`; căn **tâm trục xoay tháp LiDAR** (lùi `4.0 cm` sau tâm Create 3 theo `laser_offset = [-0.04, 0, +π/2]`) tại 6 mốc gạch `1, 3, 5, 7, 10, 12` viên (`tile_size = 0.604 m`, từ `0.604 m` đến `7.248 m`), lấy trung vị 25 khung quét tại mỗi mốc và kiểm tra độ lệch góc mũi xe (`skew < 1.0 cm`).

### 1.3. Kết quả đo thực tế trên 3 robot (`0.604 m → 7.248 m`)

| Robot | Sai số thô @ 3.02 m | Sai số thô @ 4.23 m | Sai số thô @ 6.04 m | Sai số thô @ 7.25 m | `range_correction = [0.0, b, c]` | Sai số max sau hiệu chỉnh | Phù hợp quét map? |
|---|---:|---:|---:|---:|---|---:|---|
| **`/robot1`** | `+10.4 cm` | `+21.2 cm` | `+38.4 cm` | **`+61.2 cm`** | `[0.0, 0.99801, -0.009510]` | `2.12 cm` | Không (`+29 cm` @ 5m) |
| **`/robot2`** | `-0.6 cm` | `+1.2 cm` | `+1.6 cm` | **`+0.8 cm`** | `[0.0, 1.00040, -0.000316]` | `0.80 cm` | **Có (`~1.4 cm` @ 5m)** |
| **`/robot3`** | `+8.0 cm` | `+16.4 cm` | `+33.6 cm` | **`+55.2 cm`** | `[0.0, 1.00608, -0.009683]` | `1.89 cm` | Không (`+24 cm` @ 5m) |

- **Kết luận nhân quả cho sự cố Day 07:** Ở Day 07, bản đồ `kltn_arena_v4` được quét bằng `/robot3` (có sai số thô `+33.6 cm` ở 6 m và `+55.2 cm` ở 7.25 m), dẫn tới tường bản đồ bị giãn phi tuyến. Khi dùng `/robot2` (chuẩn thước dây `< 1.6 cm` trên toàn dải) quét lại bản đồ mới [`maps/kltn_arena_v4_r2.yaml`](../maps/kltn_arena_v4_r2.yaml) (`165 × 277 px`, `min_edge_clearance = 0.489 m` trên [`config/grid_kltn_v4_r2_4x4.yaml`](../config/grid_kltn_v4_r2_4x4.yaml)) và nạp `range_correction` riêng cho từng xe vào [`scripts/run_v4_localizers.sh`](../scripts/run_v4_localizers.sh), sai số định vị lập tức hội tụ.

---

## Module 2: Thực nghiệm lặp lại V4 đã hiệu chỉnh (`n = 6`, `36/36 OK`) & Đối sánh V3 vs. V4

Thực hiện **5 lượt liên tiếp** từ terminal (không đặt lại xe giữa các lượt, kéo dài 30.5 phút) và **1 lượt bổ sung** khởi chạy trực tiếp từ Desktop App HMI có ghi quỹ đạo thật 10 Hz (`logs/fleet_traj_v4loc_20261230_161012.csv`, `5,748` dòng mẫu).

| Cấu hình thử nghiệm | Mẫu (`n`) | Tỷ lệ hoàn thành | Quãng đường tổng | `CTE` TB ± SD (theo lượt) | `CTE` Max | Mất định vị (`lost`) |
|---|---:|---:|---:|---:|---:|---:|
| **V3 (AMCL 180 tia)** — Day 06 | `n = 4` (24 tasks) | `100%` | `258.80 m` | `2.13 ± 0.11 cm` | `4.20 cm` | 0 |
| **V4 chưa hiệu chỉnh (`kltn_arena_v4`)** — Day 07 | `n = 1` (6 tasks) | `83.3%` | `54.40 m` | `10.88 cm` | `18.90 cm` | 9 |
| **V4 đã hiệu chỉnh (`kltn_arena_v4_r2` + `[0,b,c]`)** — Day 08 | **`n = 6` (36 tasks)** | **`100%`** | **`380.22 m`** | **`1.62 ± 0.19 cm`** | **`2.60 cm`** | **`0`** |

- **Độ ổn định bộ lọc `tb4_localizer` trên 5 lượt liên tiếp (`42,973` lượt cập nhật LiDAR):**
  - Toàn bộ 3 robot đạt `gated = 0`, `skipped = 0`, `icp-fail = 0`, `NIS<95% = 100%`.
  - Độ lệch trung vị tia-tường `eps = 2.1–2.5 cm`; tỷ lệ tia khớp tường trung vị `on-wall = 93–98%` (thấp nhất `74%` khi 2 xe cắt sát nhau).
  - Độ lặp lại thời gian hoàn thành từng task đạt `±0.2–0.7 s`; sai lệch vị trí về `HOME` sau 5 lượt chỉ `3.1–4.1 cm`.
  - Mức giảm `CTE` trung bình của V4 đã hiệu chỉnh so với V3 AMCL là **`-23.9%`** (trên `n = 6`, hoặc `-26.3%` trên 5 lượt liên tiếp) và giảm `CTE` cực đại từ `4.20 cm` xuống `2.60 cm` (`-38.1%`).

---

## Module 3: Ứng dụng Giám sát & Điều phối Đội xe (V4 Desktop App HMI)

Thiết kế theo chuẩn **ISA-101 / Grafana dark industrial** (hỗ trợ chuyển tức thì Light/Dark mode, bố cục kéo thả độ rộng, tiếng Việt súc tích, không phụ thuộc gói pip ngoài hay CDN):
- **Kiến trúc Backend ([`hmi/fleet_hmi_server.py`](../hmi/fleet_hmi_server.py)):** Node `rclpy` + `ThreadingHTTPServer` + **Server-Sent Events (`/api/stream`)** tách khỏi vòng render 60 FPS của Canvas 2D; đứng hoàn toàn sau cầu Zenoh `tb` (0% chỉnh sửa cấu hình phần cứng/RPi).
- **Tính năng vận hành & Real-to-Sim / Sim-to-Real:**
  - Giám sát pose 20 Hz (`/<ns>/pose`), vận tốc bánh xe thật (`/<ns>/odom`), pin (`/battery_state`), dock (`/dock_status`), sức khỏe localizer, trạng thái thực (`RUN / TURN / YIELD / DWELL / READY / OFFLINE / ERR`) và mã task (`T1..T6`) trực tiếp từ dispatcher.
  - **On-Demand LiDAR (`Soi LiDAR`):** Chỉ subscribe `/<ns>/scan` khi người dùng chọn 1 xe cụ thể.
  - **Ghi quỹ đạo thật 10 Hz (`central_dispatcher.py` → `logs/fleet_traj_*.csv`):** Lưu `(t, x, y, yaw, v_lin, w_ang, state, task_id)` cho phép phát lại đúng tốc độ thật `1×` (hoặc `2× / 4× / 8×`) với góc xoay liên tục; hỗ trợ thêm bộ mô phỏng động học + khóa mutex chống va chạm cho các file CSV tổng kết cũ.
  - **Đa bản đồ & sẵn sàng 5 robot:** Dropdown chọn map + nút **`+ Tải map`** (`.yaml` + `.pgm`), giữ mặc định `kltn_arena_v4_r2.yaml`; nút **`Mở rộng 5 xe`** mở thêm `/robot4, /robot5` (điền `range_correction` tại [`scripts/run_v4_localizers.sh`](../scripts/run_v4_localizers.sh)).
  - **Đóng gói di động:** [`hmi/install_desktop_app.sh`](../hmi/install_desktop_app.sh) & [`hmi/launch_desktop_app.sh`](../hmi/launch_desktop_app.sh) (Ubuntu/Linux, mở cửa sổ app độc lập không thanh địa chỉ), [`hmi/launch_desktop_app.bat`](../hmi/launch_desktop_app.bat) (Windows), hỗ trợ chia sẻ LAN + PWA `Install App`.

---

## Prompt mẫu tự học chuyên sâu (Tải file này lên Gemini Web)

```text
Hãy dựa trên tài liệu Day 08 đính kèm để giảng giải chuyên sâu theo từng Module (1 → 2 → 3).
Với mỗi Module:
1. Giải thích bản chất toán học/kỹ thuật (mô hình sai số tam giác đạc bậc hai trên LiDAR 2D, vì sao bản đồ quét bởi LiDAR sai tỷ lệ lại gây sụp đổ cả localizer trên chính xe đó, cách phân tách vòng render Canvas 60 FPS với luồng telemetry SSE trong HMI công nghiệp ISA-101).
2. Chỉ rõ điều kiện biên và giả định để kết quả còn đúng (ví dụ: giới hạn hiệu chỉnh đa thức bậc 2 ở cự ly > 8 m, giới hạn tải Wi-Fi khi mở rộng từ 3 lên 5 xe chạy localizer trên laptop, khác biệt giữa `ros2 topic delay` khi chưa đồng bộ NTP và đo jitter qua `ros2 topic hz`).
3. Cuối mỗi Module, đặt 1–2 câu hỏi kiểm tra bản chất (không hỏi thuộc lòng lệnh) rồi chờ tôi trả lời trước khi chuyển sang Module tiếp theo.
```

---

## Tài liệu tham khảo chính thức

- **ROS 2 Jazzy CLI & Topic Diagnostics (`delay`, `hz`, QoS):** https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html
- **ISA-101 Human Machine Interfaces for Process Automation Systems (Overview):** https://www.isa.org/standards-and-publications/isa-standards/isa-standards-committees/isa101
- **MDN Server-Sent Events (`EventSource`) & HTML5 Canvas 2D:** https://developer.mozilla.org/en-US/docs/Web/API/Server-sent_events/Using_server-sent_events
- **TurtleBot 4 Standard & RPLiDAR A1M8 Technical Specifications:** https://turtlebot.github.io/turtlebot4-user-manual/overview/features.html

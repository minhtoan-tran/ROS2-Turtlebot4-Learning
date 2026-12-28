# Day 06 — Nền tảng Chống Trôi Định Vị, Lưới Có Hướng 1 Chiều & Cơ chế Deadlock Đa Robot (V3)

> **Prompt hướng dẫn tự học (dán cùng file này lên Gemini Web):**  
> *"Hãy đóng vai giảng viên Robotics & ROS 2 hướng dẫn tôi ôn tập sâu tài liệu dưới đây theo đúng 4 Module. Với từng Module: (1) Giảng rõ từ gốc bản chất toán học/hệ thống và 'tại sao phải thiết kế như vậy' gắn với số liệu/lỗi thực tế trong file; (2) Đúc kết 3 ý cốt lõi; (3) Đặt 1–2 câu hỏi ngắn kiểm tra hiểu bản chất trước khi sang Module kế tiếp. Sau khi xong cả 4 Module mới tổng hợp toàn cục và gợi ý hướng đào sâu."*

---

## Bức tranh tổng thể buổi thực nghiệm (2026-12-28)

Day 06 đánh dấu bước chuyển từ **chạy thử nghiệm được** (Day 05) sang **hệ thống có độ lặp lại cao và phân tích được bản chất sai số** trên 3 TurtleBot 4 thật (`/robot1`, `/robot2`, `/robot3`):
- **Quy mô kiểm chứng:** `n = 4` lượt chạy liên tiếp (**`24 / 24` tác vụ `OK`**, tổng quãng đường **`258.80 m`**, **không chỉnh lại xe giữa các lượt**).
- **Kết quả cốt lõi:** Sai số bám tâm làn **`CTE = 2.13 ± 0.11 cm`** (min `0.80 cm`, max `4.20 cm`), giảm **6.5×** so với Nav2 MPPI (`13.90 cm`) và **2.8×** so với Direct v1 (`5.92 cm`), **không có hiện tượng tích lũy trôi** qua 4 vòng (`2.18 → 2.22 → 1.97 → 2.15 cm`).
- **Giá trị kỹ thuật sâu nhất:** Dữ liệu lặp lại `n = 4` giúp bóc tách thành công **2 hiện tượng hệ thống quan trọng**: độ trễ khởi động `11.5–18.1 s` của `/robot2` (do khóa Node-to-Node trên cột lẻ) và phân bố 2 đỉnh (Bimodal) của cặp `(T3, T6)` (do *False-Positive Deadlock Breaker* trên lưới 1 chiều).

---

## Module 1: Định vị xác suất (AMCL vs. Scan-Matching), Tính quan sát hình học & Chống trượt bánh

### 1.1. Bản chất tại sao robot bị trôi trên sàn gạch bóng rộng trống?
Có **2 nguồn gốc vật lý – toán học** tách biệt:
1. **Nhiễu mô hình chuyển động (*Odometry Motion Noise / Wheel Micro-Slip*):**
   - Bộ điều khiển nhảy bậc vận tốc (`0 → 0.22 m/s` hoặc xoay gấp `0.60 rad/s`) tạo mô-men xoắn đột ngột trên sàn gạch bóng → bánh xe bị trượt vi mô. Encoder vẫn đếm đủ xung nhưng thân xe thực tế quay/tiến ít hơn → tích phân `/odom` sai lệch tích lũy theo từng khúc cua.
   - **Bản chất giải pháp — Hồ sơ vận tốc hình thang (*Trapezoidal Velocity Profile*):** Giới hạn gia tốc tuyến tính (`max_accel_v = 0.25 m/s²`), gia tốc góc (`max_accel_w = 0.60 rad/s²`) và hạ vận tốc xoay đỉnh (`max_w = 0.35 rad/s`) trong [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py) giữ lực tiếp tuyến bánh xe nằm dưới ngưỡng ma sát nghỉ của sàn gạch.
2. **Suy biến hình học hành lang (*Geometric Degeneracy / Poor Observability*):**
   - Khi sàn chỉ có 2 bức tường song song dài hai bên, các tia LiDAR 2D chỉ ràng buộc được sai số theo phương **ngang tường**, còn theo phương **dọc tường** hàm khả năng (*likelihood field*) bị phẳng → bộ lọc hạt AMCL không thể phân biệt xe đang tiến sớm hay trễ `20–30 cm`.
   - **Bản chất giải pháp — Mốc bất đối xứng + Tăng mật độ đo:**
     - Đặt **2 thùng carton so le** cao `≥ 25 cm` (cắt đúng mặt phẳng quét RPLIDAR `z = 19.3 cm`) tạo ra 4 cạnh vuông góc ở cự ly gần `1–2 m`, phục hồi tính quan sát được (*Observability*) theo cả 2 trục `X, Y` và phá đối xứng 180°.
     - Tinh chỉnh AMCL trong [`config/amcl_kltn.yaml`](../config/amcl_kltn.yaml): tăng `max_beams: 60 → 180` (tăng mật độ thông tin đo), siết `update_min_d: 0.25 → 0.10 m` và `update_min_a: 0.20 → 0.08 rad` (buộc bộ lọc cập nhật trọng số hạt dày hơn trước khi trôi kịp tích lũy), tăng `max_particles: 2500`.
     - **Bằng chứng thực nghiệm:** Ở bước `init_pose.py --auto-spin`, cả 3 robot tự hội tụ **`[CONVERGED]` chỉ trong `5.3–8.0 s`** (`std_xy ≈ 0.09–0.11 m`, `std_yaw ≈ 5.5–6.1°`) — nhanh gấp đôi Day 05.

### 1.2. So sánh bản chất: AMCL (Particle Filter) vs. `slam_toolbox` Localization (Scan-Matching)
- **AMCL:** Biểu diễn niềm tin vị trí bằng đám mây hạt (*Monte Carlo Localization* + *KLD-Sampling*), mạnh ở khả năng tự tìm lại vị trí khi đặt lệch lớn (`--auto-spin`), nhẹ CPU, nhưng độ chính xác bị giới hạn bởi số tia mẫu (`max_beams`) và độ phân giải bản đồ lưới (`0.05 m`).
- **`slam_toolbox` chế độ `localization` ([`scripts/slam_localize.launch.py`](../scripts/slam_localize.launch.py)):** So khớp trực tiếp toàn bộ ~550 tia LiDAR với đồ thị pose (`.posegraph`) bằng tối ưu hóa phi tuyến (Karto / Ceres) — độ mịn cao hơn khi đã biết pose ban đầu chính xác, được chuẩn bị sẵn để chạy đối chứng A/B.

### Gợi ý tìm hiểu sâu thêm (Module 1)
- **Monte Carlo Localization (MCL) & KLD-Sampling:** Chương 8 sách *Probabilistic Robotics* (Sebastian Thrun) — hiểu cách AMCL tự co giãn số hạt theo độ bất định (KL-Divergence).
- **Likelihood Field Sensor Model (`z_hit`, `z_rand`, `sigma_hit`):** Hiểu ý nghĩa xác suất của từng tham số trong `amcl_kltn.yaml` thay vì chỉnh mù.
- **SLAM Degeneracy (Zhang & Singh, ICRA 2016):** Phân tích trị riêng của ma trận thông tin (*Information Matrix*) để hiểu tại sao hành lang phẳng làm mất tính quan sát dọc trục.
- **Trapezoidal vs. S-Curve Motion Profiles:** Cách hạn chế gia tốc (*acceleration*) và độ giật (*jerk*) để chống trượt bánh trên robot vi sai (*differential-drive*).

---

## Module 2: Hệ quy chiếu TF2, Phép ghép Pose 20 Hz & Kiến trúc Không-Nav2 (`--direct`)

### 2.1. Tại sao không điều khiển bằng `/amcl_pose` mà phải ghép `T(map → odom) · T(odom → base_link)`?
- **Bản chất tần số & độ trễ:** `/amcl_pose` chỉ được phát khi robot di chuyển vượt ngưỡng `update_min_d / update_min_a` (thường `1–3 Hz`, giật cục). Nếu đưa tín hiệu `2 Hz` vào vòng lặp điều khiển, xe sẽ lắc mạnh quanh đường thẳng.
- **Cơ chế chuẩn của cây TF2 trong ROS 2:**
  $$T_{\text{map}\to\text{base}}(t) = T_{\text{map}\to\text{odom}}(t_{\text{AMCL}}) \cdot T_{\text{odom}\to\text{base}}(t_{\text{odom}})$$
  - `T(map → odom)` là **lượng hiệu chỉnh trôi** do AMCL cập nhật chậm (chỉ thay đổi nhỏ theo từng bước).
  - `T(odom → base_link)` từ `/<ns>/odom` chạy mượt ở `20–50 Hz`.
  - Khi ghép hai phép biến đổi 2D này trong [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py), bộ điều khiển có được tư thế vừa **mượt 20 Hz** vừa **không bị trôi dài hạn**.

### 2.2. Xử lý bản đồ nghiêng bằng phép xoay hệ tọa độ 2D
- Do dịch vụ `/robot3/reset_pose` không được `create3_repub` chuyển tiếp, bản đồ SLAM `kltn_arena_boxes` nghiêng `+17.72°` (`wall_forward_yaw_rad = +1.8801 rad`).
- Thay vì ép reset phần cứng, toàn bộ lưới `4×4` được định nghĩa trong hệ trục gắn tường `(u, v)` rồi biến đổi sang tọa độ bản đồ `(x, y)` trong [`config/grid_kltn_boxes_4x4.yaml`](../config/grid_kltn_boxes_4x4.yaml), đảm bảo mọi cạnh lưới song song `0.00°` với tường/gạch và giữ khoảng hở an toàn tối thiểu `0.44 m` quanh 2 thùng.

### 2.3. Đánh đổi kiến trúc: Nav2 MPPI vs. Direct Grid Controller (`--direct`)
- **Nav2 MPPI:** Mạnh khi môi trường tự do, vật cản xuất hiện bất ngờ cần bẻ đường cong mượt; nhưng nặng RAM (`~500–600 MB/robot`), dễ tạo *ghost obstacles* trên `local_costmap`, và hay cắt góc cua 90° (`CTE = 25.8–26.2 cm`).
- **Direct Grid Controller (`--direct`):** Chỉ giữ tầng Localization, thay toàn bộ Nav2 Navigation bằng bộ điều khiển 2 pha (**Xoay tại chỗ đúng góc lưới → Đi thẳng bám tâm làn**) + phanh khẩn cấp LiDAR phía trước. Giảm RAM ~`1.5–1.8 GB` cho 3 xe (dư địa mở rộng 5 xe) và giảm `CTE` hơn 6 lần.

### Gợi ý tìm hiểu sâu thêm (Module 2)
- **REP-105 (Coordinate Frames for Mobile Platforms):** Quy chuẩn chính thức của ROS 2 về vai trò của `map`, `odom`, `base_link` và tại sao `odom` phải liên tục còn `map` có thể nhảy rời rạc.
- **Biến đổi cứng 2D trên nhóm Lie $SE(2)$:** Cách nhân ma trận biến đổi đồng nhất `3×3` để hiểu bản chất phép ghép `map → odom → base_link`.
- **Differential-Drive Kinematics & Pure Pursuit / Stanley Controller:** So sánh bộ điều khiển *Rotate-in-Place → Straight* hiện tại với *Pure Pursuit* hoặc *Stanley* khi cần giữ tốc độ cao qua khúc cua.

---

## Module 3: Lý thuyết Đồ thị Có hướng 1 Chiều, Khóa Tài nguyên & Bản chất Deadlock

### 3.1. Tại sao dùng đồ thị 1 chiều luân phiên `4×4` (`--directed`)?
- **Quy tắc chiều đi:** Cột chẵn đi lên (`+r`), cột lẻ đi xuống (`-r`); hàng chẵn đi trái (`-c`), hàng lẻ đi phải (`+c`).
- **Tính liên thông mạnh (*Strongly Connected Directed Graph*):** Mọi nút đều đi tới được mọi nút khác mà không bao giờ có 2 xe đi ngược chiều trên cùng 1 cạnh → **triệt tiêu xung đột đối đầu (*Head-on / Edge Swap Conflict*) ngay từ tầng đồ thị**.
- **Chu trình Single-Load + Tín hiệu thực tế:** 6 đơn `P → C/D`, dừng thao tác `2.0 s` đúng tại điểm nhận/trả hàng của tác vụ hiện tại kèm tín hiệu âm thanh `/<ns>/cmd_audio` (`1 bíp 880 Hz` khi Pickup, `2 bíp 660→990 Hz` khi Dropoff).

### 3.2. Phân tích 2 cơ chế gây trễ quan trọng đã đo được trên thực tế

#### (A) Độ trễ khởi động `11.5–18.1 s` của `/robot2` (Khóa Node-to-Node + Hình học cột lẻ)
- Ở `t = 0`, `/robot1 (0,0)` và `/robot3 (2,0)` nằm trên cột chẵn nên đi thẳng lên ngay.
- `/robot2 (1,0)` nằm trên cột lẻ + hàng chẵn → lối thoát hợp lệ duy nhất là sang trái vào `(0,0)` đang bị `/robot1` khóa giữ cho tới khi `/robot1` đi hết `1.95 m` tới `(0,1)`.
- **Nguyên lý tối ưu (*Early Lock Release*):** Giải phóng khóa ô cũ ngay khi thân xe đã rời tâm ô cũ `> 0.70 m` (gấp đôi đường kính `0.34 m`) thay vì chờ chạm đích ô mới.

#### (B) Giải mã phân bố 2 đỉnh (Bimodal) của `(T3, T6)` — *False-Positive Deadlock Breaker*
Khi ghép cặp 2 tác vụ cùng tranh trạm `P3 (3,1)` qua 4 lượt:
- **Run 1 & Run 3:** `/robot3` vào `P3` trước (`T3 = 105.3 / 107.8 s`, `wait = 0 s`) → `/robot2` đến sau chờ chạm ngưỡng `2.5 s` (`wait = 2.5 s` = **1×**), bị ép Step-Aside đi vòng 1 lượt (`T6 = 156.8 / 153.9 s`, tăng `+48 s`).
- **Run 2 & Run 4:** `/robot2` vào `P3` trước (`T6 = 107.3 / 108.8 s`, `wait = 0 s`) → `/robot3` đến sau chạm ngưỡng `2.5 s` (**2×**, `wait = 5.0–5.1 s`), bị ép Step-Aside 2 lần (`T3 = 200.2 / 199.0 s`, tăng `+93 s`).
- **Bản chất sai lầm thiết kế được phát hiện:** Trên lưới 1 chiều, một xe đứng chờ xe trước thao tác `2.0 s` + rời nút `~4 s` là **chờ hợp lệ (Blocking / Congestion)**, **KHÔNG phải Deadlock**. Đặt timeout `2.5 s` tạo ra **cảnh báo giả (*False-Positive Deadlock*)** gây phạt nặng hơn nhiều so với đứng chờ thêm `3 s`.

### Gợi ý tìm hiểu sâu thêm (Module 3)
- **Multi-Agent Path Finding (MAPF) & Conflict-Based Search (CBS):** Phân biệt *Vertex Conflict* (tranh nút) và *Edge/Swap Conflict* (đối đầu cạnh), và cách CBS/Prioritized Planning giải quyết theo không gian–thời gian `(x, y, t)`.
- **4 Điều kiện Coffman & Đồ thị Chờ (*Wait-For Graph — WFG*):** Cách phát hiện deadlock chính xác bằng thuật toán tìm chu trình có hướng (*Cycle Detection*, DFS) trên đồ thị chờ `A → B → ... → A` thay vì dùng timeout mù.
- **Livelock vs. Deadlock:** Hiểu hiện tượng xe liên tục né qua né lại không tiến gần đích (rất dễ xảy ra khi đặt ngưỡng Step-Aside quá nhạy).

---

## Module 4: Phương pháp Thực nghiệm, Thống kê Lặp lại (`n = 4`) & Bất định Thực tế

### 4.1. Tổng hợp dữ liệu thực nghiệm `n = 4` (`24/24 OK`, `258.80 m`)

| Lượt chạy | Tỷ lệ đạt | `CTE` mean | `CTE` min / max | Tổng `wait` | `Scan lat max` |
|---|---:|---:|---:|---:|---:|
| Run 1 (`17:30`) | `6/6` | `2.18 cm` | `1.50 / 3.30 cm` | `20.6 s` | `670.6 ms` |
| Run 2 (`17:44`) | `6/6` | `2.22 cm` | `0.90 / 4.00 cm` | `17.6 s` | `660.7 ms` |
| Run 3 (`17:56`) | `6/6` | `1.97 cm` | `0.80 / 3.10 cm` | `14.0 s` | `776.9 ms` |
| Run 4 (`18:04`) | `6/6` | `2.15 cm` | `1.20 / 4.20 cm` | `17.6 s` | `689.4 ms` |
| **Tổng / TB (`n=4`)** | **`24/24`** | **`2.13 ± 0.11 cm`** | **`0.80 / 4.20 cm`** | **`17.5 ± 2.7 s`** | **`652.5 ± 37.3 ms`** |

- **Theo từng robot (`8` task/xe):** `/robot1` (`1.60 ± 0.59 cm`), `/robot2` (`1.75 ± 0.41 cm`), `/robot3` (`3.04 ± 0.76 cm`).

### 4.2. Phân tách 2 loại sai số thời gian trong dữ liệu thực
1. **Sai số mô hình có hệ thống (*Systematic Model Bias*):** Công thức `t_est = d / 0.22` bỏ qua `4.0 s` thao tác + `~5–6 s` cho mỗi lần xoay 90° với `max_w = 0.35 rad/s` + ramp → tạo ra độ lệch cố định (như `T4` luôn đạt `133.4 ± 0.7 s` so với `t_est = 62.7 s`). Loại sai số này **có thể dự đoán và hiệu chỉnh được** bằng mô hình thời gian có cộng số góc cua `N_turns`.
2. **Bất định ngẫu nhiên (*Stochastic Uncertainty*):**
   - **Bất định truyền thông:** Độ trễ `/scan` trên mạng lab dùng chung đạt `652.5 ± 37.3 ms` (peak `776.9 ms`).
   - **Bất định tương tác đa xe:** Chỉ cần lệch pha `1–2 s` khi tới nút giao tranh `P3`, thứ tự vào trạm đảo ngược và làm thời gian hoàn thành tác vụ nhảy giữa 2 trạng thái (`107 s` vs `155 s` / `200 s`) — minh họa rõ lý do lập lịch tĩnh (*offline static scheduling*) thường vỡ khi chạy trên robot thật.

### Gợi ý tìm hiểu sâu thêm (Module 4)
- **Systematic Error vs. Random (Stochastic) Uncertainty:** Cách hiệu chỉnh mô hình thời gian di chuyển thực tế $t_{\text{model}} = d / v_{\text{eff}} + N_{\text{turn}} \cdot t_{90^\circ} + t_{\text{service}}$ rồi chỉ mô hình hóa phần dư thành biến ngẫu nhiên.
- **Bimodal Distribution & Queueing Effects in Multi-Robot Systems:** Tại sao thời gian hoàn thành trong hệ thống đa robot thường không tuân theo phân phối chuẩn Gaussian mà hay lệch phải (*right-skewed*) hoặc 2 đỉnh (*bimodal*).
- **QoS & DDS Transport Latency (CycloneDDS + Zenoh):** Hiểu cách `Best Effort` vs `Reliable` và băng thông Wi-Fi chia sẻ ảnh hưởng đến độ trễ cảm biến khi tăng số robot từ 3 lên 5.

---

## Script đóng gói tiện ích (chống lỗi copy-paste)
- [`scripts/run_v3_init.sh`](../scripts/run_v3_init.sh): Khởi tạo `/initialpose` + `--auto-spin` cho 3 robot trên `kltn_arena_boxes`.
- [`scripts/run_v3_fleet.sh`](../scripts/run_v3_fleet.sh): Chạy `central_dispatcher.py --direct --directed` với lưới `grid_kltn_boxes_4x4.yaml` (`--service-time 2.0 --max-w 0.35`).
- [`scripts/stats_v3.sh`](../scripts/stats_v3.sh): Thống kê nhanh từ CSV mới nhất (hoặc `--all-today` để in gộp cả ngày).

# Day 06 — Hệ thống Điều phối V3: Lưới 1 Chiều 4×4, Chống Trôi Định Vị & Thực Nghiệm Lặp Lại (`n = 4`)

> **Prompt hướng dẫn tự học (dán cùng file này lên Gemini Web):**  
> *"Hãy đóng vai giảng viên Robotics & ROS 2 hướng dẫn tôi ôn tập sâu tài liệu dưới đây theo đúng 4 Module. Với từng Module: (1) Giảng rõ từ gốc cơ chế và 'tại sao phải thiết kế như vậy' gắn với số liệu/lỗi thực tế trong file; (2) Đúc kết 3 ý cốt lõi; (3) Đặt 1–2 câu hỏi ngắn kiểm tra hiểu trước khi sang Module kế tiếp. Sau khi xong cả 4 Module mới tổng hợp toàn cục."*

---

## Bức tranh tổng thể buổi thực nghiệm (2026-12-28)

Mục tiêu của Day 06 là giải quyết triệt để **2 vấn đề gốc rễ còn tồn đọng từ Day 05**:
1. **Độ trôi odometry & AMCL** khi 3 robot chạy trên sàn gạch bóng rộng trống (ít điểm tựa LiDAR gần, dẫn đến lệch vị trí/hướng khi quay về `HOME`).
2. **Xung đột đối đầu 2 chiều** trên lưới `3×4` (buộc phải né Step-Aside nhiều lần) và hoàn thiện quy trình kho chia chọn **Single-Load** chuẩn (`Parking → Pickup [2s + 1 bíp] → Chute [2s + 2 bíp]`).

Kết quả kiểm chứng trên 3 robot thật (`/robot1`, `/robot2`, `/robot3`) với **`n = 4` lượt chạy liên tiếp không chỉnh lại xe giữa các lượt**:
- **Tỷ lệ hoàn thành:** **`24 / 24` tác vụ `OK` (100%)**, tổng quãng đường **`258.80 m`**, **`0` va chạm**, **`0` lần vi phạm chiều đi**.
- **Độ chính xác bám làn (`CTE`):** **`2.13 ± 0.11 cm`** (min `0.80 cm`, max `4.20 cm`) — giảm **6.5×** so với Nav2 MPPI (`13.90 cm`) và giảm **2.8×** so với Direct v1 chưa tối ưu (`5.92 cm`), đồng thời **không tích lũy trôi** qua 4 lượt liên tục (`2.18 → 2.22 → 1.97 → 2.15 cm`).

---

## Module 1: Bộ 4 giải pháp chống trôi định vị (100% phía Laptop, không sửa RPi)

### 1.1. Tại sao bản Day 05 vẫn trôi khi về `HOME`?
- **Sàn gạch bóng + gia tốc tức thời:** Phát lệnh `/cmd_vel` nhảy bậc (`0 → 0.22 m/s` hoặc `0 → 0.60 rad/s`) làm bánh xe trượt vi mô (*micro-slip*), làm sai lệch tích phân encoder `/odom`.
- **Hành lang trống đối xứng:** Sàn thực nghiệm rộng `~4.9 m` chỉ có 2 tường dài hai bên → LiDAR thiếu đặc trưng dọc trục (*corridor degeneracy*), khiến AMCL mặc định (chỉ lấy `60` tia, cập nhật thưa `0.25 m / 0.20 rad`) khó kéo lại sai số dọc.

### 1.2. Cách khắc phục đồng bộ (4 lớp)
1. **Đặt 2 thùng carton so le làm cụm đảo Chute thật (`maps/kltn_arena_boxes.{pgm,yaml}`):**
   - Chiều cao `≥ 25 cm` nằm đúng mặt phẳng quét LiDAR (`z = 19.3 cm`).
   - Vai trò kép: vừa tạo hình học thực của kho chia chọn, vừa phá vỡ tính đối xứng 180° và cung cấp 4 góc vuông cố định ở cự ly gần `1–2 m` cho LiDAR bám chặt.
2. **Tinh chỉnh AMCL ([`config/amcl_kltn.yaml`](../config/amcl_kltn.yaml)):**
   - Tăng `max_beams: 180` (gấp 3× mặc định), siết ngưỡng cập nhật `update_min_d: 0.10 m`, `update_min_a: 0.08 rad`, `max_particles: 2500`, `transform_tolerance: 1.5 s`.
   - **Hiệu quả đo thực tế ở bước `init_pose.py --auto-spin`:** cả 3 xe tự hội tụ **`[CONVERGED]` chỉ trong `5.3–8.0 s`** với `std_xy ≈ 0.09–0.11 m` và `std_yaw ≈ 5.5–6.1°` (nhanh gấp đôi Day 05).
3. **Tăng/giảm tốc hình thang (*Trapezoidal Velocity Ramp*) trong [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py):**
   - Giới hạn gia tốc tuyến tính `max_accel_v = 0.25 m/s²`, gia tốc góc `max_accel_w = 0.60 rad/s²`, tốc độ xoay tối đa `max_w = 0.35 rad/s` (có cờ `--no-ramp` để đối chứng A/B).
4. **Chuẩn bị sẵn chế độ đối chứng `slam_toolbox` Localization:**
   - Cấu hình [`config/slam_localization_kltn.yaml`](../config/slam_localization_kltn.yaml) và wrapper [`scripts/slam_localize.launch.py`](../scripts/slam_localize.launch.py) để so khớp trực tiếp ~550 tia lên `.posegraph` trong các buổi đối chứng A/B tiếp theo.

### 1.3. Xử lý bản đồ nghiêng mà không cần reset odometry phần cứng
- Khi quét `kltn_arena_boxes`, dịch vụ `/robot3/reset_pose` không được `create3_repub` chuyển tiếp → bản đồ SLAM nghiêng `+17.72°` (`yaw_forward = +1.8801 rad = +107.7°`).
- **Giải pháp phần mềm:** Xoay toàn bộ lưới `4×4` trong [`config/grid_kltn_boxes_4x4.yaml`](../config/grid_kltn_boxes_4x4.yaml) khớp góc tường `0.00°` song song tuyệt đối với mạch gạch `60×60 cm`, bao trọn 2 thùng carton ở giữa các ô với khoảng hở tối thiểu **`min_edge_clearance = 0.44 m`** trên cả 16 nút và 24 cạnh.

---

## Module 2: Mạng lưới 1 chiều `4×4` & Chu trình Single-Load

### 2.1. Quy tắc chiều đi (Directed Grid `--directed`)
Trong [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py):
- **Cột chẵn (`0, 2`):** đi lên (`+r`) | **Cột lẻ (`1, 3`):** đi xuống (`-r`).
- **Hàng chẵn (`0, 2`):** đi sang trái (`-c`) | **Hàng lẻ (`1, 3`):** đi sang phải (`+c`).
- Đồ thị `4×4` có tính **liên thông mạnh (*strongly connected*)**: từ bất kỳ ô nào đều có đường hợp lệ tới mọi ô khác mà không bao giờ đi ngược chiều (`56/56` cạnh kiểm chứng, `0` vi phạm).
- **Bố trí trạm:**
  - Ô đỗ `R1=(0,0)`, `R2=(1,0)`, `R3=(2,0)` — **chừa trống góc `(3,0)`** làm làn thoát chung cho cột 3.
  - Trạm cấp hàng `P1=(0,1)`, `P2=(2,1)`, `P3=(3,1)`.
  - Ô xả hàng (Chute) `C1=(1,2)`, `C2=(2,2)`, `C3=(3,2)`, `D1=(0,3)`, `D2=(1,3)`, `D3=(3,3)`.

### 2.2. Chu trình Single-Load & Tín hiệu âm thanh Create 3
- 6 tác vụ chuẩn 100% `Pickup → Dropoff`: `T1:P1→D1`, `T2:P2→C2`, `T3:P3→D3`, `T4:P1→C1`, `T5:P2→D2`, `T6:P3→C3`.
- Chỉ dừng thao tác `--service-time 2.0` giây tại đúng điểm nhận/trả hàng của tác vụ hiện tại (các trạm đi ngang qua sẽ chạy thẳng).
- Phát âm thanh trực tiếp qua `/<ns>/cmd_audio` (`irobot_create_msgs/msg/AudioNoteVector`): **1 tiếng bíp cao (`880 Hz`)** khi lấy hàng, **2 tiếng bíp (`660 → 990 Hz`)** khi trả hàng.

---

## Module 3: Phân tích định lượng 4 lượt thực nghiệm (`n = 4`, `24/24 OK`)

### 3.1. Tổng hợp 4 lượt liên tiếp (`258.80 m`)

| Lượt chạy | Thành công | Quãng đường | **CTE mean** | CTE min / max | Tổng `wait` | `Scan lat max` |
|---|---:|---:|---:|---:|---:|---:|
| Run 1 (`17:30`) | `6/6` | 64.70 m | `2.18 cm` | `1.50 / 3.30 cm` | `20.6 s` | `670.6 ms` |
| Run 2 (`17:44`) | `6/6` | 64.70 m | `2.22 cm` | `0.90 / 4.00 cm` | `17.6 s` | `660.7 ms` |
| Run 3 (`17:56`) | `6/6` | 64.70 m | `1.97 cm` | `0.80 / 3.10 cm` | `14.0 s` | `776.9 ms` |
| Run 4 (`18:04`) | `6/6` | 64.70 m | `2.15 cm` | `1.20 / 4.20 cm` | `17.6 s` | `689.4 ms` |
| **Tổng / TB (`n=4`)** | **`24/24 (100%)`** | **`258.80 m`** | **`2.13 ± 0.11 cm`** | **`0.80 / 4.20 cm`** | **`17.5 ± 2.7 s`** | **`652.5 ± 37.3 ms`** |

### 3.2. Phân tích theo từng Robot (`8` tác vụ / robot)
- **`/robot1`:** `75.60 m`, `CTE = 1.60 ± 0.59 cm` (max `2.60 cm`), `wait = 0.0 s`.
- **`/robot2`:** `89.40 m`, `CTE = 1.75 ± 0.41 cm` (max `2.40 cm`), `wait = 59.8 s`.
- **`/robot3`:** `93.80 m`, `CTE = 3.04 ± 0.76 cm` (max `4.20 cm`), `wait = 10.1 s`.

### 3.3. So sánh tiến hóa 3 phiên bản (V1 → V2 → V3)

| Phiên bản | Quy mô kiểm chứng | Tỷ lệ đạt | `CTE` TB | `CTE` max | Đặc điểm kiến trúc |
|---|---:|---:|---:|---:|---|
| Day 05 — V1 (Nav2 MPPI) | 1 lượt (6 task, 21.6 m) | 100% | `13.90 cm` | `26.20 cm` | Full Nav2 `FollowPath` |
| Day 05 — V2 (Direct 2 chiều) | 2 lượt (12 task, 40.8 m) | 100% | `4.50 cm` | `8.50 cm` | Bỏ Nav2 Navigation, giữ AMCL mặc định |
| **Day 06 — V3 (Direct 1 chiều + Anti-drift)** | **4 lượt (24 task, 258.8 m)** | **100%** | **`2.13 ± 0.11 cm`** | **`4.20 cm`** | **AMCL tuned + 2 thùng mốc + Ramp + 1 chiều `4×4`** |

---

## Module 4: Hai phát hiện sâu về cơ chế khóa nút & Deadlock trên lưới 1 chiều

### 4.1. Tại sao `/robot2` luôn khởi động chậm `11.5–18.1 s` so với `/robot1` và `/robot3`?
- Tại `t = 0`: `/robot1` ở `(0,0)` (cột chẵn → đi lên) và `/robot3` ở `(2,0)` (cột chẵn → đi lên) đều có ô trước mặt trống nên xuất phát ngay.
- `/robot2` ở `(1,0)` (cột lẻ → đi xuống đụng tường; hàng chẵn → đi sang trái) nên **lối thoát duy nhất hợp lệ là đi vào `(0,0)`** — đúng ô `/robot1` đang giữ khóa.
- Vì khóa nút hiện tại giải phóng theo kiểu **Node-to-Node** (chỉ nhả `(0,0)` sau khi `/robot1` đi hết cạnh `1.95 m` tới `(0,1)`), `/robot2` buộc phải đứng chờ `11.5–18.1 s`.
- **Hướng tối ưu cho phiên bản sau:** Bổ sung **Early Lock Release** (nhả khóa ô cũ khi robot đã rời tâm ô cũ `> 0.70 m`, gấp đôi đường kính xe `0.34 m`) để rút thời gian chờ khởi động xuống `~3–4 s`.

### 4.2. Giải mã phân bố 2 đỉnh (Bimodal) ở cặp `(T3, T6)` — Lỗi *False-Positive Deadlock Breaker*
- Cả `T3:P3→D3` (`/robot3`) và `T6:P3→C3` (`/robot2`) đều dùng chung trạm `P3 (3,1)`.
- Số liệu 4 lượt chia làm 2 chế độ đối xứng hoàn hảo:
  - **Run 1 & Run 3:** `T3 = 105.3 / 107.8 s` (`wait = 0.0 s`) | `T6 = 156.8 / 153.9 s` (`wait = 2.5 s` = **1× ngưỡng `2.5 s`**).
  - **Run 2 & Run 4:** `T6 = 107.3 / 108.8 s` (`wait = 0.0 s`) | `T3 = 200.2 / 199.0 s` (`wait = 5.0–5.1 s` = **2× ngưỡng `2.5 s`**).
- **Nguyên nhân gốc:** Xe vào `P3` trước cần `2.0 s` thao tác + `~3–5 s` rời nút (`~6 s`), trong khi ngưỡng **Deadlock Breaker** đang đặt chỉ **`2.5 s`**. Xe đến sau vừa chờ quá `2.5 s` đã bị ép bước tránh (**Step-Aside**) sang ô khác; mà trên **lưới 1 chiều**, mỗi lần lệch làn sẽ bị cuốn đi trọn 1 vòng lớn (**phạt `+45–48 s`/lần**).
- **Bài học thiết kế:** Trên lưới 1 chiều (vốn đã không thể xảy ra đối đầu trực diện 2 chiều), ngưỡng Deadlock Breaker phải lớn hơn tổng thời gian thao tác + rời nút (`> 12–15 s`) hoặc chỉ kích hoạt khi phát hiện **chu trình chờ thực sự (*Wait-For Graph cycle*)**.

---

## Script đóng gói tiện ích (chống lỗi copy-paste)
- [`scripts/run_v3_init.sh`](../scripts/run_v3_init.sh): Khởi tạo `/initialpose` + `--auto-spin` cho 3 robot trên `kltn_arena_boxes`.
- [`scripts/run_v3_fleet.sh`](../scripts/run_v3_fleet.sh): Chạy `central_dispatcher.py --direct --directed` với lưới `grid_kltn_boxes_4x4.yaml` (`--service-time 2.0 --max-w 0.35`).
- [`scripts/stats_v3.sh`](../scripts/stats_v3.sh): Thống kê nhanh từ CSV mới nhất (hoặc `--all-today` để in gộp cả ngày).

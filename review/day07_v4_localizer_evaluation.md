# Day 07 — Tích hợp & Đánh giá Bộ định vị `tb4_localizer` (V4), Đối sánh V1–V4 & Thẩm định Kiến trúc HMI

> **Ngày thực nghiệm:** 2026-12-29  
> **Nền tảng kiểm chứng:** ROS 2 Jazzy, CycloneDDS (`cyclonedds_multi.xml`), Zenoh (`tb robot1 robot2 robot3`), `tb4_localizer` (`longnp54/localizer-tool`, build tại `~/localizer_ws`), 3 robot TurtleBot 4 Standard (`/robot1`, `/robot2`, `/robot3`) trên `kltn_arena_boxes.yaml` và `kltn_arena_v4.yaml`.

---

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 07 dưới đây lần lượt theo từng Module (Module 1 đến Module 4) và dừng lại sau mỗi Module để trao đổi:
1. Giải thích cơ chế nền tảng (WallField EDT, Branch-and-Bound Correlative Scan Matching, Point-to-Point ICP với Cauchy IRLS, Anchor EKF bù trễ odom_at(t_z), kiểm định NIS chi-square, Early Lock Release và đánh đổi kiến trúc HMI), chỉ rõ các giả định, ưu/nhược điểm và điều kiện biên gắn với dữ liệu thực nghiệm trong bài.
2. Tóm lược 2–3 luận điểm kỹ thuật cốt lõi của Module.
3. Đề xuất các nguồn tài liệu chính thức hoặc bài báo khoa học gốc tương ứng để đọc mở rộng sâu hơn.
4. Đặt 1 câu hỏi kiểm tra hiểu bản chất (trọng tâm vào cơ chế hoặc tình huống lỗi biên) trước khi chuyển sang Module kế tiếp.
```

---

## Tóm tắt bối cảnh & Phạm vi thực nghiệm

Day 07 kiểm chứng **phiên bản V4** bằng cách tích hợp bộ định vị 2D LiDAR nhẹ **`tb4_localizer`** (thuần Python + NumPy, không cần `map_server` hay `lifecycle_manager`) vào tầng điều phối trung tâm [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py), kết hợp 2 tối ưu điều phối rút ra từ Day 06 (`--deadlock-timeout 15.0` và `--early-release 0.70`), đồng thời quét thêm bản đồ mới `kltn_arena_v4.yaml` và thẩm định kiến trúc giao diện giám sát (HMI).

Kết quả kiểm chứng thực tế trên 3 robot cho thấy các **đánh đổi rõ ràng giữa V3 (`amcl_kltn.yaml`) và V4 (`tb4_localizer`)**, cung cấp cơ sở định lượng quan trọng cho lựa chọn tầng định vị ở các giai đoạn tiếp theo.

---

## Module 1 — Kiến trúc & Cơ chế Toán học của `tb4_localizer`

### 1.1. Ba tầng xử lý tách biệt với ROS 2
1. **Trường khoảng cách tường (`WallField` — `map_match.py`):**
   - Đọc bản đồ nhị phân `P5` (`.pgm/.yaml`, yêu cầu `origin[2] == 0`), lọc các ô tường tiếp giáp không gian trống.
   - Tiền tính **Exact Euclidean Distance Transform (EDT)** theo thuật toán **Felzenszwalb–Huttenlocher** ($O(N)$), lưu sẵn khoảng cách $d(x, y)$ và tọa độ ô tường gần nhất để truy vấn trong $O(1)$.
2. **Định vị toàn cục từ 1 scan (`GlobalMatcher` — `global_match.py`):**
   - Dùng **Branch-and-Bound Correlative Scan Matching** (*Hess et al., ICRA 2016*; *Olson, ICRA 2009*): xây kim tự tháp max-pooling $M_h$ kích thước $2^h \times 2^h$ (`depth = 6`), cắt tỉa chính xác không gian tìm kiếm trên luồng nền (*background thread*).
   - **Kiểm chứng tính duy nhất (*Rival Check*):** Chạy tìm kiếm thứ 2 loại trừ vùng `0.5 m / 30°` quanh nghiệm tốt nhất với ngưỡng `rival × best` (`0.8`). Chỉ chấp nhận nghiệm khi `on-wall ≥ 70%` và không có đối thủ vượt ngưỡng (`rival = -inf`).
3. **Bám quỹ đạo bằng Cauchy IRLS ICP + Anchor EKF (`anchor_ekf.py`):**
   - **Ước lượng *Anchor* $a$ (`map → odom`):** Do $p = a \oplus o$ và $a$ biến thiên chậm, bộ lọc lưu buffer `3.0 s` lịch sử `/odom` và nội suy chính xác $o(t_z)$ tại đúng thời điểm chụp scan $t_z$, giúp bù trễ truyền thông `0.1–0.7 s`.
   - **Trọng số Cauchy IRLS:** $\omega_k = 1 / (1 + (e_k / s)^2)$ giảm trọng số các tia ngoại lai (người đi qua, vật cản tạm, robot khác).
   - **Thích ứng trượt bánh & Kiểm định $\chi^2$:** Dựa vào sai lệch tốc độ góc `/odom` vs. `/imu` (`gyro_gap`) để tăng $Q_\theta$ khi trượt; loại bỏ fix ngoại lai bằng $\mathrm{NIS} = \nu^T S^{-1} \nu > 11.34$ (mức 99% của $\chi^2_3$) và giới hạn tốc độ hiệu chỉnh đầu ra (`rate_xy`, `rate_th_deg`) để xuất `/<ns>/pose` mượt ở `20 Hz`.

### 1.2. Ý nghĩa các chỉ số log chẩn đoán chính
- `eps` ($\varepsilon$): trung vị khoảng cách tia quét tới tường gần nhất (mức tốt `2–3 cm`; cảnh báo `> 5 cm`).
- `on-wall`: tỷ lệ `%` tia quét nằm trong `10 cm` tường (mức tốt `> 85%`; cảnh báo `< 70%`).
- `c`: độ tin cậy $c = \max(0,\, 1 - \varepsilon / 0.5\text{ m})$, ảnh hưởng trực tiếp tới ma trận nhiễu đo $R = \sigma^2 / c^2$.
- `gated`: số fix bị loại bởi cổng $\chi^2_3$ (`NIS > 11.34`).
- `skipped`: số scan bị bỏ qua vì `c < c_min` hoặc timestamp `/scan` nằm ngoài buffer `3.0 s` của `/odom`.
- `icp-fail`: số scan ICP thất bại (`< 30` tia, hoặc nghiệm lệch `> 0.5 m` / `> 10°` so với dự đoán EKF).

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 1)
- **Mã nguồn & tài liệu gốc:** [longnp54/localizer-tool](https://github.com/longnp54/localizer-tool) (`docs/01_theory.md` – `docs/04_tuning_troubleshooting.md`).
- **Branch-and-Bound Scan Matching:** W. Hess et al., *Real-Time Loop Closure in 2D LIDAR SLAM*, ICRA 2016 (Cartographer).
- **Exact Euclidean Distance Transform:** P. F. Felzenszwalb, D. P. Huttenlocher, *Distance Transforms of Sampled Functions*, Theory of Computing 2012.
- **EKF Joseph Form & NIS Consistency Testing:** Y. Bar-Shalom et al., *Estimation with Applications to Tracking and Navigation* — kiểm định tính nhất quán của bộ lọc Kalman qua phân bố $\chi^2$.

---

## Module 2 — Tích hợp V4 & Hai Tối ưu Khóa Nút

### 2.1. Các thay đổi tích hợp trong `central_dispatcher.py`
- **Tùy chọn `--pose-source {tf,localizer}`:** Giữ nguyên luồng V3 (`tf`), đồng thời cho phép V4 đọc trực tiếp `/<ns>/pose` (`PoseWithCovarianceStamped`, QoS `RELIABLE + VOLATILE`, `depth=10` khớp với `localizer_node.py`).
- **Stale Pose Watchdog:** Nếu mất `/<ns>/pose` quá `0.6 s`, lập tức phát `cmd_vel = 0`; lúc khởi động nếu sau `15 s` vẫn còn robot chưa có pose sẽ hủy phiên chạy an toàn.
- **Khắc phục 2 điểm nghẽn phát hiện từ Day 06:**
  1. **`--deadlock-timeout 15.0`:** Nâng ngưỡng chờ trước khi Step-Aside từ `2.5 s` lên `15.0 s` trên lưới 1 chiều, loại bỏ hiện tượng vòng né giả tại trạm dùng chung `P3`.
  2. **`--early-release 0.70`:** Nhả khóa ô cũ sớm khi robot đang ở pha `DRIVE` đã rời tâm ô cũ `≥ 0.70 m` (lớn hơn `2×` đường kính thân xe `0.34 m`), rút thời gian chờ khởi động của `/robot2` từ `11.5–18.1 s` xuống còn `5.0–7.0 s`.
- **Sửa lỗi biên `abort HOME`:** Reset `returning_home = False` nếu cạnh về nhà bị timeout để robot không thực hiện `ALIGN_HOME` giữa đường.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 2)
- **ROS 2 QoS Compatibility Matrix:** [ROS 2 Jazzy Quality of Service](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html) — lý do subscriber `TRANSIENT_LOCAL` không thể kết nối với publisher `VOLATILE`.
- **Watchdog & Fail-Safe Design in Mobile Robotics:** Nguyên tắc thiết kế bộ giám sát độ tươi tín hiệu cảm biến (*liveness / staleness timeout*) ở vòng điều khiển kín.

---

## Module 3 — Đánh giá Thực nghiệm Đối sánh V1–V4 & Phân tích Hiện tượng Biên

### 3.1. Bảng tổng hợp kết quả thực nghiệm (V1 → V4)

| Phiên bản | Định vị & Bản đồ | Quy mô | Tỷ lệ đạt | `CTE` TB (`mean ± std`) | `T3 / T6` (độ lặp lại) | `T2` `wait` |
|---|---|---:|---:|---:|---|---:|
| **V1 (Day 05)** | AMCL mặc định + MPPI (`3×4` 2 chiều) | `n = 1` (6 task) | `6/6` | `13.90 cm` | — | — |
| **V2 (Day 05)** | AMCL mặc định + Direct (`3×4` 2 chiều) | `n = 2` (12 task) | `12/12` | `4.50 cm` | — | — |
| **V3 (Day 06)** | `amcl_kltn.yaml` + Direct 1 chiều (`kltn_arena_boxes`) | `n = 4` (24 task) | **`24/24`** | **`2.13 ± 0.11 cm`** | `105–200 s` *(2 đỉnh)* | `13.7 s` |
| **V4 (Day 07)** | `tb4_localizer` + Direct 1 chiều (`kltn_arena_boxes`) | `n = 2` (12 task) | **`12/12`** | `2.98 ± 0.15 cm` | **`127 s / 109.7 s`** *(ổn định ±1 s)* | **`5.0–7.0 s`** |
| **V4 (Day 07)** | `tb4_localizer` + Direct 1 chiều (`kltn_arena_v4`) | `n = 1` (6 task) | `5/6` | `10.88 cm` | `173 s / 153 s` | `9.0 s` |

### 3.2. Ba phát hiện thực nghiệm quan trọng về hành vi của `tb4_localizer`
1. **Hiệu quả rõ rệt của `--deadlock-timeout 15.0` và `--early-release 0.70`:** Trên `kltn_arena_boxes` (`n = 2`), thời gian hoàn thành cả 6 tác vụ giữa Run 1 và Run 2 trùng khớp trong vòng `~1 s` (`T4: 138.5 vs 137.8 s`, `T6: 109.9 vs 109.4 s`, `T3: 127.1 vs 126.8 s`), loại bỏ hoàn toàn phân bố 2 đỉnh ở `T3/T6`.
2. **Cơ chế kẹt *local minimum* khi bản đồ có góc lệch hiện trạng (`kltn_arena_boxes`):** Khi `/robot2` đi vào góc `(3, 0)`, `on-wall` tụt xuống `51–66%` (`eps = 6.3–7.9 cm`), nhưng $c = 1 - 0.079/0.5 = 0.84 \gg c_{\min} = 0.30$ nên `AnchorEKF` vẫn nạp toàn bộ fix lệch (`gated = 0, skipped = 0`). Ngược lại, khi thử siết quá chặt `sigma_xy = 0.04, sigma_th = 1.0, c_min = 0.85` trên `kltn_arena_v4`, $\mathrm{NIS}$ vượt trần `11.34` gây `gated = 31–52` và `skipped > 100` → kích hoạt `global search (lost)` liên tục.
3. **Nhạy cảm với vùng tầm xa & độ đồng bộ khi di chuyển trên `kltn_arena_v4`:** Dù kiểm chứng hình học cho thấy `kltn_arena_v4` khớp `kltn_arena_boxes` tới `1 cm` (`Box1→Box2 = 1.85 m` vs `1.84 m`), khi tiến lên nửa trên (`v > 2.5 m`) nơi tầm nhìn chiếu sâu vào vùng kính/sofa `6–12 m`, `on-wall` tụt mạnh ngay cả trên `/robot3` (`97% → 60%`). Trong điều kiện phòng thí nghiệm hiện tại, **V3 (`amcl_kltn.yaml` kết hợp 2 tối ưu khóa nút `--deadlock-timeout 15.0` và `--early-release 0.70`)** đang cho độ chính xác bám làn và độ bền vững cao nhất (`CTE = 2.13 cm`).

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 3)
- **Local Minima trong ICP vs. Global Multimodal Belief của Particle Filter:** So sánh lý do bộ lọc hạt (AMCL, biểu diễn đa đỉnh) chịu đựng tốt hơn khi một phần bản đồ thay đổi so với bộ lọc đơn đỉnh Gaussian (EKF + ICP).
- **Ablation Study trong Thực nghiệm Robotics:** Phương pháp tách biến từng tầng (tầng định vị vs. tầng khóa nút điều phối) để quy kết chính xác nguyên nhân cải thiện từng chỉ số.

---

## Module 4 — Thẩm định Kiến trúc HMI / FMS cho Dự án

- **Đánh giá phương án Rust + Native Zenoh CDR + Tauri v2:** Phù hợp cho hệ thống sản phẩm thương mại quy mô 100+ robot với đội ngũ kỹ sư chuyên trách, nhưng có rủi ro lớn về tương thích `WebKitGTK` trên Ubuntu 24.04, chi phí bảo trì bộ giải mã CDR (khi hạ tầng lab đang dùng `zenoh-bridge-ros2dds v1.9.0` chứ không phải `rmw_zenoh_cpp`), và rủi ro tạo thêm phiên kết nối song song lên RPi/Create 3.
- **Phương án thực dụng khuyến nghị cho giai đoạn KLTN (0% xung đột phần cứng lab):**
  - Chạy **Backend Python ROS 2 + FastAPI + WebSocket** đứng **sau `tb`** (trên CycloneDDS loopback `127.0.0.1` dùng `cyclonedds_multi.xml`), hoàn toàn không can thiệp RPi hay `tb_all.sh`.
  - **Frontend Web Canvas 2D / PixiJS** mở bằng Chromium `--app` mode: hiển thị bản đồ 2D 60 FPS, nút chuyển **SIM ↔ REAL**, nút **E-Stop có khóa trạng thái**, live log, thống kê CSV và tua lại Real-to-Sim. Công cụ debug cảm biến sâu dùng **RViz2 / Lichtblick + `foxglove_bridge`**.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 4)
- **Lichtblick (Foxglove Studio Open-Source Fork):** [lichtblick-suite/lichtblick](https://github.com/lichtblick-suite/lichtblick) và `ros-jazzy-foxglove-bridge`.
- **FastAPI WebSockets & Real-Time Telemetry Batching:** [FastAPI WebSockets Documentation](https://fastapi.tiangolo.com/advanced/websockets/) — kỹ thuật tách vòng render Canvas/WebGL khỏi chu kỳ cập nhật DOM.

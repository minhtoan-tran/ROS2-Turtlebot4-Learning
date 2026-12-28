# Day 06 — Chống Trôi Định Vị, Đồ Thị Có Hướng 1 Chiều & Phân Tích Dữ Liệu Thực Nghiệm (`n = 4`)

> **Ngày thực nghiệm:** 2026-12-28  
> **Nền tảng kiểm chứng:** ROS 2 Jazzy, CycloneDDS (`cyclonedds_multi.xml`), Zenoh (`tb robot1 robot2 robot3`), 3 robot TurtleBot 4 Standard (`/robot1`, `/robot2`, `/robot3`) trên bản đồ `kltn_arena_boxes.yaml` và lưới `grid_kltn_boxes_4x4.yaml`.

---

## Prompt mẫu hỗ trợ tự học & đào sâu kiến thức

```text
Phân tích tài liệu kỹ thuật Day 06 dưới đây lần lượt theo từng Module (Module 1 đến Module 4) và dừng lại sau mỗi Module để trao đổi:
1. Giải thích cơ chế nền tảng (toán học, kiến trúc hệ thống, tham số kỹ thuật), chỉ rõ các giả định, đánh đổi thiết kế (trade-off) và điều kiện biên gắn trực tiếp với dữ liệu thực nghiệm n=4 trong bài.
2. Tóm lược 2–3 luận điểm kỹ thuật cốt lõi của Module.
3. Đề xuất các nguồn tài liệu chính thức (ROS 2 Jazzy, Nav2, REP-105, slam_toolbox) hoặc bài báo khoa học gốc liên quan trực tiếp để đọc mở rộng sâu hơn về bản chất.
4. Đặt 1 câu hỏi kiểm tra hiểu bản chất (trọng tâm vào cơ chế hoặc tình huống biên) trước khi chuyển sang Module kế tiếp.
Sau khi hoàn thành cả 4 Module, tổng hợp mối liên hệ kiến trúc giữa các tầng hệ thống và các hướng cải tiến khả thi.
```

---

## Tóm tắt bối cảnh & Phạm vi thực nghiệm

Ở Day 05, hệ thống điều phối trung tâm được triển khai chủ động trên **lưới 2 chiều (đồ thị vô hướng `3×4`)** để đối chứng trực tiếp Nav2 MPPI và bộ điều khiển trực tiếp (`--direct`). Kết quả cho thấy chế độ `--direct` giảm đáng kể sai số bám làn (`CTE`) và tải RAM, song vẫn ghi nhận hai đặc điểm cần tiếp tục nghiên cứu: (1) hiện tượng trôi vị trí khi robot xoay nhiều trên sàn gạch bóng trống, và (2) chi phí thời gian phát sinh từ các bước tránh xung đột đối đầu trên đồ thị 2 chiều.

Day 06 triển khai **phiên bản V3** theo hướng đánh đổi thiết kế khác: bổ sung **bộ 4 biện pháp giảm trôi phía laptop**, chuyển sang **đồ thị có hướng 1 chiều (`4×4`)** kết hợp quy trình kho phân loại **Single-Load** (dừng thao tác `2.0 s` kèm tín hiệu âm thanh trên Create 3), và thực hiện **`n = 4` lượt chạy lặp lại liên tiếp** (tổng `24` tác vụ, `258.80 m` không hiệu chỉnh lại vị trí robot giữa các lượt).

Trong phạm vi điều kiện thử nghiệm (`n = 4`, 3 robot), hệ thống đạt tỷ lệ hoàn thành `24/24` tác vụ với sai số bám tâm làn trung bình **`CTE = 2.13 ± 0.11 cm`** (min `0.80 cm`, max `4.20 cm`), không ghi nhận xu hướng tăng sai số tích lũy qua 4 lượt (`2.18 → 2.22 → 1.97 → 2.15 cm`). Đồng thời, tập dữ liệu lặp lại giúp phát hiện hai yếu tố ảnh hưởng đáng kể tới thời gian thực thi: độ trễ khởi động của `/robot2` dưới khóa nút Node-to-Node và hiện tượng kích hoạt tránh bế tắc giả (*False-Positive Deadlock Breaker*) tại trạm dùng chung `P3`.

---

## Module 1 — Định vị xác suất, Tính quan sát hình học & Giảm trượt bánh xe

### 1.1. Hai nguồn gốc vật lý – toán học của độ trôi trên sàn gạch bóng
1. **Nhiễu mô hình chuyển động do trượt vi mô (*Wheel Micro-Slip*):**
   - Khi lệnh vận tốc `/cmd_vel` thay đổi dạng bước nhảy (`0 → 0.22 m/s` hoặc `0 → 0.60 rad/s`), mô-men xoắn tức thời vượt ngưỡng ma sát nghỉ giữa bánh xe và sàn gạch bóng, gây trượt vi mô. Encoder vẫn đếm số vòng quay bánh xe, dẫn tới sai số tích lũy trong phép tích phân odometry (`/odom`).
   - **Biện pháp áp dụng — Hồ sơ vận tốc hình thang (*Trapezoidal Velocity Profile*):** Trong [`scripts/central_dispatcher.py`](../scripts/central_dispatcher.py), giới hạn gia tốc tuyến tính (`max_accel_v = 0.25 m/s²`), gia tốc góc (`max_accel_w = 0.60 rad/s²`) và tốc độ xoay cực đại (`max_w = 0.35 rad/s`) giúp giảm xung mô-men tại các thời điểm khởi động, dừng và xoay 90°.
2. **Suy biến hình học hành lang (*Geometric Degeneracy / Low Observability*):**
   - Trong không gian chỉ có hai bức tường song song dài, dữ liệu LiDAR 2D ràng buộc tốt vị trí theo phương vuông góc tường nhưng cung cấp ít thông tin theo phương dọc tường, khiến hàm khả năng (*likelihood field*) bị phẳng theo trục dọc.
   - **Biện pháp áp dụng — Mốc hình học bất đối xứng & Tinh chỉnh AMCL:**
     - Đặt **2 thùng carton so le** (chiều cao `≥ 25 cm`, cắt qua mặt phẳng quét RPLIDAR ở `z = 19.3 cm`) đóng vai trò vừa là mô hình đảo Chute, vừa tạo các cạnh vuông góc ở cự ly gần (`1–2 m`) để khôi phục tính quan sát theo cả hai trục `X, Y` và phá đối xứng 180°.
     - Cấu hình [`config/amcl_kltn.yaml`](../config/amcl_kltn.yaml) tăng số tia mẫu `max_beams: 60 → 180`, giảm ngưỡng cập nhật `update_min_d: 0.25 → 0.10 m` và `update_min_a: 0.20 → 0.08 rad`, tăng `max_particles: 2500`.
     - **Quan sát thực nghiệm ở bước khởi tạo (`init_pose.py --auto-spin`):** Cả 3 robot hội tụ trong khoảng `5.3–8.0 s` với `std_xy ≈ 0.09–0.11 m` và `std_yaw ≈ 5.5–6.1°` (giảm đáng kể thời gian và độ phân tán so với cấu hình mặc định ở Day 05).

### 1.2. So sánh nguyên lý: AMCL (Particle Filter) và `slam_toolbox` Localization (Scan-Matching)
- **AMCL:** Ước lượng phân bố hậu nghiệm của tư thế robot bằng tập hạt (*Monte Carlo Localization* kết hợp *KLD-Sampling*). Ưu điểm là hỗ trợ tốt bài toán khởi tạo có độ bất định ban đầu lớn (`--auto-spin`) với chi phí tính toán thấp; nhược điểm là độ chính xác chịu ảnh hưởng bởi độ phân giải lưới `0.05 m` và tập tia mẫu `max_beams`.
- **`slam_toolbox` chế độ `localization` ([`scripts/slam_localize.launch.py`](../scripts/slam_localize.launch.py)):** Thực hiện so khớp trực tiếp toàn bộ tia quét (~550 tia) với đồ thị pose (`.posegraph`) thông qua tối ưu hóa phi tuyến (Karto / Ceres). Phương pháp này đã được cấu hình sẵn để thực hiện đối chứng A/B với AMCL trong các buổi thực nghiệm tiếp theo.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 1)
- **Monte Carlo Localization & KLD-Sampling:** Chương 8, [Probabilistic Robotics (S. Thrun, W. Burgard, D. Fox)](http://www.probabilistic-robotics.org/) và tài liệu [Nav2 AMCL](https://docs.nav2.org/configuration/packages/configuring-amcl.html) — nguyên lý điều chỉnh động số lượng hạt theo sai khác Kullback–Leibler và mô hình *Likelihood Field* (`z_hit`, `z_rand`, `sigma_hit`).
- **Pose-Graph Localization (`slam_toolbox`):** Mã nguồn & tài liệu [SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) — so khớp trực tiếp tia quét (Karto / Ceres) trên đồ thị pose.
- **Geometric Degeneracy in Lidar Localization:** *On Degeneracy of Optimization-based State Estimation Problems* (J. Zhang, M. Kaess, S. Singh, ICRA 2016) — đánh giá tính quan sát qua trị riêng ma trận thông tin.
- **Trapezoidal và S-Curve Motion Profiles:** Lý thuyết giới hạn gia tốc (*acceleration*) và độ giật (*jerk*) nhằm hạn chế trượt bánh trên robot vi sai.

---

## Module 2 — Hệ quy chiếu TF2, Phép ghép Tư thế 20 Hz & Kiến trúc Điều khiển Trực tiếp (`--direct`)

### 2.1. Phép ghép tư thế trên nhóm biến đổi cứng $SE(2)$
- Tin nhắn `/<ns>/amcl_pose` chỉ xuất bản khi robot di chuyển vượt ngưỡng `update_min_d / update_min_a` (tần số thấp, khoảng `1–3 Hz`), không phù hợp để đóng vòng điều khiển trực tiếp.
- Theo chuẩn cây TF2 trong ROS 2, bộ điều khiển tổng hợp tư thế ở tần số `20 Hz` bằng phép nhân hai biến đổi cứng 2D:
  $$T_{\text{map}\to\text{base}}(t) = T_{\text{map}\to\text{odom}}(t_{\text{AMCL}}) \cdot T_{\text{odom}\to\text{base}}(t_{\text{odom}})$$
  trong đó $T_{\text{map}\to\text{odom}}$ (từ `/<ns>/tf`) cung cấp hiệu chỉnh trôi dài hạn từ AMCL, còn $T_{\text{odom}\to\text{base}}$ (từ `/<ns>/odom`) cung cấp tín hiệu nội suy mượt ở tần số cao.

### 2.2. Biến đổi hệ tọa độ lưới khớp hình học tường thực
- Do dịch vụ `/robot3/reset_pose` không được `create3_repub` chuyển tiếp, bản đồ SLAM `kltn_arena_boxes` có góc nghiêng tường là `+17.72°` (`wall_forward_yaw_rad = +1.8801 rad`).
- Toàn bộ tọa độ lưới `4×4` trong [`config/grid_kltn_boxes_4x4.yaml`](../config/grid_kltn_boxes_4x4.yaml) được xây dựng trong hệ trục gắn tường `(u, v)` rồi xoay sang hệ tọa độ bản đồ `(x, y)`. Cách tiếp cận này giúp các cạnh lưới song song với tường và mạch gạch `60×60 cm`, đồng thời duy trì khoảng hở tối thiểu tới hai thùng carton là `0.44 m`.

### 2.3. Đánh đổi kiến trúc: Nav2 MPPI so với Direct Grid Controller (`--direct`)
- **Nav2 MPPI:** Phù hợp với môi trường phi cấu trúc có vật cản bất ngờ cần né tránh theo quỹ đạo cong; tuy nhiên yêu cầu tài nguyên lớn (`~500–600 MB RAM/robot`), nhạy cảm với vết ma vật cản trên `local_costmap` và có xu hướng cắt góc tại các khúc cua 90° (`CTE` đo ở Day 05 đạt `25.8–26.2 cm`).
- **Direct Grid Controller (`--direct`):** Chỉ giữ lại tầng Localization trên laptop và thay thế tầng Navigation bằng bộ điều khiển hai pha (**Xoay tại chỗ → Đi thẳng bám tâm cạnh**) kết hợp dừng khẩn cấp bằng LiDAR phía trước. Phương án này giảm đáng kể RAM tiêu thụ (tạo dư địa mở rộng lên 5 robot) và giảm sai số bám làn, với đánh đổi là không tự vẽ đường cong vòng tránh vật cản động mà chỉ dừng chờ cho đến khi đường thoáng.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 2)
- **Chuẩn hệ tọa độ Robot di động:** [REP-105 — Coordinate Frames for Mobile Platforms](https://www.ros.org/reps/rep-0105.html) và [ROS 2 Jazzy TF2 Tutorials](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html) — quy định tính liên tục của `odom` và tính toàn cục của `map`.
- **Nhóm Lie $SE(2)$ trong Robotics:** Biểu diễn phép tịnh tiến và xoay 2D bằng ma trận đồng nhất `3×3` để hiểu bản chất phép ghép `map → odom → base_link`.
- **Path Tracking Controllers:** So sánh điều khiển dừng–xoay–đi thẳng với [Nav2 Regulated Pure Pursuit](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) và Stanley Controller cho xe vi sai.

---

## Module 3 — Đồ thị Có hướng 1 Chiều, Cơ chế Khóa Tài nguyên & Phân tích Bế tắc

### 3.1. Đánh đổi giữa đồ thị vô hướng 2 chiều (Day 05) và đồ thị có hướng 1 chiều (Day 06)
- **Đồ thị 2 chiều (`3×4`, Day 05):** Cho quãng đường ngắn nhất nhỏ hơn (`20.4 m` cho 6 tác vụ), nhưng có thể phát sinh xung đột đối đầu trên cùng cạnh (*Edge/Swap Conflict*), đòi hỏi tầng điều phối phải xử lý tránh né giữa các xe.
- **Đồ thị có hướng 1 chiều (`4×4`, Day 06 — cờ `--directed`):**
  - Quy tắc chiều luân phiên: cột chẵn đi lên (`+r`), cột lẻ đi xuống (`-r`); hàng chẵn đi trái (`-c`), hàng lẻ đi phải (`+c`).
  - Đồ thị thỏa mãn tính **liên thông mạnh (*strongly connected*)**: tồn tại đường đi hợp lệ giữa mọi cặp nút mà không có hai robot di chuyển ngược chiều trên cùng một cạnh.
  - **Đánh đổi quan sát được:** Quãng đường trung bình tăng lên (`64.70 m` cho 6 tác vụ Single-Load trên sân `4×4` rộng hơn) do robot phải đi theo chu trình một chiều, đổi lại loại trừ xung đột đối đầu trực diện ở tầng quy hoạch.

### 3.2. Phân tích hai hiện tượng độ trễ rút ra từ dữ liệu thực nghiệm

#### (A) Độ trễ khởi động của `/robot2` (`11.5–18.1 s`) dưới khóa nút Node-to-Node
- Tại `t = 0`, `/robot1` ở `(0,0)` và `/robot3` ở `(2,0)` nằm trên cột chẵn (hướng đi lên) có ô kế tiếp trống nên xuất phát ngay.
- `/robot2` ở `(1,0)` nằm trên cột lẻ (hướng đi xuống ra biên) và hàng chẵn (hướng đi sang trái), nên lối ra hợp lệ duy nhất là tiến vào `(0,0)` — nút đang bị `/robot1` giữ khóa.
- Vì cơ chế khóa hiện tại chỉ giải phóng `(0,0)` sau khi `/robot1` đi hết cạnh `1.95 m` tới `(0,1)`, `/robot2` phải chờ `11.5–18.1 s`.
- **Hướng cải tiến (*Early Lock Release*):** Giải phóng khóa ô xuất phát khi robot phía trước đã rời tâm ô vượt ngưỡng an toàn (ví dụ `> 0.70 m`, lớn hơn `2×` đường kính thân xe `0.34 m`).

#### (B) Hiện tượng phân bố 2 đỉnh (Bimodal) ở cặp `(T3, T6)` — *False-Positive Deadlock Breaker*
Tổng hợp cặp tác vụ cùng sử dụng trạm lấy hàng `P3 (3,1)` qua 4 lượt:
- **Run 1 & Run 3:** `/robot3` vào `P3` trước (`T3 = 105.3 / 107.8 s`, `wait = 0.0 s`); `/robot2` đến sau chờ chạm ngưỡng `2.5 s` (`wait = 2.5 s`, tương ứng 1 lần kích hoạt Step-Aside) và hoàn thành trong `156.8 / 153.9 s`.
- **Run 2 & Run 4:** `/robot2` vào `P3` trước (`T6 = 107.3 / 108.8 s`, `wait = 0.0 s`); `/robot3` đến sau chờ `5.0–5.1 s` (tương ứng 2 lần chạm ngưỡng `2.5 s`) và hoàn thành trong `200.2 / 199.0 s`.
- **Giải thích cơ chế:** Xe vào `P3` trước cần `2.0 s` dừng thao tác cộng `~3–5 s` di chuyển rời nút (`~5–7 s`). Khi ngưỡng `Deadlock Breaker` đặt ở `2.5 s`, trạng thái **chờ tắc nghẽn hợp lệ (*Blocking / Congestion*)** bị nhận diện nhầm thành bế tắc (*False-Positive Deadlock*), buộc xe đến sau bước tránh sang ô lân cận. Trên đồ thị 1 chiều, mỗi bước lệch tuyến làm xe phải đi trọn một chu trình vòng lớn (tăng thêm khoảng `45–48 s`/lần).
- **Hướng cải tiến:** Nâng ngưỡng timeout trên đồ thị 1 chiều lên cao hơn tổng thời gian thao tác và rời nút (`> 12–15 s`), hoặc thay thế cơ chế timeout đơn giản bằng kiểm tra chu trình thực trên **đồ thị chờ (*Wait-For Graph — WFG*)**.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 3)
- **Multi-Agent Path Finding (MAPF):** *Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks* (R. Stern et al., SoCS 2019, [arXiv:1906.08291](https://arxiv.org/abs/1906.08291)) — phân loại *Vertex Conflict*, *Edge Conflict*, *Swapping Conflict* và *Following Conflict*.
- **Conflict-Based Search (CBS):** *Conflict-Based Search for Optimal Multi-Agent Pathfinding* (G. Sharon et al., Artificial Intelligence 2015) — hoạch định quỹ đạo trong không gian–thời gian `(x, y, t)`.
- **4 Điều kiện Coffman & Wait-For Graph (WFG):** Phát hiện bế tắc bằng thuật toán tìm chu trình có hướng (*Cycle Detection*, DFS) và phân biệt rõ *Blocking*, *Deadlock*, *Livelock*.

---

## Module 4 — Thống kê Thực nghiệm (`n = 4`) & Bất định Chuyển động – Truyền thông

### 4.1. Tổng hợp số liệu qua 4 lượt chạy liên tiếp (`24/24` tác vụ, `258.80 m`)

| Lượt chạy | Tỷ lệ đạt | `CTE` trung bình | `CTE` min / max | Tổng `wait` | `Scan lat max` |
|---|---:|---:|---:|---:|---:|
| Run 1 (`17:30`) | `6/6` | `2.18 cm` | `1.50 / 3.30 cm` | `20.6 s` | `670.6 ms` |
| Run 2 (`17:44`) | `6/6` | `2.22 cm` | `0.90 / 4.00 cm` | `17.6 s` | `660.7 ms` |
| Run 3 (`17:56`) | `6/6` | `1.97 cm` | `0.80 / 3.10 cm` | `14.0 s` | `776.9 ms` |
| Run 4 (`18:04`) | `6/6` | `2.15 cm` | `1.20 / 4.20 cm` | `17.6 s` | `689.4 ms` |
| **Tổng hợp (`n=4`)** | **`24/24`** | **`2.13 ± 0.11 cm`** | **`0.80 / 4.20 cm`** | **`17.5 ± 2.7 s`** | **`652.5 ± 37.3 ms`** |

- **Phân bố theo robot (`8` tác vụ / robot):** `/robot1` (`1.60 ± 0.59 cm`), `/robot2` (`1.75 ± 0.41 cm`), `/robot3` (`3.04 ± 0.76 cm`).
- **So sánh với các cấu hình trước (trong điều kiện thí nghiệm tương ứng):** `CTE` trung bình giảm từ `13.90 cm` (Day 05 MPPI, `n = 1`) và `4.50 cm` (Day 05 Direct 2 chiều, `n = 2`) xuống còn `2.13 ± 0.11 cm` (Day 06 V3, `n = 4`).

### 4.2. Phân tách sai số mô hình và bất định ngẫu nhiên
1. **Sai số mô hình có hệ thống (*Systematic Model Bias*):** Ước lượng đơn giản `t_est = d / 0.22` chưa bao gồm thời gian dừng thao tác (`4.0 s`/đơn) và thời gian xoay tại các góc cua 90° dưới giới hạn `max_w = 0.35 rad/s` + ramp. Chẳng hạn tác vụ `T4` luôn ổn định ở `133.4 ± 0.7 s` so với `t_est = 62.7 s` — đây là độ lệch có tính quy luật và có thể hiệu chỉnh bằng mô hình tuyến tính theo số góc cua $N_{\text{turn}}$.
2. **Bất định ngẫu nhiên (*Stochastic Uncertainty*):**
   - **Truyền thông:** Trong điều kiện mạng phòng thí nghiệm dùng chung (có robot khác hoạt động song song), độ trễ đỉnh của `/scan` đạt `652.5 ± 37.3 ms` (cực đại `776.9 ms`).
   - **Tương tác đa xe:** Chênh lệch nhỏ ở thời điểm tiếp cận giao lộ `P3` làm đảo ngược thứ tự chiếm trạm và dẫn tới phân bố hai đỉnh ở thời gian hoàn thành (`107 s` so với `155 s` / `200 s`).
3. **Giới hạn của tập dữ liệu hiện tại:** Quy mô mẫu `n = 4` đã cho phép ước lượng độ lệch chuẩn lặp lại của `CTE` và phát hiện quy luật bimodal của `(T3, T6)`, nhưng vẫn chưa bao gồm lượt đối chứng bằng `slam_toolbox localization` và mới thử nghiệm trên 3/5 robot.

### Gợi ý tìm hiểu sâu thêm & Tài liệu tham khảo (Module 4)
- **Phân tích sai số thực nghiệm (Systematic vs. Random Error):** Hiệu chỉnh mô hình thời gian di chuyển $t_{\text{model}} = d / v_{\text{eff}} + N_{\text{turn}} \cdot t_{90^\circ} + t_{\text{service}}$ trước khi mô hình hóa phần dư thành biến ngẫu nhiên.
- **Phân phối phi chuẩn trong hệ thống hàng đợi đa robot:** Tại sao thời gian hoàn thành tác vụ trong kho tự động thường có dạng lệch phải (*right-skewed*) hoặc đa đỉnh (*multimodal*) thay vì phân phối chuẩn Gaussian.
- **QoS & Độ trễ truyền thông trong ROS 2:** Tài liệu [ROS 2 Jazzy Quality of Service](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html) và [Eclipse Zenoh ROS 2 DDS Plugin](https://github.com/eclipse-zenoh/zenoh-plugin-ros2dds) — tác động của độ trễ cảm biến `~0.65 s` tới biên độ ổn định khi mở rộng lên 5 robot.

---

## Script đóng gói thực nghiệm
- [`scripts/run_v3_init.sh`](../scripts/run_v3_init.sh): Khởi tạo `/initialpose` và `--auto-spin` cho 3 robot trên `kltn_arena_boxes`.
- [`scripts/run_v3_fleet.sh`](../scripts/run_v3_fleet.sh): Chạy `central_dispatcher.py --direct --directed` với `grid_kltn_boxes_4x4.yaml` (`--service-time 2.0 --max-w 0.35`).
- [`scripts/stats_v3.sh`](../scripts/stats_v3.sh): Thống kê nhanh chỉ số từ file log CSV mới nhất hoặc toàn bộ lượt trong ngày (`--all-today`).

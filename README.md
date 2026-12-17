# ROS2-Learning

Kho lưu trữ quá trình học tập, ghi chú và thực hành **ROS 2** & **TurtleBot 4** trên Ubuntu (đồng bộ qua GitHub để theo dõi và cập nhật từ cả Ubuntu và Windows).

## Cấu trúc thư mục
- `docs/` — Ghi chú học tập & checklist dạng `.txt` (ROS 2 cơ bản, TurtleBot 4, Nav2, Gazebo, cấu hình DDS/multi-robot...).
- `review/` — Bộ tài liệu ôn tập & câu hỏi kiểm tra bản chất theo ngày dạng `.md` (`dayXX_review.md`, dùng để tải lên Gemini Web ôn tập).
- `ros2_ws/src/` — Mã nguồn các ROS 2 package học tập & thử nghiệm (`build/`, `install/`, `log/` được bỏ qua trong `.gitignore`).
- `scripts/` — Các script tiện ích (thiết lập biến môi trường, DDS, launch helper...).

## Nhật ký tiến độ
- **2026-12-17:** Khởi tạo cấu trúc workspace `ROS2-Learning` trên Ubuntu và kết nối GitHub.
- **2026-12-18 (Day 01):** Cài đặt đủ bộ TurtleBot 4 (ROS 2 Jazzy) + Gazebo Harmonic; thực hành `/battery_state`, Action `/undock`, `teleop_twist_keyboard` (`TwistStamped`), RViz2, SLAM Toolbox & chẩn đoán thực tế (timeout `map_saver_cli`, `gpu_lidar` trên Intel Mesa); hoàn thiện `docs/day01_lab_checklist.txt` và `review/day01_review.md`.

# Autonomous-Robot — Robocon 2027 Official Field Migration Checkpoint

- **Cập nhật lúc**: 2026-12-15 09:56 (+07:00) (Progress Backup)
- **Workspace**: `/home/long/orca/workspaces/Autonomous-Robot/robot-development`
- **Branch**: `robot-development`
- **Remote GitHub**: `https://github.com/duclong2410/Autonomous-Robot.git`
- **Orca Run**: `run_a8a32cc88ae3` (Case C: tạm dừng Codex, Antigravity + Claude Opus 5.5 High Check-in #1..#7)
- **Môi trường**: Ubuntu 26.04 LTS, ROS 2 Lyrical Luth (`unset RMW_IMPLEMENTATION` / FastDDS), Gazebo Jetty, NVIDIA RTX 4060

---

## 1. Tiến độ đã hoàn thành & kiểm chứng

### M1 — Official Arena Migration & Sensor/Limit Compliance
- Sân chính thức từ `robocon2027_competition_ws`: [robocon2027_arena.sdf](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/sim/worlds/robocon2027_arena.sdf), [model.sdf](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/sim/models/robocon2027_field/model.sdf), `Robocon2027.stl` (`max_step_size=0.01`, không sửa đổi).
- Không dùng Ground Truth (`/pose/info`, `robocon_sim_sensors`) trong điều khiển; chiều cao chủ động `<= 1.20 m`; Claude Opus 5.5 High Check-in #3 đã kết luận M1 PASS tĩnh.
- Khởi động đồng bộ trong [run_match.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/run_match.py): launch Gazebo ở trạng thái paused rồi gọi đồng bộ `/world/robocon2027/control` (`pause: false`) sau khi đủ node.

### Build & Kiểm thử tự động (sau lần sửa gần nhất)
- `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`: **PASS** (7 packages).
- `colcon test`: **43/43 PASS** (`0 errors, 0 failures, 0 skipped`).
- `pytest tests/`: **4/4 PASS**.

### M2 — 85-Point Tower Baseline (Earth1 + Earth2 + Sky)
- Đã đạt các trận mô phỏng GUI (`DISPLAY=:0`, `180s` @ `RTF 1.0x`) **85 điểm sạch** (`transfer_deliveries=3`, `l1_blocks_placed=3`, `sky_blocks_on_top=1`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`):
  - `m2_red_official_79`, `m2_red_official_82`, `m2_red_official_87` (85 pts sạch).
- Các cải tiến chính đã triển khai sau các vòng Opus Check-in #3..#7:
  - [robot_controller.hpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_control/include/robocon_control/robot_controller.hpp): `BrEarthJawStroke()=0.092`, `BrSkyJawStroke()=0.125`.
  - [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp): dừng mặt phẳng trên bàn Transfer (`y <= -0.985`), giữ `place_ext >= 0.18 m` tránh vướng cản trước, chỉnh `LOWER` (`slow_thresh=0.14`, `floor_cmd=0.015`, `lag_contact > 0.022`, `timeout=3.4s`) hết rơi/nảy và hết trôi ngược dốc. `TR` giao `3/3` ổn định liên tục.
  - [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp): vòng kín Transfer pick (`MeasureFrontFace` LiDAR + `VisionFrontRel` Sky + bù độ trôi SLAM `delta`, gating `need_sweep` theo `pick_ey_rel_`, chống lặp `pick_guard`), lọc vật tĩnh `robot_in_transfer` + timeout `8s` + gắp cụm dính, nâng cần trước `EXTEND` tầng 2 (`lift >= 0.62`), đo tầm đặt động `active_place_ext_` theo `earth1`/`earth2`, nhả áp lực `lj + 0.012` và nâng chậm đầu tầng 3 chống nghiêng tháp.
  - [vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp): `RejectDeckAndCurbPixels` (`0.060`) + unit test `test_robocon_vision`.
  - [judge_engine.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_judge/src/judge_engine.cpp): sửa quy kết đội trong `Rule 6.6.1`.

---

## 2. Vấn đề còn lại trước khi chốt M2 `3/3 Red + 3/3 Blue`
- Kết quả cặp vừa chạy (`Red 89`: 45 pts, `fr=1`; `Blue 32`: 15 pts, `fail=1`) chỉ ra **2 điểm cần sửa ngay** trong `br_node.cpp`:
  1. `MeasureFrontFace` dùng `width > 0.42` (hẹp hơn đường chéo khối Earth `0.495 m` khi xoay góc) và `exp_y_rel` lấy từ SLAM cũ, khiến `fresh` hết hạn (`fresh=0, n=0` trên retry) -> bỏ lỡ `redock` và đo tầm `ext`. Cần nới `width <= 0.52`, dùng `pick_live_xy_` làm tâm cửa sổ Y khi đã có dữ liệu sống và nới ngưỡng lệch lên `0.40 m`.
  2. Tỉ lệ `Sky` giữ hướng đúng qua `-90° wrist_roll` ở `BrSkyJawStroke = 0.125` cần xác minh lại trên cả `Red` và `Blue`.

---

## 3. Lộ trình tiếp theo
1. Sửa dứt điểm `MeasureFrontFace` / `live_dock` trong [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp) và chạy lại ma trận chứng nhận đóng băng **3/3 Red + 3/3 Blue** (`85 điểm sạch`), sau đó xin **Claude Opus 5.5 High** xác nhận **M1+M2 `PASS`**.
2. Triển khai **M3 (`Path C` — tối ưu vô địch)**: `Sky-first` + `BR` cất tạm `Sky` cạnh `L1_RED_S`/`L1_BLU_S` (`(TeamX(-2.72), -1.95)`) + ăn thêm khối/tháp trên `L1_RED_N`/`L1_BLU_N` (110–125+ điểm).
3. Triển khai **M5**: đấu đối kháng 4 robot (`Red vs Blue`), hoàn thiện cấu hình/script kết nối Server–Client từ xa, cập nhật `README.md`, hủy cron `task-4658` và nhận **Final Independent Review `PASS`** từ Claude Opus 5.5 High.

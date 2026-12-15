# Autonomous-Robot — Robocon 2027 Official Field Migration Checkpoint

- **Cập nhật lúc**: 2026-12-15 10:22 (+07:00) (Verified Red 92 & Blue 35 = 85 pts clean)
- **Workspace**: `/home/long/orca/workspaces/Autonomous-Robot/robot-development`
- **Branch**: `robot-development`
- **Remote GitHub**: `https://github.com/duclong2410/Autonomous-Robot.git`
- **Orca Run**: `run_a8a32cc88ae3` (Case C: tạm dừng Codex, Antigravity + Claude Opus 5.5 High Check-in #1..#9)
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
- Đã ổn định và xác minh **85 điểm sạch trên cả hai màu áo Red và Blue** ở mô phỏng GUI (`DISPLAY=:0`, `180s` @ `RTF 1.0x`, `transfer_deliveries=3`, `l1_blocks_placed=3`, `sky_blocks_on_top=1`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`):
  - `m2_red_official_92` (`Red`: **85 pts sạch**, `[TR place] stop_y=-0.989`, `[BR live_dock] fresh=1` cả 3 khối, `[BR lower_stop] layer=2 reason=target lj=0.689 wrist=-1.581`).
  - `m2_blue_official_35` (`Blue`: **85 pts sạch**, `[TR place] stop_y=-0.988`, `[BR live_dock] fresh=1` cả 3 khối, `[BR place_ext] layer=2 d_center=0.669 ext=0.409 wrist=-1.518`, `[BR lower_stop] layer=2 reason=target lj=0.690 wrist=-1.557`).
- Các sửa lỗi then chốt vừa hoàn tất từ Opus Check-in #8 & #9 ([opus_m2_checkin8_review.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/plans/opus_m2_checkin8_review.md), [opus_m2_checkin9_review.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/plans/opus_m2_checkin9_review.md)):
  - [robot_controller.hpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_control/include/robocon_control/robot_controller.hpp): `BrEarthJawStroke()=0.092`, `BrSkyJawStroke()=0.134` (giữ chắc `Sky` `0.22 kg / I=0.01225` khi đóng chậm `0.12/s`).
  - [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp): dừng mượt trên Transfer (`0.12 m/s`, siết fallback `-1.005`), nhả `place_ext` hướng `-1.425` (`[0.15, 0.19]`) không còn thả lệch xuống mép `-1.54..-1.61`.
  - [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp): `MeasureFrontFace` cửa sổ Y `0.40` & lọc `width <= 0.40`, `|delta| <= 0.20`, thống nhất `half_off=0.175`, `need_sweep <= 0.048`, nâng chờ `pick_jaw_done_t_ + 0.10`, `yaw aim ±0.08 rad` theo sai lệch thực, dock tầng 2 ở `0.68 m` (`wrist_off=0.26`), giảm tốc 2 giai đoạn `wrist_roll` (`0.65 -> 0.25 rad/s`), và sửa `LOWER` tầng 2 (`down_rate=0.10`, `down_band=0.110`, `target=0.690`) tránh ép vỡ khối `earth2`/`Sky`.
  - [vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp): `RejectDeckAndCurbPixels` (`0.060`) + unit test `test_robocon_vision`.
  - [judge_engine.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_judge/src/judge_engine.cpp): sửa quy kết đội trong `Rule 6.6.1`.

---

## 2. Trạng thái hiện tại & Lộ trình tiếp theo
1. Đang tiến hành chạy ma trận chứng nhận đóng băng **3/3 Red + 3/3 Blue** (`Red 93..95` + `Blue 36..38`) trên đúng bản build sạch hiện tại, sau đó gửi bằng chứng cho **Claude Opus 5.5 High** xin nghiệm thu **M1+M2 `PASS`**.
2. Triển khai **M3 (`Path C` — tối ưu vô địch 110–125+ điểm)**: chỉ kích hoạt sau khi khóa M2 và rút chu kỳ Tháp 1 `<= 120 s` (kèm các điểm sửa `C1–C6` từ Opus #8 và cổng thời gian `t <= 176 - p95(cycle) - 10s`).
3. Triển khai **M5**: đấu đối kháng 4 robot (`Red vs Blue`), hoàn thiện cấu hình/script kết nối Server–Client từ xa, cập nhật `README.md`, hủy cron `task-4658` và nhận **Final Independent Review `PASS`** từ Claude Opus 5.5 High.

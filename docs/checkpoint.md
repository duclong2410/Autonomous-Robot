# Autonomous-Robot — Robocon 2027 Official Field Migration Checkpoint

- **Cập nhật lúc**: 2026-12-14 22:07 (+07:00)
- **Workspace**: `/home/long/orca/workspaces/Autonomous-Robot/robot-development`
- **Branch**: `robot-development`
- **Remote GitHub**: `https://github.com/duclong2410/Autonomous-Robot.git`
- **Orca Run / Astra High Dispatch**: `run_a8a32cc88ae3` / `ctx_6959d715f7d9` (`task_936f437888a3`, `codex/gpt-6.3-astra`, `high`)
- **Môi trường**: Ubuntu 26.04 LTS, ROS 2 Lyrical Luth (`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`), Gazebo Jetty, NVIDIA RTX 4060

---

## 1. Tiến độ đã hoàn thành & kiểm chứng

### Migration sân thi đấu chính thức của giảng viên (M1 Baseline)
- Đồng bộ nguyên bản tài nguyên sân từ `robocon2027_competition_ws` (`39a576da`): [robocon2027_arena.sdf](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/sim/worlds/robocon2027_arena.sdf), [model.sdf](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/sim/models/robocon2027_field/model.sdf), `Robocon2027.glb`, `Robocon2027.stl` (không sửa mesh/collision/vật lý `max_step_size=0.01`, `real_time_factor=1`, `real_time_update_rate=100`).
- [generate_official_world.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/generate_official_world.py): đồng bộ quán tính `0.01225`, màu RGBA chuẩn và giữ nguyên tốc độ vật lý `1 / 100` khi `--rtf 1.0`.
- Không dùng Ground Truth `/pose/info` hoặc `robocon_sim_sensors` trong các package điều khiển (đã được Astra High audit xác nhận sạch).

### Áp dụng các sửa lỗi P0 + P1 từ Astra High & nâng cấp TR/BR
- **QoS cảm biến mới nhất**: chuyển `sub_imu_`, `sub_odom_`, `sub_joints_`, `sub_scan_`, `sub_rgb_`, `sub_depth_`, `sub_info_` sang `rclcpp::SensorDataQoS().keep_last(1)` và `sub_clock_` sang `QoS(1).best_effort()` trong [mission_base.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/mission_base.cpp).
- **Vision lọc nền Transfer**: bổ sung `FieldDeckZMin` + `RejectDeckAndCurbPixels` trên `mask_yellow` trước khi morphology để sàn Transfer màu vàng/be không dính liền với khối Sky vàng, kèm unit test hồi quy `DetectsYellowSkyBlockOnYellowishTransferFloor` ([vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp), [test_robocon_vision.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/test/test_robocon_vision.cpp)).
- **TR hoàn thành 100% ổn định 3/3 khối**:
  - Sửa giới hạn nhiệm vụ `target_towers_ * 3`, nới hành lang Ground tránh góc cầu thang trong [planner_nav.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_nav/src/planner_nav.cpp), căn giữa điểm thả khối trên Transfer trong [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp).
  - Thêm khớp cổ tay xoay Z (`wrist_roll_joint`, `<xyz>0 0 1</xyz>`) cho TR trong [generate_robots.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/generate_robots.py), đấu nối [bridges_red.yaml](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/config/bridges_red.yaml), [bridges_blue.yaml](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/config/bridges_blue.yaml) và [robot_controller.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_control/src/robot_controller.cpp) để xoay khối Sky `±90°` trên Transfer, giúp cổ tay pitch (`<xyz>0 1 0</xyz>`) của BR lật đúng mặt Đỏ/Xanh lên trời.
- **Kết quả build & kiểm thử đơn vị mới nhất (Release)**:
  - `colcon test`: **40/40 tests PASS** (`0 errors, 0 failures`).
  - `pytest tests/`: **4/4 tests PASS**.

---

## 2. Trạng thái mô phỏng M2 hiện tại & Chẩn đoán của GPT-6.3 Astra High

- Trận `m2_red_official_25` đã xếp vật lý đủ 3 tầng (`earth_red_15`, `earth_red_05`, `sky_04`) với `0` failure, `0` forced retry, `needs_review=false` (`45` điểm trước khi thêm cổ tay xoay Z cho Sky).
- Các trận `m2_red_official_31..34` cho thấy TR giao đủ `3/3` khối sạch vào tâm Transfer (`0` lỗi `Rule 6.1`), nhưng BR vẫn dao động khi gắp/nâng/nhả khối **Earth2 (`cur_layer_ == 1`)** (`25–45` điểm).
- **GPT-6.3 Astra High** đã hoàn tất chẩn đoán độc lập trong [astra_earth2_sky_advice.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/plans/astra_earth2_sky_advice.md) (và báo cáo review trước đó [astra_m2_review_report.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/plans/astra_m2_review_report.md)):
  1. **Dao động cổ tay BR ở `dt = 10 ms`**: hệ số `d_gain = 7` đòi hỏi mô-men quán tính tối thiểu `J > 0.0364 kg·m²` trong khi cụm cổ tay+ngàm+Earth chỉ đạt `~0.0253` → giảm `d_gain` của `wrist_roll_joint` BR từ `7` xuống `1.0` (thử nghiệm A/B riêng và ghi nhận physics backend thực tế DART vs ODE).
  2. **Kẹp Earth ở Transfer lệch tâm xuống dưới `75 mm`**: do sag cần nâng (`~66 mm` ở `P=900`), cần điều khiển theo vị trí khớp **thực tế** mục tiêu `0.045 ± 0.005 m` (lệnh khởi điểm `~0.104`), căn ngang `< 10 mm`, rút về `extend = 0.19` (ở `0.14` mép sau khối chạm bao mũi `0.30 m` của BR).
  3. **Khử xung đóng ngàm & lực kẹp quá lớn**: bỏ đóng bước nhảy `-0.042 → 0.095` (gây xung đạo hàm tới `343 N` trước khi cắt ở `300 N`), thay bằng ramp mượt tới `0.045 m` ở tốc độ `0.15 m/s` (`~42 N`), xác minh kẹp ổn định `0.340–0.360 m` trong `0.10 s`.
  4. **Đặt Earth2 bằng chuyển tiếp đo kiểm thay cho timer cứng**: nâng Earth2 mượt `<= 0.25 m/s` lên `0.56` (`actual >= 0.48`), căn tâm theo Earth1 (`extend = 0.32` ở khoảng `0.64 m`), hạ xuống cao độ thực `0.050 / 0.400`, mở ngàm mượt `0.12 m/s` tới `-0.042`, yêu cầu cả 2 encoder `<= -0.030` ổn định `0.15 s` (bỏ timeout `3.15 s` ép nâng), rồi nâng rút vượt `+30 mm` mới lùi.
  5. **Xác nhận toán học xoay Sky Red & Blue ĐÚNG**: TR Z-yaw (`-90°` Red / `+90°` Blue) + BR Y-pitch (`-90°`) cho `+X_sky.z = +1` (Red) và `-1` (Blue). Tuy nhiên trên **tháp 2**, cần giữ BR pitch **`-90°`** (bỏ đảo dấu `+90°` đang làm ngược đội) và tốc độ cổ tay `1.5 rad/s` + chờ encoder `0.05 rad` trong `0.15 s`.
  6. **Tích hợp giới hạn chiều cao `<= 1.20 m` (ABU V1.1 §§11.5–8) ngay**: gắn cố định camera BR lên `base_link` (`z ~ 0.47 m`), cập nhật extrinsic trong `mission_base.cpp:205-223`, giới hạn hành trình nâng BR `<= 0.87 m` và TR `<= 0.70 m` trước khi chạy 6 trận nghiệm thu M2.

---

## 3. Kế hoạch tiếp theo khi mở lại phiên làm việc

1. **Triển khai 6 hạng mục sửa lỗi của Astra High** trên [generate_robots.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/generate_robots.py), [mission_base.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/mission_base.cpp), [robot_controller.hpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_control/include/robocon_control/robot_controller.hpp), [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp) và [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp).
2. **Build Release & chạy lại toàn bộ unit test** (`40/40` CTest + `4/4` pytest).
3. **Nghiệm thu M1 + M2**:
   - Chạy **3 trận Red liên tiếp + 3 trận Blue liên tiếp** 180s trên cùng bản build đóng băng ở `--rtf 1.0` (`>= 85` điểm/trận, `3` transfer, đúng mặt Sky, `0` failure/retry/review).
   - Chạy kiểm thử GUI 60s xác minh tốc độ sensor/TF/camera thực cho M1.
4. **Gửi bằng chứng M1+M2 cho GPT-6.3 Astra High** nghiệm thu `PASS`, rồi triển khai tiếp **M3** (tháp 2 `L1_SHR_S`, leo cầu thang L2 trên `Robocon2027.stl`, Mustika) và **M5** (đối kháng 4 robot & kiến trúc Simulation Server — Controller Client từ xa theo hướng dẫn của giảng viên).

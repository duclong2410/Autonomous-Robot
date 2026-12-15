# Autonomous-Robot — Robocon 2027 Official Field Migration Checkpoint

- **Cập nhật lúc**: 2026-12-15 10:42 (+07:00) (Pause Checkpoint — Saved Opus Check-in #10 Directives & 4/5 M2 Runs)
- **Workspace**: `/home/long/orca/workspaces/Autonomous-Robot/robot-development`
- **Branch**: `robot-development`
- **Remote GitHub**: `https://github.com/duclong2410/Autonomous-Robot.git`
- **Orca Run**: `run_a8a32cc88ae3` (Case C + **CLAUDE-LED ENGINEERING WORKFLOW**: Antigravity thực thi + Claude Opus 5.5 High chỉ đạo/review #1..#10; Codex tạm dừng)
- **Môi trường**: Ubuntu 26.04 LTS, ROS 2 Lyrical Luth (`unset RMW_IMPLEMENTATION` / FastDDS), Gazebo Jetty, NVIDIA RTX 4060

---

## 0. Quy tắc vận hành đang áp dụng khi tiếp tục buổi chiều
1. **CLAUDE-LED ENGINEERING WORKFLOW**: Claude Opus 5.5 High phân tích gốc rễ, chỉ đạo kiến trúc/thuật toán/thông số và nghiệm thu độc lập; Antigravity thu thập bằng chứng gọn, viết code, build, chạy mô phỏng, test hồi quy. Không tự thử > 2 lần sai; sau lần sửa đầu thất bại hoặc trước thay đổi vật lý/chiến thuật phức tạp phải hỏi Claude trước.
2. **Cách gọi Claude Opus 5.5 High từ lần tới**: Ưu tiên mở **CLI tương tác** trong terminal riêng của Orca để chủ dự án theo dõi trực tiếp nội dung phân tích/chỉ dẫn trên terminal, đồng thời lưu đầy đủ báo cáo gốc vào `docs/plans/` (nếu buộc chạy không tương tác phải hiển thị nguyên văn phản hồi ra terminal, không ẩn vào JSON).
3. **Lịch tự động & tiến trình nền**: Đã hủy cron `task-4658` và dừng toàn bộ tiến trình Gazebo/ROS để nghỉ ngơi an toàn. Nhớ tạo/cập nhật lại cadence check-in `<= 40 phút` khi làm tiếp buổi chiều.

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
- Kết quả trên commit đóng băng `1e9307d` (`180s @ RTF 1.0x`, `DISPLAY=:0`): **4/5 trận đạt 85 điểm sạch** (`transfer_deliveries=3`, `l1_blocks_placed=3`, `sky_blocks_on_top=1`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`):
  - `m2_red_official_92`: **85 pts sạch** (`[TR place] stop_y=-0.989`, `[BR live_dock] fresh=1` 3/3, `[BR lower_stop] layer=2 lj=0.689 wrist=-1.581`).
  - `m2_blue_official_35`: **85 pts sạch** (`[TR place] stop_y=-0.988`, `[BR live_dock] fresh=1` 3/3, `[BR place_ext] layer=2 d_center=0.669 ext=0.409`, `[BR lower_stop] layer=2 lj=0.690 wrist=-1.557`).
  - `m2_red_official_93`: **85 pts sạch** (`lj=0.689, wrist=-1.581`).
  - `m2_red_official_94`: **85 pts sạch** (`lj=0.689, wrist=-1.581`).
  - `m2_red_official_95`: **15 pts** (`trans=3, l1=0, fail=0, fr=0, vr=0`) — lỗi trên `TR` đã được **Claude Opus Check-in #10** chẩn đoán tận gốc.
- Các sửa lỗi đã hoàn tất trong `1e9307d`:
  - [robot_controller.hpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_control/include/robocon_control/robot_controller.hpp): `BrEarthJawStroke()=0.092`, `BrSkyJawStroke()=0.134`.
  - [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp): giảm tốc `0.12 m/s`, siết fallback `-1.005`, `place_ext` target `-1.425` (`[0.15, 0.19]`).
  - [br_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/br_node.cpp): `MeasureFrontFace` Y window `0.40` & `width <= 0.40`, `|delta| <= 0.20`, `half_off=0.175`, `need_sweep <= 0.048`, nâng chờ `pick_jaw_done_t_ + 0.10`, `yaw aim ±0.08 rad`, dock tầng 2 `0.68 m` (`wrist_off=0.26`), `wrist_roll` giảm tốc 2 giai đoạn (`0.65 -> 0.25 rad/s`), `LOWER` tầng 2 (`down_rate=0.10`, `down_band=0.110`, `target=0.690`).
  - [vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp): `RejectDeckAndCurbPixels` (`0.060`).
  - [judge_engine.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_judge/src/judge_engine.cpp): sửa quy kết đội trong `Rule 6.6.1`.

### Phân tích & Chỉ đạo mới nhất — Opus Check-in #10 ([opus_m2_checkin10_review.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/plans/opus_m2_checkin10_review.md))
1. **Nguyên nhân gốc `Red 95` (`tr_node.cpp`):** TR đỗ sát mép đỉnh dốc (`y ≈ -0.986..-0.991`, caster sau ở `-0.77` vẫn phía dốc của crest `-0.795`, `|pitch| = 0.028` lọt ngưỡng `0.030`), khiến ở `t=43.29..44.99` (ngay trong `LOWER`, trước `RAISE`/`RETRACT`) TR bị trượt lùi 0.87 m trên caster (`mu=0.02`) xuống dốc và kéo theo khối `earth_red_15` ra khỏi Transfer (`y=-0.678`).
2. **Chỉ dẫn sửa `tr_node.cpp` (chưa code — làm bước đầu tiên khi tiếp tục):**
   - Sâu & phẳng hơn (`L581, L586-587`): `deck_ready = crest_anchored_ && std::abs(state_.pitch) < 0.012 && p.y <= -1.040`; fallback `p.y <= -1.060 && std::abs(state_.pitch) < 0.020` (tốc độ tiếp cận giữ `0.12 m/s`, `place_ext` giữ `0.15`).
   - Nhánh timeout `15 s` (`L594`): không thả nếu `|pitch| >= 0.020`, phải bò tiếp.
   - Phát hiện trượt bằng IMU trong `PLACE_RELEASE`: lưu `place_pitch0_` và yaw IMU khi vào phase; nếu `|pitch - place_pitch0_| > 0.015` hoặc `|Δyaw| > 0.03` khi đang ở `EXTEND`/`LOWER`, không mở jaw, nâng về `carry_lift` và quay lại tiếp cận Transfer (tối đa 1 retry); log pitch 20 Hz trong phase 6.
   - Giữ nguyên ngưỡng `LOWER`/`OPEN`/`RAISE`/`RETRACT` (`0.075, 0.022, 0.34, 0.28`).
3. **Định hướng chu kỳ & M3 từ Opus #10 (làm sau khi chốt M2 `3+3`):**
   - Lưu ý khi cắt thời gian bằng `Sky-first`: **Rule 6.3** (`judge_engine.cpp:293-304`) cấm đặt `Sky` xuống sàn Ground ngoài Ground Shared -> cần báo rõ luật này cho Opus khi mở Check-in #11 thiết kế tối ưu chu kỳ BR & M3.

---

## 2. Bước tiếp theo chính xác khi tiếp tục buổi chiều
1. Áp dụng nguyên văn bản vá `tr_node.cpp` từ **Opus Check-in #10**, clean build Release và chạy `colcon test` (`43/43`) + `pytest tests/` (`4/4`).
2. Chạy **6 trận liên tiếp mới (`3/3 Red + 3/3 Blue`)** tại `--rtf 1.0 --seconds 180 --target-towers 1 --disable-mustika` đạt tiêu chí Opus #10 (`85 / fail=0 / fr=0 / vr=0 / rev=False`, `TR stop_y ∈ [-1.060, -1.040]`, không trượt `|Δx|,|Δy|<0.01m`).
3. Gửi bằng chứng qua **Claude Opus CLI tương tác** trong terminal Orca để nhận **M1+M2 `PASS`** và lấy chỉ dẫn triển khai chi tiết tối ưu chu kỳ BR (`br_node.cpp` phase 4/5/6) + **M3 (`Path C`)**.
4. Hoàn thiện **M5** (đối kháng 4 robot `Red vs Blue`, cấu hình/script Server–Client từ xa, `README.md`) và xin **Claude Opus 5.5 High Final Independent Review `PASS`**.

# Autonomous-Robot — Robocon 2027 Competition Development Checkpoint

- **Cập nhật lúc**: 2026-12-15 21:12 (+07:00) (Pause Checkpoint + GitHub Progress Backup theo yêu cầu người dùng)
- **Workspace**: `/home/long/orca/workspaces/Autonomous-Robot/robot-development`
- **Branch / Remote**: `robot-development` → `https://github.com/duclong2410/Autonomous-Robot.git`
- **Môi trường**: Ubuntu 26.04 LTS, ROS 2 Lyrical Luth (`unset RMW_IMPLEMENTATION` hoặc `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`), Gazebo Jetty, NVIDIA RTX 4060

---

## 0. Chỉ thị & Quy tắc đang áp dụng
1. **MASTER DIRECTIVE — FIRST-TIME-RIGHT & CHAMPIONSHIP OPTIMIZATION + CLAUDE-LED WORKFLOW**:
   - **Tạm hoãn M4** (Instructor Simulation Server) cho đến khi có yêu cầu mới.
   - **Claude Opus 5.5 High** (read-only technical lead / independent reviewer): terminal Orca `term_ffdc6118-5b28-4873-b3c6-1a346465a8b2` (không dùng Codex trừ khi được phép).
   - Giao tiếp nội bộ giữa agent bằng **tiếng Anh**; báo cáo cho người dùng bằng **tiếng Việt** ngắn gọn, dựa trên bằng chứng thực tế.
   - Mọi mô phỏng và subprocess bắt buộc có wall-clock timeout tường minh (`timeout` + `--wall-timeout` + `NotificationTimeoutSeconds`); không sửa vật lý/mesh sân (`sim/models/robocon2027_field`), không dùng ground truth cho điều khiển robot hay giao tiếp TR↔BR trái luật.
2. **Lộ trình tuần tự đã khóa với Opus 5.5 High**:
   - `G1..G4`: **DONE** (`6/6` GUI @ 125 pts, `fail=fr=vr=0`, Opus PASS).
   - **`M3-0` Compliance Hotfix (`C1–C9`)**: Đang hoàn tất bước cuối trên `--sky-layout v11` (đã đạt `0` failure, `0` forced retry, `85 pts`, TR gắp & giao Sky `v11` thành công; chỉ cần rút ~5–8s chu trình Sky để BR đặt Sky lên tháp trước 180s).
   - **`M3-1`**: `I-SKY` nhận diện hướng Sky bicolor (`bicolor` Visual), ưu tiên Shared (`FAQ 6e`), lật Sky tại chỗ 180° khi đối thủ úp ngược.
   - **`M3-2`**: Tối ưu chu trình & khay 3 khối `O4` hướng tới **`S-170`** (`L1_S` + `L1_N` ≤ 176s, `O1` SE Storage).
   - **`M3-3`**: Leo tường đứng 300 mm lên L2 (`A7-b`) + `S-170M` / `S-420` Mustika.
   - **`M5`**: 3 trận GUI 2v2 (`--robots both`) + **Final Independent Opus Review PASS**.

---

## 1. Tiến độ đã hoàn thành & Kiểm chứng thực tế

### A. Kiểm toán toàn bộ Luật ABU Robocon 2027 (V1.1) — DONE
- Đã tải đầy đủ tài liệu chính thức vào `docs/official_rules/` (`Rulebook V1.1` 31p, `Appendix V1.1` 10p + `page-01..10.png`, `Redline V1.1` 35p, `FAQ V1.0` 12p, `Figure 4 p.15`).
- Xuất bản 2 tài liệu chuẩn dùng chung:
  - [rulebook_compliance.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/rulebook_compliance.md)
  - [competition_strategy_rules.md](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/docs/competition_strategy_rules.md)
- Đã hủy các phương án đặt Earth từ L1 lên L2 (`S-155 / S-195 / S-225`) do vi phạm **Rule 3.5.4 + FAQ 3l/3m/3n/3o**.

### B. Build & Unit/Pytest Regression (đã verify trên code hiện tại)
- `colcon build --packages-select robocon_judge robocon_vision robocon_mission`: **PASS**.
- `unset RMW_IMPLEMENTATION && colcon test --packages-select robocon_judge robocon_vision robocon_mission`: **43 tests, 0 errors, 0 failures, 0 skipped**.
- `pytest tests/`: **4 passed in 0.01s** ([test_geometry_oracle.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/tests/test_geometry_oracle.py), [test_match_acceptance.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/tests/test_match_acceptance.py)).

### C. Tiến độ `M3-0` Compliance & `--sky-layout v11`
1. **Judge Compliance (`C1, C4-judge, C5 warn, C8, C9, held_by & touchdown`) — DONE**:
   - `field_spec.hpp/.cpp`: `FindBuildingSpot` default `tol_xy = 0.0`, `L1Platform` dung sai ±30 mm.
   - `judge_engine.hpp/.cpp` & `robocon_judge_node.cpp`:
     - Bắt buộc BR có mặt trên L2 khi đặt Earth (`FAILURE 3.5.4/FAQ3n`) hoặc Sky (`FORCED_RETRY`); kiểm tra `FAQ 8b` phẳng `cos 5°` + chứa hoàn toàn trong ô `500x500`; cảnh báo `C5` vùng bậc cũ `±[1.45, 1.85], |y|<=0.85`; thu hồi hành lang `FAQ 6a` sau khi vào L1.
     - `C8`: loại trừ khối đặt tĩnh >= 0.30s khỏi `held_by`; thêm kiểm tra khoảng cách tới đầu ngàm (`d_jaw < 0.28`) khi vươn tay đặt tháp (`extend_joint = 0.40..0.45 m`) và siết cửa sổ chạm sàn tầng đáy Earth `< 0.025 m` (cùng unit test mới trong [test_judge_engine.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_judge/test/test_judge_engine.cpp)).
     - `C9`: thêm các điểm đầu ngàm & kiểm tra bánh xe L2 trong `footprint_xy`.
2. **Robot & World V1.1 (`C2, C3, C4, C5, C6`) — DONE**:
   - [generate_robots.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/generate_robots.py) & `sim/models/*/model.sdf`: giới hạn chiều cao BR tối đa `1.180 m <= 1.20 m`, Start Zone margin `10 mm` (BR `y=-5.230`) / `25 mm` (TR `y=-5.205`); xóa plugin ngàm trên trùng lặp ở TR; sửa PID khớp `cam_tilt_joint` (`p=0.40, i=0.02, d=0.015`) hết lỗi dội tốc độ `±2.0 rad/s` kẹt ở `0.19 rad`.
   - [planner_nav.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_nav/src/planner_nav.cpp): chặn dải `±[1.45, 1.85], |y|<=0.85` (bậc cũ đã bỏ ở V1.1).
   - [generate_official_world.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/generate_official_world.py) & [run_match.py](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/scripts/run_match.py): mặc định `--sky-layout v11` (12 khối Sky theo Figure 4, tâm trống), tùy chọn `--sky-visual {yellow,bicolor}`.
   - Đã chạy kiểm chứng 180s GUI trên `competition_ws` (`artifacts/m3_0/step3_red_05`): **125 pts, fail=0, fr=0, vr=0**.
3. **TR `v11` Sky & Vision (`step4_v11_red_01` → `step4_v11_red_09`) — CÒN 1 BƯỚC TỐI ƯU THỜI GIAN**:
   - [vision_pipeline.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_vision/src/vision_pipeline.cpp): mở rộng `LocateGroundSky` theo `approach_yaw`, nâng trần `world.z <= 0.215`, lọc bỏ màu vàng cam của ngàm robot (`G/R >= 0.85`).
   - [tr_node.cpp](file:///home/long/orca/workspaces/Autonomous-Robot/robot-development/src/robocon_mission/src/tr_node.cpp): bổ sung neo LiDAR tường L1 Nam `y=-2.999` (`l1_y_anchor`), tách 3 pha tiếp cận Sky `v11_stage_` ở `y=-5.015` bù lệch trục bánh xe `+0.12 m`, chốt `sky_cam_still`, thêm `retreat_cleared_` khi rút khỏi Transfer ở `RETREAT_CHECK_MANDATE`.
   - **Kết quả chạy GUI 180s mới nhất (`artifacts/m3_0/step4_v11_red_09`)**:
     - `total_points = 85` (`transfer_deliveries = 5` gồm 4 Earth + `sky_10`, `l1_blocks_placed = 4`), **`failure_count = 0, forced_retry_count = 0, voluntary_retry_count = 0, needs_review = false`**.
     - Tiến độ chi tiết: `earth_red_05/15` đặt xong `70.23s`, `earth_red_04/14` đặt xong `115.78s`, `sky_10` giao Transfer `155.39s`, BR quay lại `L1_RED_S` đến `(-2.11, -2.00)` lúc `178.58s` (chỉ thiếu ~4–5s trước tiếng còi `180.0s` để hạ `sky_10` lên tháp cho điểm `125`).

---

## 2. Vấn đề tồn tại / Blockers hiện tại
1. **Chu trình `v11` Sky (`TR` + `BR`) còn chậm ~5–8s ở cuối trận (`85 pts` thay vì `≥ 125 pts`)**:
   - `TR sky_ref` còn lệch ~4 cm sang `+X` (`block=(-0.359, -4.638)` vs tâm `-0.400`), kích hoạt `tr_realign_back_` mất ~4–5s ngay trước khi gắp `sky_10` (`grasp` lúc `~126s`, giao Transfer lúc `155.4s`).
   - `RETREAT_CHECK_MANDATE` chờ tại `y=-0.10` / Transfer khiến BR chỉ bắt đầu di chuyển lấy Sky khá muộn (~`160s`), thiếu ~4–5s ở điểm cuối `(-2.11, -2.00)` → `(-2.70, -2.70)`.
2. **Chưa chạy hồi quy `M3-0` cho đội Xanh (`blue`, `v11`), hồi quy `G1` (`stack_mode=false`), và `competition_ws` check** để đóng cổng `M3-0` với Opus.
3. **Chưa làm `M3-1`, `M3-2`, `M3-3`, `M5`** (đang xếp lịch tuần tự sau cổng `M3-0`).

---

## 3. Trạng thái tiến trình & Git
- **Gazebo / ROS 2 / bridge**: 0 tiến trình đang chạy (sạch).
- **Claude Opus terminal**: `term_ffdc6118-5b28-4873-b3c6-1a346465a8b2` đang mở/idle ở workspace, sẵn sàng nhận báo cáo sau khi đóng cổng `M3-0`.
- **Git / GitHub**: chuẩn bị commit & push tiến độ lên nhánh `robot-development` tại `https://github.com/duclong2410/Autonomous-Robot.git` (loại bỏ cache, build, artifacts, và các file tạm `docs/plans/opus_m2_checkin*`).

---

## 4. Hành động tiếp theo chính xác (Exact Next Action)
1. **Rút ngắn ~8–10s cuối chu trình `v11` Sky để đạt `125 pts` (`Sky <= 172s`)**:
   - Kiểm tra nguyên nhân lệch `+4 cm` X trong `LocateGroundSky` / `tr_node.cpp` (tránh kích hoạt `tr_realign_back_` mất 4–5s khi `ey <= 0.055`, hoặc giữ `TR` tiến nhanh hơn từ `(-3.50, 3.25)` → `(-0.40, -5.06)` và dọn sạch Transfer nhanh sau khi thả Sky).
   - Cân nhắc rút ngắn nhẹ pha quan sát/tiếp cận ở `tr_node.cpp` / `br_node.cpp` sao cho vẫn giữ `0` failure, `0` forced retry.
2. **Đóng cổng `M3-0` với Opus 5.5 High**:
   - Chạy `colcon test` (`43/43+`) + `pytest` (`4/4`) + multi-run `Red` & `Blue` GUI 180s trên `--sky-layout v11` (đạt `>= 125 pts`, `0` fail/retry/cảnh báo 6.x, `BR H <= 1.18 m`, `Sky <= 176s`) + kiểm tra hồi quy `G1` (`stack_mode=false`) & `--sky-layout competition_ws`.
   - Gửi báo cáo kiểm chứng `M3-0 PASS` cho Opus (`term_ffdc6118-5b28-4873-b3c6-1a346465a8b2`) để kích hoạt tuần tự **`M3-1` → `M3-2` (`S-170`) → `M3-3` (`L2 Climb + Mustika`) → `M5` (2v2 `--robots both`) → `FINAL INDEPENDENT OPUS REVIEW PASS`**.

# Bản lưu tiến độ Robocon 2027

Bản sao lưu gồm mã nguồn, cấu hình, mô hình SDF, tham vấn kiến trúc/vật lý của Astra, phản hồi review của Sol và bằng chứng chuyển đổi sang môi trường **Ubuntu 26.04 LTS + ROS 2 Lyrical Luth + Gazebo Jetty 10.7.0** (NVIDIA RTX 4060, driver `620.73.04`).

## Kết quả đã kiểm trên Lyrical + Jetty (Sau bản vá Re-review Vòng 2)

- **Chuyển đổi build, dependency & tài liệu**:
  - `src/robocon_judge/CMakeLists.txt`: dùng `gz-transport::gz-transport` / `gz-msgs::gz-msgs` (Jetty) qua vendor packages; bổ sung `<depend>gz_transport_vendor</depend>` và `<depend>gz_msgs_vendor</depend>` vào `src/robocon_judge/package.xml`.
  - Thay `ament_target_dependencies` bằng `target_link_libraries` trong 5 package (`robocon_control`, `robocon_slam`, `robocon_vision`, `robocon_nav`, `robocon_mission`).
  - Cập nhật `README.md`, `scripts/preflight.py`, `scripts/run_match.py` sang `/opt/ros/lyrical`, Gazebo Jetty `10.7.0`, `libgz-physics-dartsim-plugin.so.9`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, và bắt buộc build `-DCMAKE_BUILD_TYPE=Release`.
- **Khắc phục triệt để độ ổn định TR & BR (bao gồm tham vấn vật lý Astra Vòng 2)**:
  - `scripts/generate_robots.py` & SDF đã tái sinh (`tr_robot_{red,blue}`, `br_robot_{red,blue}`): nâng `caster_belly_col` / `caster_belly_vis` lên `-0.015 0 -0.068` (`+17 mm` khoảng sáng gầm) tránh kẹt đỉnh dốc Transfer.
  - `src/robocon_vision/src/vision_pipeline.cpp`: tách cụm `face_y` theo khoảng hở `> 0.08 m` trong `LocateGroundSky` giúp khóa chính xác khối Sky khi SLAM trôi ±28 cm.
  - `src/robocon_mission/src/tr_node.cpp`:
    - `PICK_CLOSE`: siết ngàm phía cột kế cận về `0.000` và hạ `lift_joint <= 0.06` trước khi vươn `extend_x = 0.40` khi gắp Earth tầng dưới (tránh quệt `earth_red_14` cột 3).
    - `PICK_LIFT_CHECK`: nâng Earth tầng dưới lên `0.24 m` và chờ khớp nâng trước khi thu tay `extend_x = 0.02` (tránh chạm sàn KFS).
    - `CLIMB_RAMP_TO_TRANSFER` & `PLACE_RELEASE`: mang ở `lift_z = 0.34/0.24`, vươn `extend_x = 0.20` cho thoát khung trước khi hạ thẳng xuống sàn Transfer và mở ngàm (`elapsed >= 1.55`), rồi nâng trước khi thu tay.
  - `src/robocon_mission/src/br_node.cpp`:
    - `OBSERVE_TRANSFER`: mở dải lọc `max_resting_z` (`+0.15 m` -> `0.925 m` Earth / `0.850 m` Sky), nới giới hạn kẹp Y Transfer `[-1.50, -0.98]`.
    - `PICK_TRANSFER_BLOCK`: timeout `14.0s`, đóng ngàm Sky mượt (`+0.25 * dt` tới `0.112`), nâng `lift_z` mượt (`0.35 m/s`) tới `0.29/0.51/0.52` trước khi thu `extend_x` mượt (`0.14` Earth / `0.04` Sky) có kiểm tra encoder, rồi lùi thẳng khỏi cửa Transfer tới `|x| <= 2.24`.
    - `GOTO_SPOT_BUILD`: tiếp cận 2 pha qua điểm đệm `pre_dock` (`0.85 m` chéo góc) tránh quệt `Earth1`, giới hạn vận tốc di chuyển/quay khi mang khối, debounce `grip_lost_ticks_ >= 10`.
    - `PLACE_BLOCK`: đồng bộ `extend_x = 0.27` cho cả `Earth1` và `Earth2` (tránh gờ chắn 5 cm L1 và đồng trục giữa tháp), `0.30` cho `Sky` (giữ `lift_z = 0.51` < trần `1.300 m` của Judge), kiểm tra chốt `sky_post_roll_checked_` tại `1.20s`, lùi thẳng trước khi thu `extend_x = 0.0`.
- **Unit test (sau chỉnh sửa cuối)**:
  - Build Release và `colcon test`: **34 tests, 0 errors, 0 failures, 0 skipped**.
  - `pytest tests/`: **4 passed**.
- **Kiểm thử lặp 3/3 trận liên tiếp (`red`, `solo`, `180s`, `seed 41`, 1 tháp, tắt Mustika, `--headless --rtf 2.0`)**:
  - `artifacts/lyrical_v15_r1/`: **45 điểm** (`sim_time=180.000s`, `transfer_deliveries=3`, `l1_blocks_placed=2`, `sky_blocks_on_top=0`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`).
  - `artifacts/lyrical_v15_r2/`: **45 điểm** (`sim_time=180.018s`, `transfer_deliveries=3`, `l1_blocks_placed=2`, `sky_blocks_on_top=0`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`).
  - `artifacts/lyrical_v15_r3/`: **85 điểm** (`sim_time=180.010s`, `transfer_deliveries=3`, `l1_blocks_placed=3`, `sky_blocks_on_top=1`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`).

## Kết luận đánh giá độc lập & Việc tiếp theo

- **Sol (`gpt-6.2-sol`) Re-review Vòng 2: `PASS`** (`/tmp/orca-lyrical-r2-review.FKBCoZ/review.md`):
  - Kiểm thử độc lập 3 trận Red Solo 180s (`red_1`, `red_2`, `red_3`): **45 / 85 / 85 điểm**, `0` lỗi, `0` forced retry, `needs_review=false`.
  - Trận 85 điểm (`lyrical_v15_r3` và `red_2` của Sol) đạt `verify_match.py` **`PASS: red scored 85 points`**.
  - Kiểm tra cách ly ROS 2 trực tiếp (Luật 11.11): Domain `11` (`/tr_node` + `/ros_gz_bridge`) và Domain `22` (`/br_node` + `/ros_gz_bridge`) sạch hoàn toàn (Domain Blue `31`/`42` đã kiểm ở Vòng 1).
- **Mốc tiếp theo** (sau khi quota Codex/Astra reset):
  1. **M4.5**: Ổn định tỷ lệ giữ Sky đạt **85/85 đều đặn** (xử lý chọn nhầm `sky_01` vs `sky_06`, giữ chặt Sky, loại trôi nhẹ 130 mm trên TR) và xác minh **Blue Solo parity** (Domain `31`/`42`).
  2. **M5 & Đối kháng**: 2 tháp + Sanctuary Mandate + trao nhận Mustika + leo L2 + đặt Mustika trên trụ trung tâm (`>= 420 điểm`) và kiểm thử đối kháng Red vs Blue.

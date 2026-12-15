Đọc xong 3 phần. Phát hiện thêm: `mission_base.cpp:133` dùng jaw trái để đoán `carrying`, mà Red giờ mở jaw trái `-0.014`. Kiểm tra API SLAM trước khi trả lời.

Chưa build, chưa chạy. Mọi sửa dưới đây chỉ dựa trên đọc code.

## Bug phụ, sửa trước Q1

`mission_base.cpp:133` đoán `carrying` chỉ từ jaw trái. Red giờ mở jaw trái `-0.014`, lớn hơn `-0.025`, nên bị coi là đang mang khối suốt lúc tiếp cận Earth. Hậu quả:
- Điểm lidar `lx 0.05..0.75, |ly|<0.28` bị bỏ. Đúng vùng mặt khối khi dock (`front≈0.53`).
- `slam_.ProcessScan(..., carrying)` cũng bỏ các điểm đó.

Chỉ Red bị, Blue không (jaw trái Blue `-0.042`). Có thể đây là một phần lý do SLAM của Red lệch.

```cpp
// mission_base.cpp:133 — both jaws must be closed (Earth approach opens neighbor-side jaw to -0.014)
const double jl = JointPos("left_jaw_joint"), jr = JointPos("right_jaw_joint");
bool carrying = (jl > -0.025 && jl < 0.14) && (jr > -0.025 && jr < 0.14);
```
Chưa kiểm tra giá trị jaw khi đang kẹp khối thật. Cần xác nhận cả hai jaw đều `> -0.025` lúc kẹp, kể cả với BR.

## 1. `lidar_ref`, mục tiêu `|real_x − target_x| ≤ 0.01`

**Gốc lỗi:**
- `bx` (L288-289) dùng `cur_p.yaw` của SLAM. Lúc đo, xe còn đang quay khoảng 0.36 rad/s.
- Scan 15 Hz không có stamp, pose là pose mới nhất. Hai cái lệch thời gian nên lệch yaw khoảng 0.05 rad. Ở 1.28 m, lệch đó thành `+0.064` X.
- Lidar 360 mẫu (`generate_robots.py:108`), tức 1°/mẫu. Ở 1.1 m, mép mặt khối bị lượng tử khoảng 1.9 cm. Chỉ đo ở pre-dock thì không bao giờ đạt 1 cm.

**Sửa:**
- (a) Lấy yaw từ độ dốc mặt khối thay cho SLAM.
- (b) Chỉ đo khi xe đứng yên ≥ 0.30 s.
- (c) Đo lại sát dock (range 0.31 m, 1° ≈ 5–7 mm).

**Helper, chèn trước `OnControlStep` (L163):**
```cpp
  struct FaceRef { double bx, by, front_x, edge_y, w, yaw_face; };
  // Earth column face -> block center. Rotation from face slope (rows are world-aligned),
  // NOT SLAM yaw: scan has no stamp, so scan/pose skew while turning becomes fake X bias.
  std::optional<FaceRef> MeasureEarthFace(const Pose2D& p, double fx_lo, double fx_hi) const {
    std::vector<double> fx;
    for (const auto& pt : state_.lidar_pts_local)
      if (pt.x() > fx_lo && pt.x() < fx_hi && std::abs(pt.y()) < 0.32) fx.push_back(pt.x());
    if (fx.size() < 3) return std::nullopt;
    std::sort(fx.begin(), fx.end());
    const double front_x = fx[fx.size() / 2];
    // ---- L253-284 verbatim (face_y, outer_cluster) ----
    if (!outer_cluster.has_value()) return std::nullopt;
    const double y_lo = outer_cluster->first, y_hi = outer_cluster->second;
    // LSQ face line x = a + b*y (body), interior only (trim 2 cm corners)
    double n = 0, sx = 0, sy = 0, syy = 0, sxy = 0;
    for (const auto& pt : state_.lidar_pts_local) {
      if (std::abs(pt.x() - front_x) < 0.075 && pt.y() > y_lo + 0.02 && pt.y() < y_hi - 0.02) {
        n += 1; sx += pt.x(); sy += pt.y(); syy += pt.y() * pt.y(); sxy += pt.x() * pt.y();
      }
    }
    const double den = n * syy - sy * sy;
    if (n < 6 || den < 1e-6) return std::nullopt;
    const double b = (n * sxy - sx * sy) / den;
    const double a = (sx - b * sy) / n;
    const double d = std::atan(b);  // real yaw = pi/2 + d
    const double cd = std::cos(d), sd = std::sin(d);
    const double ye = (team_ == Team::RED) ? y_lo : y_hi;
    // body -> face frame (yaw pi/2): u = x*cd - y*sd, w = x*sd + y*cd
    const double u_c = a * cd + 0.175;
    const double w_c = (a + b * ye) * sd + ye * cd + ((team_ == Team::RED) ? 0.173 : -0.173);
    // face frame -> world: (x - w, y + u). SLAM yaw unused.
    return FaceRef{p.x - w_c, p.y + u_c, front_x, ye, y_hi - y_lo, 0.5 * M_PI + d};
  }
```

**Thay L240-305 (đo ở pre-dock):**
```cpp
          const double err_pre_yaw = NormalizeAngle(0.5 * M_PI - cur_p.yaw);
          const bool pre_still = std::abs(err_pre_yaw) < 0.02 &&
                                 std::abs(state_.w_wheel) < 0.02 && std::abs(state_.v_wheel) < 0.03;
          if (!pre_still) pre_still_t0_ = -1.0;
          else if (pre_still_t0_ < 0.0) pre_still_t0_ = state_.sim_time;
          const bool pre_settled = pre_still && (state_.sim_time - pre_still_t0_) >= 0.30;  // >=4 scans @15 Hz
          if (!earth_ref_valid_ && pre_settled &&
              cur_p.y > 3.20 && std::abs(cur_p.x - job.obj_world.x()) < 0.30) {
            if (auto f = MeasureEarthFace(cur_p, 0.22, 1.45)) {
              const double bias_x = f->bx - job.obj_world.x();
              const double dyaw = NormalizeAngle(f->yaw_face - cur_p.yaw);
              if (std::abs(bias_x) < 0.38 && std::abs(f->by - job.obj_world.y()) < 0.15 &&
                  f->front_x >= 0.25 && f->front_x <= 1.40 && std::abs(dyaw) < 0.06) {
                if (std::abs(bias_x) > 0.008) {   // was 0.04
                  slam_.CorrectPoseXY(cur_p.x - bias_x, cur_p.y);
                  cur_p = slam_.EstimatePose();
                }
                earth_ref_xy_ = {job.obj_world.x(), f->by};
                earth_ref_valid_ = true;
                RCLCPP_INFO(get_logger(), "[TR lidar_ref] task=%zu block=(%.3f,%.3f) bias_x=%.3f dyaw=%.4f front=%.3f edge=%.3f w=%.3f",
                            task_idx_, f->bx, f->by, bias_x, dyaw, f->front_x, f->edge_y, f->w);
                dock = {earth_ref_xy_.x(), earth_ref_xy_.y() - 0.705, 0.5 * M_PI};
              }
            }
          }
```

**L311, deadband để xe dừng hẳn và `pre_still` có thể đạt:**
```cpp
            last_cmd_.angular_w = (std::abs(err_pre_yaw) < 0.015) ? 0.0 : std::clamp(2.5 * err_pre_yaw, -0.60, 0.60);
```

**Đo lại sát dock, chèn sau L392 (`ey_tol`), trước L394:**
```cpp
        // Near-dock re-check: face at range ~0.31 m -> 1 deg = 5-7 mm edge step (vs 19 mm at pre-dock)
        if (job.type == GripTarget::EARTH && earth_ref_valid_ && !earth_ref2_done_ &&
            std::abs(ex) < 0.04 && std::abs(ey) < 0.03) {
          last_cmd_.linear_v = 0.0;
          last_cmd_.angular_w = 0.0;
          const bool still = std::abs(state_.v_wheel) < 0.03 && std::abs(state_.w_wheel) < 0.03;
          if (!still) dock_still_t0_ = -1.0;
          else if (dock_still_t0_ < 0.0) dock_still_t0_ = state_.sim_time;
          if (still && (state_.sim_time - dock_still_t0_) >= 0.30) {
            earth_ref2_done_ = true;  // one shot
            if (auto f = MeasureEarthFace(cur_p, 0.40, 0.80)) {  // 0.40: skip jaws at ext 0 (body 0.30)
              const double bias_x = f->bx - job.obj_world.x();
              if (std::abs(bias_x) > 0.004 && std::abs(bias_x) < 0.06) {
                slam_.CorrectPoseXY(cur_p.x - bias_x, cur_p.y);
              }
              RCLCPP_INFO(get_logger(), "[TR lidar_ref2] task=%zu bias_x=%.4f dyaw=%.4f front=%.3f",
                          task_idx_, bias_x, NormalizeAngle(f->yaw_face - cur_p.yaw), f->front_x);
            }
          }
          break;  // ex/ey recomputed next tick from corrected pose
        }
```

**L394, bắt buộc đo lần 2 xong mới cho dock:**
```cpp
        const bool earth_obs_ready = (job.type != GripTarget::EARTH) ||
            (earth_ref_valid_ && earth_ref2_done_) || (pre_dock_t_ >= 0.0 && (state_.sim_time - pre_dock_t_) > 6.0);
```

**Members, thêm sau L63:**
```cpp
  double pre_still_t0_{-1.0};
  double dock_still_t0_{-1.0};
  bool earth_ref2_done_{false};
```
Reset cả ba trong `Transition` (khối L132-135): `pre_still_t0_ = -1.0; dock_still_t0_ = -1.0; earth_ref2_done_ = false;`.

**Sai số còn lại:**
- Vị trí xe: ≤ 7 mm (bước mép ở 0.31 m).
- Yaw: `yaw_tol 0.012` × 0.785 = 9.4 mm ở mũi jaw. Đầu jaw lệch tối đa khoảng 1.6 cm, vẫn dưới khe hở 2.2 cm.

**Nếu log `dyaw` lớn hơn 0.01 lặp lại:** SLAM yaw bị lệch thật. Khi đó thêm `void CorrectYaw(double yaw) { pose_.yaw = yaw; }` vào `slam_engine.hpp:61` và gọi trong lần đo lại.

## 2. `PICK_LIFT_CHECK`: ext ≤ 0.08 trước khi lùi

**Gốc lỗi:** khối trên lift lên 0.52 chậm, nên `lifted_clear` thường chỉ đúng nhờ `elapsed > 1.25`. Retract bắt đầu khoảng 1.25 s. Đến timeout 2.20, lệnh ext còn `0.405 − 0.25×0.95 = 0.167`, khớp với log `0.164..0.173`. Timeout tuyệt đối 2.20 (L473) đã cắt ngang retract.

**Sửa:** giữ tốc độ 0.25 (lý do: 1b), đổi timeout thành tương đối từ lúc bắt đầu retract.

```cpp
// L465-471
        if (elapsed > 0.65 && lifted_clear) {
          if (retract_t0_ < 0.0) retract_t0_ = elapsed;
          if (job.type == GripTarget::SKY) {
            last_cmd_.extend_x = std::max(0.14, last_cmd_.extend_x - 0.20 * dt);
          } else {
            last_cmd_.extend_x = std::max(0.02, last_cmd_.extend_x - 0.25 * dt);
          }
        }
        const double retract_done_thresh = (job.type == GripTarget::SKY) ? 0.16 : 0.08;
        // 0.405->0.02 @0.25/s = 1.54 s + PID lag; timeout relative to retract start (was absolute 2.20)
        const bool arm_retracted = (JointPos("extend_joint", 0.0) <= retract_done_thresh ||
                                    (retract_t0_ >= 0.0 && (elapsed - retract_t0_) > 2.30));
```
- Thêm member `double retract_t0_{-1.0};` và reset trong `Transition` (gần L130).
- L480 `elapsed > 1.8` giữ nguyên, vì đã bị chặn bởi `arm_retracted`.
- Mỗi block Earth chậm thêm khoảng 0.9–1.0 s.

## 3. `LOWER`: bỏ `lag_contact` giả giữa không trung

**Gốc lỗi:** L747 chỉ xét độ trễ `lj − cmd > 0.022`. Khi đổi tốc độ 0.30→0.10 ở `slow_thresh 0.22`, PID vẫn còn trễ khoảng 0.022 sau 0.25 s. Lúc đó khớp vẫn đang đi xuống, chưa chạm gì.

Chạm thật khác ở chỗ khớp **dừng hẳn**. Sửa: thêm điều kiện vận tốc khớp, lấy mẫu mỗi 0.10 s để không bị sai khi tần số `joint_states` khác tần số vòng điều khiển.

```cpp
// L745-747
            const bool slow_settled = (place_slow_t0_ >= 0.0) && ((state_.sim_time - place_slow_t0_) >= 0.25);
            if (place_vel_t_ < 0.0 || (state_.sim_time - place_vel_t_) >= 0.10) {
              place_lj_vel_ = (place_vel_t_ < 0.0) ? -1.0 : (lj - place_vel_lj_) / (state_.sim_time - place_vel_t_);
              place_vel_t_ = state_.sim_time;
              place_vel_lj_ = lj;
            }
            const bool armed = slow_settled && (last_cmd_.lift_z < lj - 0.005);
            // Contact = lag AND joint stopped. Mid-air catch-up still descends ~0.07-0.10 m/s.
            const bool lag_contact = armed && ((lj - last_cmd_.lift_z) > 0.022) && (place_lj_vel_ > -0.025);
```
- Members: `double place_vel_t_{-1.0}, place_vel_lj_{0.0}, place_lj_vel_{-1.0};`.
- Reset `place_vel_t_ = -1.0; place_lj_vel_ = -1.0;` ở L153 (`Transition`) và L665 (`advance_place`).
- Phát hiện chạm thật vẫn còn: chậm thêm tối đa khoảng 0.2 s. `lower_tracker_` (stall) không đổi.

**Đọc kết quả `blue_02 task=0` sau khi sửa:** nếu `lower_stop` ra `reason=stall` với `lj ≈ 0.066–0.07`, thì khối đã trượt khoảng 2 cm trong jaw (offset `0.5894` so với `0.6168`), không phải lỗi `lag_contact`. Đó là lỗi riêng, xử lý sau.

## Cách kiểm tra (G1q)

- `[TR lidar_ref2] |bias_x|` nhỏ hơn 0.01.
- Trace: `|red_tr.x − target|` ≤ 0.01 lúc dock, và `earth_red_14` xê dịch ≤ 5 mm.
- `[TR grasp] ext` ≤ 0.08.
- Mọi `lower_stop` có `lj` ≤ 0.08.

## 1. Vì sao e15 dừng ở z=0.8225 và đẩy TR lùi

**Gốc rễ: e15 nằm thấp trong jaw khoảng 8.5–10 cm, nên chạm sàn khi `lj ≈ 0.14`. Lúc đó `earth_too_high` (`:725`) vẫn chặn việc phát hiện chạm.**

Đây là kết luận từ số liệu, chưa đo trực tiếp. Trace không có hướng xoay của khối, và cũng không có `lj` tại thời điểm grasp.

**Bằng chứng về độ lệch trong jaw:**
- Ở t=42.50: tâm jaw = `tr_z 0.5987 + 0.13 + lj≈0.52 = 1.249`, còn e15 ở z=1.1506. Vậy khối thấp hơn tâm jaw khoảng 0.085–0.098.
- Mức bình thường khi gắp khối trên là 0.025 (pick ở `lift 0.42`: tâm jaw 0.55, tâm khối 0.525).
- Khối chạm sàn khi `lj = 0.046 + off`:
  - off = 0.025 → lj = 0.071, nằm dưới ngưỡng 0.075 nên vẫn chạy được.
  - off ≈ 0.09 → **lj ≈ 0.14**, nằm trên ngưỡng.

**Chuỗi sự kiện:**
1. Ở `lj > 0.075`, `earth_too_high` chặn nhánh `stalled` suốt 3.4 s. Lift tiếp tục ra lệnh xuống 0.015 và ép với lực tới 250 N.
2. Jaw chỉ kẹp phần trên của khối, cách điểm chạm sàn khoảng 0.27 m, nên khối bị xoay quanh trục kẹp.
3. Hình học khớp với độ nghiêng: nếu khối đứng trên một cạnh, `0.175(cosθ + sinθ) = 0.2225` cho θ ≈ 17°. Tâm XY gần như không đổi (y=-1.544).
4. Khối nghiêng thành thanh chống. Lực ép xuống sinh phản lực ngang về phía bắc, đẩy TR lùi.
5. Caster sau ở -0.784 (μ 0.02), chỉ cách crest -0.795 có 1.1 cm, nên lăn ngược lên mép ramp: pitch -0.069, y -1.004 → -0.88.

**Không phải nguyên nhân:**
- STL: đã xác nhận phẳng.
- Rail: mặt nam của khối ở -1.733, rail ở -1.795.
- Chassis: mặt sau khối ở thân 0.372, còn mũi TR ở 0.27.

**Phụ, không gây lỗi:** `place_ext` đã bão hòa ở 0.15 khi `stop_y=-1.043` (`-1.043 + 1.125 = 0.082`, bị kẹp lên 0.15). Khối nằm ở -1.544 thay vì mục tiêu -1.42..-1.46, chỉ còn cách mức kẹp pick của BR (-1.515) 2.9 cm.

**Sửa `:714-735` (LOWER):** phát hiện chạm ở bất kỳ `lj` nào trong vùng hạ chậm, và bỏ `earth_too_high`.
```cpp
case PlaceSubState::LOWER: {
  last_cmd_.extend_x = place_ext;
  const double lj = JointPos("lift_joint", 0.0);
  const double slow_thresh = is_sky ? 0.03 : 0.22;   // was 0.14: contact at 0.10 m/s for off up to ~0.17
  const double floor_cmd = is_sky ? -0.025 : 0.015;
  const double rate = (last_cmd_.lift_z > slow_thresh) ? 0.30 : 0.10;
  last_cmd_.lift_z = std::max(floor_cmd, last_cmd_.lift_z - rate * dt);
  if (last_cmd_.lift_z <= slow_thresh && place_slow_t0_ < 0.0) place_slow_t0_ = state_.sim_time;
  const bool slow_settled = place_slow_t0_ >= 0.0 && (state_.sim_time - place_slow_t0_) >= 0.25;
  const bool armed = slow_settled && last_cmd_.lift_z < lj - 0.005;
  const bool lag_contact = armed && ((lj - last_cmd_.lift_z) > 0.022);
  const bool stalled = lower_tracker_.Update(state_.sim_time, lj, armed) || lag_contact;
  const bool reached = (lj <= floor_cmd + 0.01 && sub_t >= 0.25);
  if (reached || stalled || sub_t >= 4.0) {            // 3.4 -> 4.0 (slow zone +0.5 s)
    place_hold_lift_z_ = reached ? last_cmd_.lift_z : (lj + 0.003);
    ...  // reason/log unchanged
    if (!is_sky && lj > 0.11) RCLCPP_WARN(get_logger(), "[TR grip_low] task=%zu off=%.3f", task_idx_, lj - 0.046);
    last_cmd_.lift_z = place_hold_lift_z_;
    advance_place(PlaceSubState::OPEN);
  }
  break;
}
```
- Thêm member `double place_slow_t0_{-1.0};`. Reset nó về -1 trong `advance_place` (`:672-677`) và trong `Transition()`.
- Chi phí khoảng +0.5 s mỗi lần đặt Earth. Sky giữ nguyên.
- Vì sao khối tụt trong jaw lúc pick (`off` 0.025 → khoảng 0.09) **chưa xác định được**. Trong `trace.jsonl`, tính `off = tr_z + 0.13 + lj − e15_z` tại `[TR grasp]`, đầu `GOTO_RAMP` và `[TR place]`, rồi so với run 59. Nếu `off` nhảy trong `PICK_LIFT_CHECK` thì lỗi nằm ở grip/thời điểm kẹp, cần brief riêng.

## 2. Deadlock của `place_recover_`

**Lỗi 1: sai thứ tự.**
- Khối phát hiện trượt (`:647-671`) chạy trước khối recover (`:679`).
- Khi recover, pitch vẫn -0.07, nên tick kế tiếp in nhầm `retry exhausted`. Log sai, nhưng tự lỗi này không gây treo.

**Lỗi 2: treo thật.**
- Với pitch -0.068..-0.074, đã đạt điều kiện `|pitch| ≥ 0.030`. Vậy treo chỉ có thể vì `arm_safe` (`:684`) **không bao giờ true** (lift < 0.49 hoặc ext > 0.09).
- Log không có giá trị `lj/ext` lúc recover, nên chưa chỉ ra được khớp nào. Cổng này không có timeout, nên kẹt vĩnh viễn.

**Lỗi 3: cài sẵn, sẽ lộ ngay khi hết treo.**
- Recover → `CLIMB` reset `crest_anchored_`.
- Neo lại cần `|pitch| ≥ 0.10` trong 0.45 s (`:563-566`), nhưng TR chỉ nghiêng 0.07 nên không bao giờ neo lại được.
- Fallback `:605` lại cần `retries == 0`.
- Hệ quả: TR bò 0.12–0.18 m/s tới timeout 15 s, rồi thả khi `p.y ≤ -1.30` theo odom vốn mù với cú trượt. **Nguy cơ chạy khỏi mép nam Transfer.**

**Sửa A:** chuyển khối recover lên **trước** phần phát hiện trượt. Đặt sau `:646` (log IMU), trước `:647`; định nghĩa `advance_place` lên trên nó.
```cpp
if (place_recover_) {
  last_cmd_.linear_v = 0.0;
  last_cmd_.angular_w = 0.0;
  last_cmd_.lift_z = carry_lift;
  last_cmd_.extend_x = 0.07;
  const double lj = JointPos("lift_joint", 0.0), ext = JointPos("extend_joint", 0.0);
  if (place_recover_t0_ < 0.0) place_recover_t0_ = state_.sim_time;
  const double rt = state_.sim_time - place_recover_t0_;
  const bool arm_safe = (lj >= carry_lift - 0.05 && ext <= 0.10) || rt >= 1.5;   // hard timeout
  if (state_.sim_time - place_recover_log_t_ >= 0.25) {
    place_recover_log_t_ = state_.sim_time;
    RCLCPP_INFO(get_logger(), "[TR recover] rt=%.2f lj=%.3f ext=%.3f pitch=%.4f safe=%d",
                rt, lj, ext, state_.pitch, arm_safe ? 1 : 0);
  }
  if (!arm_safe) break;
  if (std::abs(state_.pitch) < 0.012) {
    if (place_flat_t0_ < 0.0) place_flat_t0_ = state_.sim_time;
    if (state_.sim_time - place_flat_t0_ >= 0.5) { place_recover_ = false; Transition(Phase::PLACE_RELEASE); }
  } else {
    place_flat_t0_ = -1.0;
    if (std::abs(state_.pitch) >= 0.020 || rt >= 3.0) { place_recover_ = false; Transition(Phase::CLIMB_RAMP_TO_TRANSFER); }
  }
  break;
}
// existing slip detection :647-671 stays below, now never runs while recovering
```
- Xóa khối cũ `:679-701`.
- Thêm member `double place_flat_t0_{-1.0}, place_recover_log_t_{-1.0};`.
- Trong `Transition()` thêm `place_recover_t0_ = -1.0; place_flat_t0_ = -1.0;`.

**Sửa B:** cho phép neo crest lại khi pitch nông, sau một lần retry (`:563-566`).
```cpp
const bool re_anchor = (place_slip_retries_ > 0);
if (std::abs(state_.pitch) >= (re_anchor ? 0.030 : 0.10)) {
  ramp_slope_t_ += dt;
}
const bool flat_after_ramp = (ramp_slope_t_ >= (re_anchor ? 0.20 : 0.45) && std::abs(state_.pitch) < 0.030);
```
- TR bắt đầu nằm vắt crest (pitch 0.07) và bò 0.18 m/s. Khi `|pitch| < 0.03`, nó neo lại ở `-0.972`, rồi đỗ bằng `deck_ready` như bình thường.

## 3. Test nhanh G1

**Dùng được ngay, không cần thêm hạ tầng.** Dùng đúng các cờ khác như lúc chạy G1:
```
python3 scripts/run_match.py --team red --headless --seconds 95 --output artifacts/g1q/red_01
```
- Trong 95 s phủ task 0 (khoảng 42 s) và task 1 (khoảng 78 s).
- Task 2 (Sky) tới Transfer khoảng 142 s, nên **không** nằm trong 95 s.
- `match_duration` = `--seconds`: TR dừng ở 92.5, BR ở 93.0.
- Chế độ headless có cùng vật lý với GUI.

**Sky (task 2):** muốn có trong khoảng 135 s thì cần `--hold br --tr-yield 0 --seconds 135`. Đây là hạ tầng ở mục 1.1 của spec G2/G3, **chưa có**. Nếu chưa có thì Sky chỉ kiểm được bằng run 180 s.

**PASS cho mỗi lần chạy nhanh (task 0 và 1):**
- `tr_node.log`:
  - `[TR place] task=k stop_y` ∈ `[-1.065, -1.035]`.
  - `[TR lower_stop] task=k` có `reason` ∈ {`stall`, `lag_contact`, `floor`} và **`lj ≤ 0.11`**.
  - Không có `[TR place slip]`, `[TR recover]`, `[TR grip_low]`.
- `trace.jsonl`:
  - Khối Earth sau khi thả có `z = 0.775 ± 0.005`, `y ∈ [-1.56, -1.42]`.
  - Trong phase 6, `|Δy|` của `red_tr` ≤ 0.01.
- `events.jsonl`: không có `5.1.4`, `6.1`, `6.4`, `6.6.1`.

**Cổng:** 4 lần chạy nhanh (2 Đỏ + 2 Xanh) đều PASS, sau đó mới chạy 6/6 G1 đầy đủ 180 s.

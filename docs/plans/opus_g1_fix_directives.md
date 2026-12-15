Kết luận: cả 2 lỗi G1 đều là **thiếu thời gian**, gốc là cảnh báo trượt của TR báo nhầm. Ở Red 97, BR làm rơi Sky lúc 177.8 s khi vẫn còn đang `GOTO_SPOT_BUILD`. Dù không rơi, Sky cũng chỉ đặt xong khoảng 181 s, tức vẫn trượt 85 điểm. Margin của Sky chỉ khoảng 5 s (Red 92 đặt xong 174.7 s), nên mỗi lần retry giả là mất điểm.

## 1. TR: cảnh báo trượt báo nhầm (`tr_node.cpp`)

**Nguyên nhân:**
- Ngưỡng 0.015 nằm ngay trong nhiễu. LOWER/EXTEND làm thân nghiêng khi khối chạm sàn, dpitch -0.0133 đến -0.0175.
- Trượt thật (Red 95) có pitch -0.17 đến -0.20 và yaw lệch 0.10.
- Retry gọi `Transition(CLIMB_RAMP_TO_TRANSFER)`. Hàm này reset `crest_anchored_` và `ramp_slope_t_` (`:133`, `:132`). Odom không thấy cú trượt nên `p.y <= -1.060` vẫn đúng, và nhánh fallback `:599` bắn lại sau 0.2 s.
- Trong 0.2 s đó TR chạy 0.12 m/s khi khối đang tì sàn và tay chưa rút, nên mũi bị kích lên (pitch -0.205 và -0.158).

**Sửa 1: ngưỡng + lọc bền 0.10 s** (`:641-642`)
```cpp
const double dpitch = state_.pitch - place_pitch0_;
const double dyaw = NormalizeAngle(state_.imu_rel_yaw - place_yaw0_);
const bool slip_now = (std::abs(dpitch) > 0.050) || (std::abs(dyaw) > 0.060);
place_slip_t_ = slip_now ? place_slip_t_ + dt : 0.0;
const bool place_slip = (place_slip_t_ >= 0.10);  // 5 mẫu IMU 50 Hz
```
- Thêm member `double place_slip_t_{0.0};` cạnh `:77`.
- Reset nó về 0 trong `Transition()` cạnh `:140`.
- Biên dpitch: cao hơn nhiễu lớn nhất (0.0175) 2.9 lần, thấp hơn trượt thật (0.17) 3.4 lần.
- Biên dyaw: cao hơn nhiễu 0.034 1.8 lần, thấp hơn trượt thật 0.10 1.7 lần.

**Sửa 2: retry đứng yên tại chỗ, bỏ re-approach mù** (`:650-652`)

Thay 3 dòng bằng:
```cpp
place_recover_ = true;
place_recover_t0_ = -1.0;
break;
```

Chèn khối sau ngay trước `switch (place_sub_)` (`:674`):
```cpp
if (place_recover_) {
  last_cmd_.linear_v = 0.0; last_cmd_.angular_w = 0.0;
  last_cmd_.lift_z = carry_lift; last_cmd_.extend_x = 0.07;
  const bool arm_safe = JointPos("lift_joint", 0.0) >= carry_lift - 0.03 &&
                        JointPos("extend_joint", 0.0) <= 0.09;
  if (arm_safe && std::abs(state_.pitch) < 0.012) {
    if (place_recover_t0_ < 0.0) place_recover_t0_ = state_.sim_time;
    if (state_.sim_time - place_recover_t0_ >= 0.5) {
      place_recover_ = false;
      Transition(Phase::PLACE_RELEASE);   // lấy lại pitch0/yaw0, sub=EXTEND; retries giữ nguyên
    }
  } else if (arm_safe && std::abs(state_.pitch) >= 0.030) {
    place_recover_ = false;
    Transition(Phase::CLIMB_RAMP_TO_TRANSFER);  // trượt thật, đang nằm trên dốc
  } else {
    place_recover_t0_ = -1.0;
  }
  break;
}
```
- Thêm 2 member: `bool place_recover_{false}; double place_recover_t0_{-1.0};`.

**Sửa 3: chặn fallback sau khi đã retry** (`:599`)
```cpp
(p.y <= -1.060 && std::abs(state_.pitch) < 0.020 && place_slip_retries_ == 0)
```
Sau một lần trượt thật, TR phải neo lại crest bằng `flat_after_ramp` thì mới dừng.

Giữ nguyên `:593`, `:607` và các ngưỡng LOWER/OPEN/RAISE/RETRACT. Red 96 sạch với các ngưỡng đó.

## 2. BR: Sky tuột trong jaw (`br_node.cpp`)

**Dữ kiện:**
- Lúc quay tại chỗ (t=164–166), Sky trượt xuống 3.1 cm và ra phía trước khoảng 4 cm (dxy 0.464 → 0.506).
- Đây là lúc lift còn thấp, chưa pitch wrist.
- Tải động rất nhỏ: gia tốc góc tối đa 4 rad/s² × r 0.46 = 1.8 m/s², tức 0.4 N. Khả năng giữ là μ8 × khoảng 50 N.
- Vậy đây là trượt dần do contact mềm của ODE (kp=1e4) khi có rung, nặng hơn khi quay nhanh. Sau đó lift slew cộng pitch wrist làm Sky tuột hẳn.

**Sửa B1: tay phải rút đủ trước khi lùi và quay** (`:658`)
- Hiện timeout `act_t > 4.80` để BR bắt đầu backup khi `extend_x` còn đang ramp (log ext=0.217, mục tiêu 0.14).
- `GOTO_SPOT_BUILD` không ra lệnh `extend_x`, nên Sky bị mang xa hơn thiết kế 7.7 cm suốt cú quay.
```cpp
if (lift_ready && (JointPos("extend_joint", 0.0) <= carry_ext + 0.015 ||
                   (cur_carry_ != GripTarget::SKY && act_t > 4.80) || act_t > 6.50)) {
```
- Ở đầu `GOTO_SPOT_BUILD` (sau `:743`), thêm khi đang mang Sky và `!spot_pre_staged_`:
  - `last_cmd_.extend_x = 0.14;`
  - nếu `JointPos("extend_joint",0.0) > 0.155` thì `last_cmd_.angular_w = 0.0;`

**Sửa B2: quay êm khi mang Sky** (`:761`)
- `max_w` cho Sky: 0.45 → **0.30**.
- Sau `:763`, giới hạn độ dốc lệnh khi mang Sky (cần thêm member `prev_w_`):
```cpp
last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, prev_w_ - 1.0 * dt, prev_w_ + 1.0 * dt);
prev_w_ = last_cmd_.angular_w;
```
- Chi phí khoảng +1 s cho cú quay ~1 rad. Phần này được bù lại khi TR hết retry giả (+3 đến +15 s).

**Không làm trước G1:**
- `lift_z` pick = -0.055: đáy jaw chỉ còn cách sàn 5 mm và gần chặn dưới -0.05, dễ kéo lê. Hiện tâm jaw ở 0.085, thấp hơn tâm Sky 1.5 cm và vẫn phủ kín, nên không phải nguyên nhân.
- Đổi `BrSkyJawStroke` 0.134: 4 lần Sky sạch dùng giá trị này. Không đổi nhiều biến cùng lúc.
- Đổi thứ tự lift/roll ở `:767-775`.

## 3. Cổng G1 bổ sung

- Đạt 6/6 với 85 điểm và `fail = fr = vr = 0`.
- **Sky đặt xong ≤ 174 s**, trong mọi run.
- `[TR place slip]` = 0 lần. Bất kỳ lần nào thì phải dừng và xem trace.
- Ghi thêm log:
  - `ext` thực tế khi bắt đầu backup Sky; phải ≤ 0.155.
  - Độ tụt `sky_z` của Sky trong `GOTO_SPOT_BUILD`; phải ≤ 1.0 cm.
  - `jaws` trong log `[BR grasp]` với Sky, để so với Red 97.

## 1a. Va cột e12: hình học

**Brief đổi nhầm bên.** TR quay về hướng `yaw=+π/2`, nên phía trái thân xe (`+y` thân) là `−x` thế giới. Jaw trái nằm ở `+0.192` (`generate_robots.py:231`).

| Đội | Cột kề (e1) | Jaw quay vào cột kề | `q` |
|---|---|---|---|
| Red, e0 −3.685 | −4.095 (−x) | jaw **trái** | `open_l=−0.032` |
| Blue, e0 3.675 | 4.085 (+x) | jaw **phải** | `open_r=−0.032` |

Jaw −0.042 ở cả hai đội quay ra phía không có cột, nên phần mirror trong code đúng. Lỗi nằm ở **khe hở**:
- Mặt ngoài lưỡi: `0.199 + 0.032 = 0.231`.
- Mặt cột kề: `0.410 − 0.175 = 0.235`.
- **Khe hở chỉ 4 mm.**

**Sai số dock cho phép lớn hơn khe hở rất nhiều:**
- Ngang: `ey_tol = 0.032` (dòng `ey_tol` cho Earth trong `GOTO_PICK`).
- Yaw: `yaw_tol 0.018` × cần tay 0.785 m = 1.4 cm.
- Blue_01 dock ở `x=3.688`, lệch +1.3 cm về phía e1. Mặt ngoài lưỡi ở 3.919, còn mặt e12 ở 3.910, **chồng 9 mm**.

**Chuỗi sự kiện:**
1. Task 0 gắp e11 ở tầng trên (tâm jaw 0.55, lưỡi phủ z 0.48–0.62, ngang tầng e12). Khi EXTEND 0.36, lưỡi ma sát với mặt tây của e12 và đẩy nó +2.9 cm X, +9.4 cm Y. Lực đẩy lệch tâm nên **e12 xoay yaw**.
2. Góc của e12 sau khi xoay ló ra tới x ≈ 4.100 − 0.247 = 3.853, nằm trong mặt đông của e01 (3.870). Góc này **gác lên mặt trên của e01** (z 0.35; e11 đã được lấy đi nên mặt này trống).
3. Task 1 nhấc e01: e12 bị nâng lên (0.525 → 0.540) và bị kéo về phía nam theo TR, rồi rơi xuống sàn Storage → `5.1.4`.

Red_01 PASS chỉ vì lần đó lệch dock không hướng vào cột kề.

**Sửa:** jaw phía cột kề dùng `q = −0.014`:
- Mặt ngoài 0.213, cách cột kề 2.2 cm.
- Mặt trong 0.199, cách khối 2.4 cm.
- Đồng thời siết dock: sai số xấu nhất = 1.0 + (0.012 × 0.785 = 0.94) = 1.94 cm, nhỏ hơn 2.2 cm.

```cpp
// tr_node.cpp:208-209 (GOTO_PICK) AND :445-446 (PICK_CLOSE) — neighbor-side jaw only
open_l = (team_ == Team::RED) ? -0.014 : -0.042;
open_r = (team_ == Team::RED) ? -0.042 : -0.014;
...
last_cmd_.left_jaw  = (team_ == Team::RED) ? -0.014 : -0.042;
last_cmd_.right_jaw = (team_ == Team::RED) ? -0.042 : -0.014;
```
```cpp
// GOTO_PICK dock tolerances (pos_tol/yaw_tol/ey_tol block, ~:384-392)
double yaw_tol = (job.type == GripTarget::EARTH) ? 0.012 : 0.035;   // was 0.018
const double ey_tol = (job.type == GripTarget::SKY) ? 0.045 : 0.010; // was 0.032
```
Task 3/4 (cột e1, ±4.095) có cùng ánh xạ: cột e0 đã được lấy hết, chỉ còn một cột kề, cùng phía.

## 1b. e11/e15 tụt và nghiêng trong jaw

**Bằng chứng về điều kiện xảy ra:**
- Cả red99 (e15) và blue01 (e11) đều là khối **tầng trên** (`top_stacked`).
- Khối tầng dưới chưa bao giờ tụt (red_01 có lj=0.060, off bình thường).
- Lúc nhấc lên, off≈0, tức grip ban đầu tốt.
- Khối tụt 8.8 cm **đúng trong 0.5 s đầu của `GOTO_RAMP_BOTTOM`**.

**Ba trigger:**
1. **Bước lift đi xuống.** `pick_lift` của khối trên là 0.62 (`:462`), sang `:526` đổi ngay thành 0.52. Lift (P900, giới hạn vận tốc 0.6) lao xuống và chạm trần vận tốc; ODE tạo xung ràng buộc, gây trượt tiếp xúc. Khối dưới thì đi 0.24 → 0.52, tức bước **lên**, nên không bị.
2. **Quay tại chỗ không giới hạn khi mang Earth.** Yaw 1.52 → 0.72 trong 0.5 s, khoảng 1.6 rad/s. Clamp `:536-538` chỉ áp cho Sky.
3. **Grip lệch tâm.** Dock 0.705 trong khi tâm jaw ở `0.30 + 0.36 = 0.66` (`:438`). Tâm khối lệch 4.5 cm về phía trước so với miếng kẹp (0.16 × 0.14), tạo mô-men quanh **trục kẹp**. Đây chính là trục xoay của dạng "kim cương" 45°.

Lực ma sát tĩnh danh định đủ dư. Cơ chế trượt tiếp xúc trong ODE **chưa chứng minh được** khi không có dữ liệu contact. Ba sửa dưới đây loại bỏ cả ba trigger.

```cpp
// :438 PICK_CLOSE — center jaw on block (offset 0.045 -> 0)
last_cmd_.extend_x = (job.type == GripTarget::EARTH) ? 0.405 : 0.40;
```
```cpp
// :462 PICK_LIFT_CHECK — no downward step into carry (0.52 still lifts 0.10 off bottom block)
const double pick_lift = (job.type == GripTarget::SKY) ? 0.36 : (job.top_stacked ? 0.52 : 0.24);
// :469 smoother Earth retract
last_cmd_.extend_x = std::max(0.02, last_cmd_.extend_x - 0.25 * dt);   // was 0.50
```
```cpp
// :525-540 GOTO_RAMP_BOTTOM
case Phase::GOTO_RAMP_BOTTOM: {
  const bool is_sky = (tasks_[task_idx_].type == GripTarget::SKY);
  const double lift_tgt = is_sky ? 0.36 : 0.52;
  last_cmd_.lift_z += std::clamp(lift_tgt - last_cmd_.lift_z, -0.15 * dt, 0.15 * dt);  // no lift steps
  const double w_prev = last_cmd_.angular_w;
  ...  // wrist_roll unchanged
  if (NavigateTo(ramp_top_entry, FloorLevel::GROUND, true, dt, true, 0.35, 0.07, 0.08)) {
    Transition(Phase::ALIGN_RAMP);
  } else if (is_sky) {
    ...  // unchanged
  } else {  // Earth carry
    last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, -0.60, 0.60);
    last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
    last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, -0.35, 0.90);
  }
  break;
}
```

**Kiểm tra khe hở khi tay rút về 0.02 với grip đã căn tâm:**
- Tâm khối ở thân 0.32, mặt sau ở 0.145.
- Đáy khối ≥ 0.22 (ở lift 0.24), cao hơn đỉnh chassis 0.19.
- Cột mast ở x −0.05, không chạm.
- Lidar và camera chỉ có visual, không có collision.

**Ảnh hưởng tới G2 (`stack_mode`):**
- Sửa `q = −0.014` dùng chung, không đổi gì.
- Với grip căn tâm, tâm khối = `0.30 + ext`. Khi đó `kStackExt` phải đổi **0.14 → 0.16**: mặt sau 0.285, hơn mũi 0.27 (với 0.14 thì mặt sau 0.265, va mũi xe).
- Bộ lọc lift và gyro trùng với bộ lọc 1.0 / 1.5 trong spec G2.

## 2. BR pick guard: sửa ở TR, không sửa BR

- Không nới clamp −1.515 của BR. BR dock tại y của khối, và footprint `hy 0.25` của judge sẽ chạm −1.81 < −1.80, tức vi phạm 6.1.
- Grip căn tâm kéo khối về gần TR 4.5 cm. Thêm sửa công thức `place_ext`:
```cpp
// :636 — target block slam y -1.47; min 0.16 keeps 1.5 cm bumper gap (rear face 0.285 vs nose 0.27)
const double place_ext = is_sky ? 0.14 : std::clamp(place_stop_y_ + 1.470 - 0.300, 0.16, 0.19);
```
- Với `stop_y = −1.043` (y thật −1.004), ext = 0.16. Khối ở thân 0.46, tức **y thật ≈ −1.464**, nằm trong mức kẹp [−1.515, −1.085] với dư 5 cm.
- Kết quả dự kiến: 0 lần `[BR pick guard]`, tiết kiệm khoảng 8–10 s mỗi block.
- Điểm chạm sàn khi LOWER không đổi: off = 0 thì `lj_contact ≈ 0.046`.

## Kiểm chứng (G1q, 95 s, 1 Đỏ + 1 Xanh)

- `trace.jsonl`:
  - Khối tầng trên của cột kề xê dịch ≤ 5 mm trong suốt task 0–1. Red dùng `earth_red_14`, Blue dùng `earth_blue_12`.
  - Ở mỗi frame trong `GOTO_RAMP_BOTTOM`: `|e_z − (tr_z + 0.13 + lj)| ≤ 0.03`.
- `tr_node.log`:
  - Mọi `[TR lower_stop]` có `lj ≤ 0.08`.
  - Không có `[TR grip_low]`.
- `br_node.log`: không có `[BR pick guard]`.
- `events.jsonl`: không có `5.1.4`.

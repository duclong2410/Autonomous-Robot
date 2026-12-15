Đọc code thật: `tr_node.cpp`, `br_node.cpp`, `run_match.py`.

Không lưu được file: phiên này không có tool Write/Edit/Bash, chỉ có Read/Grep/Glob. Vì vậy `docs/plans/opus_g2_g3_specs.md` **chưa được tạo**. Toàn bộ nội dung in bên dưới, chép nguyên khối vào file đó.

````markdown
# Opus G2/G3 Specs + Test ngắn (2026-12-15)

Nguồn đã đọc: `tr_node.cpp`, `br_node.cpp`, `mission_base.cpp`, `mission_fsm.hpp`, `robot_controller.hpp`, `generate_robots.py`, `generate_official_world.py`, `judge_engine.cpp`, `robocon_judge_node.cpp`, `run_match.py`, `rules_v1_1.yaml`.
Tất cả thay đổi bọc cờ `stack_mode` (mặc định `false`). G1 không đổi hành vi.

## 0. Brief sai so với code (đã chốt lại)

| Brief | Code thật | Chốt |
|---|---|---|
| TR pick `lj=0.045` | bottom pick `lift_z=0.02` (`tr_node.cpp:425`), đã chạy sạch | Giữ `0.02`. Đáy khối = `lj − 0.02` |
| TR `q_open=-0.026` | Red L/R `-0.032/-0.042` (`:202-203`, `:439-440`). Cột e0 ở mép, nên jaw phía không có cột bên cạnh mở rộng. Lưỡi phía còn lại cách cột bên 4 mm | Giữ |
| `lj_carry=0.20` | Đỉnh chassis TR z=0.19, đáy khối = lj−0.02 → 0.18 sẽ chạm | `kStackCarryLow=0.22` (đáy 0.20). Khi `p.y<=0.20` dùng `kStackCarryHigh=0.40` (đáy 0.38 > đỉnh lidar 0.29, phục vụ quét J1) |
| PICK: "RETRACT trước RAISE" | Khối đang tì sàn → retract trước là kéo lê (4.4.1) | **Pick:** RAISE 0.12 → RETRACT 0.15 m/s → RAISE 0.22. **Place:** OPEN → RETRACT → (DESCEND tự nâng 0.34) |
| BR `lj 0.045→0.095`, `carry_ext=0.18` | lj 0.095: đáy khối 0.05 < đỉnh chassis 0.19, mặt sau 0.285 < mũi 0.30 → **đâm mũi BR**. ext 0.18: tâm khối 0.50, sát ngưỡng held 0.52 | Giữ `lift=0.050` (`br_node.cpp:621`), `carry_lift=0.26` (`:642`), `carry_ext=0.14` (`:644`): đáy 0.215 > 0.19, tâm cách 0.46 |
| Pitch ramp ~-0.145 | Phát hiện dốc dùng `|pitch|>=0.10` (`:563`) | Không đổi |

**CG của TR** (25.55 kg, x_cg 0.074). Gia tốc phanh mà mũi bắt đầu chúi:
- lj=0.22: z_cg 0.183 → **2.44 m/s²**
- lj=0.40: z_cg 0.225 → **1.99 m/s²**
- Bộ lọc 1.0 m/s² cho dư ≥ 2 lần.

**Bám ramp:** cần 42 N (+13 N khi tăng tốc), có 310 N.

**Khối trên:** ma sát Earth–Earth μ=10.1 nên chỉ trượt ở khoảng 99 m/s². Khối chỉ đổ khi gia tốc ≥ g. Trường hợp xấu nhất tương đương nghiêng 21°, còn ngưỡng đổ là 45°.

## 1. Test ngắn

### 1.1 Hạ tầng test (không đụng logic match)

**`scripts/run_match.py`, sau `:109`:**
```python
parser.add_argument("--stack-mode", action="store_true")
parser.add_argument("--hold", choices=["none", "tr", "br"], default="none")
parser.add_argument("--tr-yield", type=float, default=7.5)
parser.add_argument("--tr-pose", default="")      # "x,y,yaw"
parser.add_argument("--br-pose", default="")
parser.add_argument("--br-start", choices=["ramp", "observe"], default="ramp")
parser.add_argument("--fixture", choices=["none", "g3_stack"], default="none")
```
- `gen_cmd` (`:116-125`): truyền tiếp `--tr-pose`, `--br-pose`, `--fixture`.
- `tr_cmd` (`:208-215`) thêm:
  - `-p stack_mode:=true` nếu bật cờ
  - `-p start_yield:=<tr_yield>`
  - `-p init_x/init_y/init_yaw` nếu có `--tr-pose`
  - `-p auto_start:=false` nếu `--hold tr`
- `br_cmd` (`:216-223`) thêm tương tự, cộng `-p start_phase:=<br_start>`.
- `auto_start=false` giữ robot đứng yên (`mission_base.cpp:31`, `:359`).

**`scripts/generate_official_world.py`:**
- Đọc `--tr-pose` / `--br-pose` để thay `<pose>` ở `:134` / `:139`. Dùng z=0.002 trên ground, z=0.602 trên L1/Transfer.
- `--fixture g3_stack` ghi đè vị trí trong vòng lặp Earth (`:100-108`):
  - Red: `earth_red_05` → `(-3.500,-1.480,0.777)`, `earth_red_15` → `(-3.500,-1.480,1.127)`
  - Blue: `earth_blue_01` → `(3.500,-1.480,0.777)`, `earth_blue_11` → `(3.500,-1.480,1.127)`
- Bảng ID chồng (thứ tự idx là ix → iy → iz):

| Đội | Cột | Khối dưới | Khối trên |
|---|---|---|---|
| Red | e0 x=-3.685 | `earth_red_05` | `earth_red_15` |
| Red | e1 x=-4.095 | `earth_red_04` | `earth_red_14` |
| Blue | e0 x=3.675 | `earth_blue_01` | `earth_blue_11` |
| Blue | e1 x=4.085 | `earth_blue_02` | `earth_blue_12` |

**`tr_node`:** thêm param `start_yield` (mặc định 7.5). Ở `:181` thay `7.5` bằng `start_yield_`.

**`br_node`:** thêm param `start_phase`. Nếu bằng `"observe"`:
- Gọi `slam_.Initialize({init_x, init_y, init_yaw}, FloorLevel::LEVEL1)`.
- Đặt `l1_relocalized_=true`, `phase_=Phase::OBSERVE_TRANSFER`.

### 1.2 Lệnh chạy

| Test | Lệnh (headless, rtf 1.0) | Sim |
|---|---|---|
| G2-B (nhanh) | `run_match.py --team red --headless --disable-mustika --stack-mode --hold br --tr-yield 0 --tr-pose -3.685,3.30,1.5708 --seconds 40 --output artifacts/g2/red_NN` | khoảng 32 s |
| G2-A (đường thật từ start) | `... --hold br --tr-yield 0 --seconds 52` (không dùng `--tr-pose`) | khoảng 45 s |
| G3 | `run_match.py --team red --headless --disable-mustika --stack-mode --hold tr --fixture g3_stack --br-pose -1.98,-1.32,3.1416 --br-start observe --seconds 45 --output artifacts/g3/red_NN` | khoảng 36 s |

- Blue: đổi dấu x; yaw BR là 0.0.
- Số lần chạy: G2 = 8×B + 2×A, G3 = 10. Chia 5 Đỏ + 5 Xanh.
- Muốn dùng `--rtf 1.5` thì trước tiên chạy 1 cặp so với rtf 1.0. Chỉ dùng tiếp nếu các chỉ số lệch ≤ 10%.

### 1.3 Parser: `scripts/check_stack_trial.py` (exit 0 = PASS)

```python
#!/usr/bin/env python3
import argparse, json, math, re, sys
from pathlib import Path
BAD = {"5.1.4", "6.1", "6.3", "6.4", "6.6.1"}
IDS = {"red": ("earth_red_05", "earth_red_15"), "blue": ("earth_blue_01", "earth_blue_11")}
SPOT = {"red": (-2.660, -2.660), "blue": (2.660, -2.660)}
TX = {"red": -3.50, "blue": 3.50}
PH = re.compile(r"\[(TR|BR) t=([\d.]+)\] phase (\d+) -> (\d+)")

def jl(p): return [json.loads(l) for l in p.read_text().splitlines() if l.strip()]
def ph(log, a, b):
    for m in PH.finditer(log):
        if int(m[3]) == a and int(m[4]) == b: return float(m[2])
    return None

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dir", type=Path)
    ap.add_argument("--mode", choices=["g2", "g3"], required=True)
    ap.add_argument("--team", choices=["red", "blue"], default="red")
    a = ap.parse_args(); d, tm = a.dir, a.team; bot, top = IDS[tm]; F = []
    ev = jl(d / "events.jsonl"); fr = jl(d / "trace.jsonl")
    bad = [(e["rule"], e["time"], e["object_id"]) for e in ev if e["rule"] in BAD]
    if bad: F.append(f"bad_rules={bad}")
    b0 = fr[0]["object_poses"][bot]; shift = 0.0; gmin, gmax = 9.0, -9.0
    for f in fr:
        b, t = f["object_poses"][bot], f["object_poses"][top]
        if math.dist(b, b0) > 0.03:
            shift = max(shift, math.hypot(t[0] - b[0], t[1] - b[1]))
            gmin, gmax = min(gmin, t[2] - b[2]), max(gmax, t[2] - b[2])
    if shift > 0.010: F.append(f"top_shift_mm={shift*1e3:.1f}>10")
    if gmin < 0.340 or gmax > 0.360: F.append(f"z_gap=[{gmin:.3f},{gmax:.3f}]")
    b, t = fr[-1]["object_poses"][bot], fr[-1]["object_poses"][top]
    if math.hypot(t[0] - b[0], t[1] - b[1]) > 0.010: F.append("final_top_offset>10mm")
    if a.mode == "g2":
        log = (d / "tr_node.log").read_text()
        if not (abs(b[0] - TX[tm]) <= 0.05 and -1.60 <= b[1] <= -1.45 and abs(b[2] - 0.775) <= 0.005
                and abs(t[2] - 1.125) <= 0.005): F.append(f"transfer_pose b={b} t={t}")
        tr_ids = {e["object_id"] for e in ev if e["kind"] == "TRANSFER"}
        if not {bot, top} <= tr_ids: F.append(f"transfer_events={tr_ids}")
        if "[TR place slip]" in log: F.append("tr_slip")
        if not re.search(r"\[TR stack grasp\] task=0 ok=1", log): F.append("grasp")
        m = re.search(r"\[TR place\] task=0 sky=0 stop_y=(-?[\d.]+)", log)
        if not m or not -1.065 <= float(m[1]) <= -1.035: F.append(f"stop_y={m and m[1]}")
        if re.search(r"\[TR lower_stop\] task=0 sky=0 reason=timeout", log): F.append("lower_timeout")
        j1 = [int(x) for x in re.findall(r"\[TR j1_scan\] n=(\d+)", log)]
        if j1 and max(j1) > 2: F.append(f"j1_empty_n={max(j1)}")
        t_pick, t_done = ph(log, 0, 1), ph(log, 6, 8)
        print(f"leg_pick_to_release={None if not (t_pick and t_done) else round(t_done - t_pick, 2)}")
    else:
        log = (d / "br_node.log").read_text(); sx, sy = SPOT[tm]
        lay = {e["object_id"]: (e["after"], e["time"], e["detail"]) for e in ev if e["kind"] == "TOWER_LAYER"}
        if lay.get(bot, ("",))[0] != "earth1" or lay.get(top, ("",))[0] != "earth2": F.append(f"layers={lay}")
        elif abs(lay[bot][1] - lay[top][1]) > 2.0: F.append("layers_dt>2s")
        if not (math.hypot(b[0] - sx, b[1] - sy) <= 0.10 and abs(b[2] - 0.775) <= 0.01
                and abs(t[2] - 1.125) <= 0.01): F.append(f"spot_pose b={b} t={t}")
        for k in ("[BR grip lost]", "[BR backup drop]", "[BR observe override]", "[BR dock timeout]"):
            if k in log: F.append(k)
        if re.search(r"\[BR lower_stop\] layer=0 reason=timeout", log): F.append("lower_timeout")
        brp = fr[-1]["poses"][f"{tm}_br"]
        if math.hypot(brp[0] - sx, brp[1] - sy) < 0.55: F.append("J2_br_too_close")
        t_a, t_b = ph(log, 3, 4), ph(log, 6, 3)
        cyc = None if not (t_a and t_b) else t_b - t_a
        if cyc is None or cyc > 42.0: F.append(f"cycle={cyc}")
    print("PASS" if not F else "FAIL " + "; ".join(F)); return 0 if not F else 1

if __name__ == "__main__": sys.exit(main())
```

**Quy ước mã phase (theo thứ tự enum):**
- TR: 0 GOTO_PICK, 1 PICK_CLOSE, 2 PICK_LIFT, 3 GOTO_RAMP, 4 ALIGN, 5 CLIMB, 6 PLACE, 8 DESCEND.
- BR: 3 OBSERVE, 4 PICK, 5 GOTO_SPOT, 6 PLACE.

**Cổng:**
- **G2 PASS:** 10/10 lần PASS, và chặng `leg_pick_to_release` mỗi lần ≤ chặng bottom-Earth của G1 red99 (`task=1`) + 6 s.
- **G3 PASS:** 10/10 lần PASS, chu kỳ p95 ≤ 42 s.
- Góc nghiêng không có trong trace. `top_shift 10 mm` tương đương nghiêng khoảng 3.3° (0.175·sinθ).

## 2. Spec code G2: TR mang chồng 2 Earth (`tr_node.cpp`)

**Struct và member:**
```cpp
// :44-49 DeliveryJob
bool top_stacked{false};
bool stack{false};  // NEW: grip bottom Earth, top Earth rides
// members after :85
bool stack_mode_{false};
double start_yield_{7.5};
static constexpr double kStackCarryLow = 0.22;   // block bottom 0.20 > chassis top 0.19
static constexpr double kStackCarryHigh = 0.40;  // block bottom 0.38 > lidar top 0.29 (J1 scan)
static constexpr double kStackExt = 0.14;        // block center 0.485 < held 0.52; rear face 0.31 > nose 0.27
bool StackJob() const { return stack_mode_ && task_idx_ < tasks_.size() && tasks_[task_idx_].stack; }
size_t TaskLimit() const { return stack_mode_ ? tasks_.size() : static_cast<size_t>(target_towers_ * 3); }
```

**Constructor (`:12-24`), sau khối `tasks_ = {...}`:**
```cpp
declare_parameter<bool>("stack_mode", false);
declare_parameter<double>("start_yield", 7.5);
stack_mode_ = get_parameter("stack_mode").as_bool();
start_yield_ = get_parameter("start_yield").as_double();
if (stack_mode_) {
  tasks_ = {
      {GripTarget::EARTH, {e0_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
      {GripTarget::EARTH, {e1_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
      {GripTarget::SKY,   {TeamX(-0.40), -4.250, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, false},
  };
}
```

**Các chỗ sửa:**
- `:175`, `:769`, `:824`: thay `target_towers_ * 3` bằng `TaskLimit()`.
- `:181`: thay `7.5` bằng `start_yield_`.
- `GOTO_PICK` `:210` và `PICK_CLOSE` `:419-452`: **không đổi**. Đây là luồng bottom: approach 0.25, hạ 0.02, extend 0.36, `close_t` 0.95.

**PICK_LIFT_CHECK:** chèn đầu `case`, ngay sau `:455`:
```cpp
if (StackJob()) {
  const double lj = JointPos("lift_joint", 0.0), ext = JointPos("extend_joint", 0.0);
  const bool off_floor = lj >= 0.10;  // block bottom >= 0.08 > judge 0.03
  last_cmd_.lift_z = (ext > kStackExt + 0.02) ? 0.12 : kStackCarryLow;  // RAISE -> RETRACT -> RAISE
  if (elapsed > 0.65 && off_floor) {
    last_cmd_.extend_x = std::max(kStackExt, last_cmd_.extend_x - 0.15 * dt);  // <=0.15 m/s: top-block safe
  }
  const bool ready = off_floor && ext <= kStackExt + 0.02 && lj >= kStackCarryLow - 0.03;
  if (lift_backup_t0_ < 0.0) {
    last_cmd_.linear_v = 0.0;
    last_cmd_.angular_w = 0.0;
    if (ready || elapsed > 4.0) {
      const bool ok = GripperClassifier::VerifyGraspFromEncoders(
          JointPos("left_jaw_joint"), JointPos("right_jaw_joint"), GripTarget::EARTH);
      RCLCPP_INFO(get_logger(), "[TR stack grasp] task=%zu ok=%d lift=%.3f ext=%.3f jaws=(%.3f,%.3f)",
                  task_idx_, ok ? 1 : 0, lj, ext, JointPos("left_jaw_joint"), JointPos("right_jaw_joint"));
      if (!ok) {
        if (pick_retries_ >= 1) { Transition(Phase::DONE); break; }
        lift_retry_on_fail_ = true;
        last_cmd_.left_jaw = -0.035; last_cmd_.right_jaw = -0.035; last_cmd_.extend_x = 0.0;
      } else {
        pick_retries_ = 0;
      }
      lift_backup_t0_ = state_.sim_time;
    }
  } else {
    const double bt = state_.sim_time - lift_backup_t0_;
    last_cmd_.linear_v = -0.30 * std::clamp(bt / 0.5, 0.0, 1.0);  // 0.6 m/s², ~0.53 m total
    last_cmd_.angular_w = 0.0;
    if (bt >= 2.0) {
      last_cmd_.linear_v = 0.0;
      if (lift_retry_on_fail_) { pick_retries_++; last_cmd_.lift_z = 0.02; Transition(Phase::GOTO_PICK_APPROACH); }
      else { Transition(Phase::GOTO_RAMP_BOTTOM); }
    }
  }
  break;
}
```

**GOTO_RAMP_BOTTOM `:520`:**
```cpp
last_cmd_.lift_z = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36 : (StackJob() ? kStackCarryLow : 0.52);
```

**CLIMB_RAMP_TO_TRANSFER `:600-603`:**
```cpp
const bool stk = StackJob();
const double v_climb = stk ? ((p.y > 2.55) ? 0.35 : 0.60) : 0.78;  // ramp foot entry <=0.35
last_cmd_.linear_v = deck_ready ? 0.0 : (crest_anchored_ ? 0.12 : ((p.y < -0.60) ? 0.18 : v_climb));
last_cmd_.angular_w = std::clamp(2.0 * err_yaw, -0.8, 0.8);
last_cmd_.lift_z = (tasks_[task_idx_].type == GripTarget::SKY) ? 0.36
                 : (stk ? ((p.y <= 0.20) ? kStackCarryHigh : kStackCarryLow) : 0.52);
```
- Khe hở ở chân ramp: mép trước khối nằm trước bánh 0.525 m, chỗ đó mặt ramp cao 0.090 m. Đáy khối ở 0.20 nên dư 11 cm.

**J1 scan, cũng trong CLIMB, sau phần trên.** Ở G2 chỉ ghi log; đến G4 mới cho giữ robot lại:
```cpp
if (stk && p.y <= -0.25 && p.y >= -0.45 && JointPos("lift_joint", 0.0) >= 0.37) {
  int n = 0;
  for (const auto& pt : state_.lidar_pts_local)
    if (pt.x() > 0.90 && pt.x() < 1.60 && std::abs(pt.y()) < 0.25) n++;
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200, "[TR j1_scan] n=%d", n);
  // G4: if (n >= 6 for 3 scans && state_.sim_time < match_duration_ - 8.0) { last_cmd_.linear_v = 0.0; }
}
```
- Lý do vùng quét: ở y=-0.35 tia lidar cao khoảng 1.0 m tại khoảng cách 1.45. Tia cắt chồng cũ (z 0.6–1.30, mặt bắc ở lx≈0.95) và đi qua phía trên sàn Transfer (0.6) cùng rail (0.65).

**PLACE_RELEASE:**
- `:634`: `const double carry_lift = is_sky ? 0.36 : (StackJob() ? kStackCarryHigh : 0.52);`
- `place_ext` (`:636`) không đổi (≥ 0.15 > `kStackExt`).
- `LOWER` (`:714-735`) không đổi: 0.30 m/s xuống tới 0.14, rồi 0.10 m/s; chạm sàn ở lj≈0.02.
- `OPEN` không đổi (-0.042; Transfer không có khối bên cạnh).
- `:751`: `advance_place(StackJob() ? PlaceSubState::RETRACT : PlaceSubState::RAISE);`
- `:763-776` (RETRACT):
```cpp
const bool stk = StackJob();  // capture BEFORE task_idx_++
last_cmd_.extend_x = stk ? std::max(0.0, last_cmd_.extend_x - 0.40 * dt) : 0.0;
last_cmd_.lift_z = stk ? place_hold_lift_z_ : 0.34;
if (JointPos("extend_joint", 0.0) <= 0.05 || sub_t >= (stk ? 1.2 : 0.9)) { ... }
```
- Sau đó `DESCEND` (`:795`) tự nâng lên 0.34. Lúc này jaw đã mở rộng 0.227 so với nửa khối 0.175, mỗi bên hở 5.2 cm, nên không cào khối trên.

**Bộ lọc gia tốc (`OnControlStep`):**
```cpp
// :173 (before switch)
const double v_prev = last_cmd_.linear_v, w_prev = last_cmd_.angular_w;
// :894 (after switch)
const bool stack_carry = StackJob() &&
    (phase_ == Phase::PICK_LIFT_CHECK || phase_ == Phase::GOTO_RAMP_BOTTOM || phase_ == Phase::ALIGN_RAMP ||
     phase_ == Phase::CLIMB_RAMP_TO_TRANSFER ||
     (phase_ == Phase::PLACE_RELEASE && (place_sub_ == PlaceSubState::EXTEND || place_sub_ == PlaceSubState::LOWER)));
if (stack_carry) {
  last_cmd_.linear_v = std::clamp(last_cmd_.linear_v, v_prev - 1.0 * dt, v_prev + 1.0 * dt);
  last_cmd_.angular_w = std::clamp(last_cmd_.angular_w, w_prev - 1.5 * dt, w_prev + 1.5 * dt);
}
```
- Khi dừng ở crest: 0.12 → 0 mất 0.12 s, trôi thêm khoảng 7 mm, không đáng kể.

**Fallback lưỡi jaw 0.60 m (chỉ TR):**
- **Kích hoạt** khi bất kỳ lần nào trong 10 lần G2 có: `top_shift > 10 mm`, hoặc `z_gap ∉ [0.340, 0.360]`, hoặc khối trên rơi.
- **`generate_robots.py:230-274`** (`left_jaw`/`right_jaw` của TR):
```python
<inertial><pose>0 0 0.23 0 0 0</pose>{box_inertia(1.0, 0.16, 0.014, 0.60)}</inertial>
<collision name="col"><pose>0 0 0.23 0 0 0</pose>
  <geometry><box><size>0.16 0.014 0.60</size></box></geometry> <!-- surface unchanged -->
<visual name="vis"><pose>0 0 0.23 0 0 0</pose> <!-- same box -->
```
- Lưỡi trải từ `jaw_c − 0.07` đến `+0.53`, nên che cả khối trên (z 0.35–0.68 khi lj=0.02).
- `:172`: giới hạn trên `lift_joint` đổi `0.70` → **`0.54`** (đỉnh lưỡi = 0.13 + 0.54 + 0.53 = 1.20).
- Mọi lệnh lift > 0.54 trong `tr_node` phải clamp: `:456` (0.62, top_stacked), `:783` (0.68), `:855` (0.60). Với stack mode và tắt Mustika thì các dòng này không chạy.
- Xếp gọn: cao 0.66 ≤ 0.70 ✓.
- Khối lượng TR 24.0 → 24.8 kg (sửa comment `:34`). Tổng 54.8 ≤ 60 ✓.
- Gain PID jaw giữ nguyên (ω·dt = 0.35).

## 3. Spec code G3: BR mang chồng 2 Earth (`br_node.cpp`)

**Luật và judge:**
- Repo **không có văn bản rulebook**. Các điều 3.4.4, 3.5.2, 3.5.3 vẫn chưa kiểm chứng (cổng G0 còn mở).
- Phía judge thì chấp nhận:
  - Giới hạn mang của BR ≤ 2 (`judge_engine.cpp:169`). Khi mang, tâm khối cách BR 0.46 < 0.52, nên tính là 2 khối.
  - Tầng `earth1` khi `|z_rel−0.175| < 0.06`, `earth2` khi `|z_rel−0.525| < 0.06` (`:315-325`). Cả hai chỉ được ghi khi `held_by` rỗng và `lin_vel < 0.08`. BR đứng cách 0.72 > 0.52 nên ghi trong cùng frame hoặc frame kế tiếp.
  - Điểm: +10 +20 (`:603-612`). Transfer +5 × 2 đã cộng lúc TR giao.

**Member và param:**
```cpp
bool stack_mode_{false};
bool StackPick() const { return stack_mode_ && cur_layer_ == 0 && cur_carry_ == GripTarget::EARTH; }
// ctor :13-20
declare_parameter<bool>("stack_mode", false);
declare_parameter<std::string>("start_phase", "ramp");
stack_mode_ = get_parameter("stack_mode").as_bool();
if (get_parameter("start_phase").as_string() == "observe") {
  slam_.Initialize({get_parameter("init_x").as_double(), get_parameter("init_y").as_double(),
                    get_parameter("init_yaw").as_double()}, FloorLevel::LEVEL1);
  l1_relocalized_ = true;
  phase_ = Phase::OBSERVE_TRANSFER;
}
```

**OBSERVE_TRANSFER (`:351-407`), khi `stack_mode_ && cur_layer_==0`:**
- Hai rule chặn `:359-363` (`maxCoeff>0.52`) và `:377-378` (`z>0.855`) **bỏ qua** những detection thỏa:
```cpp
d.cls == want && std::abs(d.pos_world.x() - TeamX(-3.50)) < 0.45 &&
d.pos_world.y() < -1.20 && d.dims_est.head<2>().maxCoeff() <= 0.45  // narrow tall own-Earth column = stack
```
- Rule `:369-376` (TR đang ở miệng Transfer, y > -1.08): **giữ**.
- Chọn mục tiêu `:354` và `:406-407`: `max_resting_z = stack ? 1.20 : 0.840`, chấp nhận `dims_est.z() <= 0.80`.
- `half_off 0.175` (`:437`) giữ nguyên.
- Lần G3 đầu tiên: ghi `raw z` trong `[BR vision]` để xác nhận vision trả về khối dưới, khối trên hay cụm gộp. Cả ba trường hợp đều cùng XY cột.

**PICK_TRANSFER_BLOCK:**
- `:621` lift 0.050 (tâm jaw 0.18 so với tâm khối dưới 0.175), `:642` 0.26, `:644` 0.14, `:648` 0.30 m/s: **giữ nguyên**.
- `:655`: `retract_rate = SKY ? 0.12 : (StackPick() ? 0.12 : 0.22);`
- Lùi ra ở `:681`: -0.25 m/s, ramp 0.5 s (0.5 m/s²) ✓.

**GOTO_SPOT_BUILD `:767-768`:**
```cpp
const double max_v = (cur_carry_ == GripTarget::SKY) ? 0.35 : (StackPick() ? 0.40 : 0.55);
const double max_w = (cur_carry_ == GripTarget::SKY) ? 0.30 : (StackPick() ? 0.45 : 0.60);
```
- `dock_standoff` cho layer 0 = 0.72 (`:750`) ✓.
- Theo dõi grip bằng `VerifyBrEarthCentered` (`:732`) ✓, không đổi.

**PLACE_BLOCK:**
- `:892`: `ext_rate = (cur_layer_ == 2) ? 0.18 : (StackPick() ? 0.20 : 0.28);`
- `:909-910`: tốc độ hạ của layer 0 khi gần mục tiêu, `0.14` → `StackPick() ? 0.08 : 0.14`.
- `:948-951`: `advance_sub(StackPick() ? PlaceSubState::RETRACT_BACKUP : PlaceSubState::RAISE_CLEAR);`
  - Bỏ bước nâng, vì nâng 0.44 sẽ kéo lưỡi trượt dọc khối trên.
- `:967-978`:
```cpp
const bool was_stack = StackPick();  // capture before layer change
...
if (was_stack) { cur_layer_ = 2; }
else if (cur_layer_ == 2) { cur_layer_ = 0; towers_done_++; }
else { cur_layer_++; }
```
- Ở `RETRACT_BACKUP` lift không được ra lệnh, nên giữ ở `lower_hold_lift_z_`. Robot lùi -0.25 trong khi tay rút 0.40/s, lưỡi trượt ngang dọc khối dưới ✓.

**Bộ lọc gia tốc** (`:212` lấy `v_prev/w_prev`, sau switch `:1071`), áp khi:
```cpp
StackPick() && ((phase_ == Phase::PICK_TRANSFER_BLOCK && pick_backup_t0_ >= 0.0) || phase_ == Phase::GOTO_SPOT_BUILD ||
                (phase_ == Phase::PLACE_BLOCK && (place_sub_ == PlaceSubState::EXTEND || place_sub_ == PlaceSubState::LOWER)))
```
- Giới hạn: v 1.0 m/s², w 1.5 rad/s².
- CG BR: 32.0 kg, x_cg 0.069, z_cg 0.188. Gia tốc chúi mũi 2.66 m/s², nên dư 2.7 lần.

## 4. Ghi chú G4 và kiểm tra chiến thuật

**Lịch việc của BR** (thay cách đánh chỉ số bằng `towers_done_` / `cur_layer_`):
```cpp
struct BuildJob { int spot; bool stack; };  // stack = 2 Earth, else Sky
std::vector<BuildJob> jobs_ = {{0, true}, {1, true}, {0, false}};  // S stack, N stack, S Sky
size_t job_idx_{0};
std::array<int, 2> spot_layer_{0, 0};
```
- Khi vào OBSERVE: `cur_layer_ = spot_layer_[jobs_[job_idx_].spot]`.
- Thay `towers_done_` bằng `jobs_[job_idx_].spot` ở `:330`, `:747`, `:817`.
- Sau khi đặt: `spot_layer_[spot] = stack ? 2 : 3; job_idx_++;`. Xong khi `job_idx_ == jobs_.size()`.

**Tháp N:**
- `:18`: `{TeamX(-2.660), +2.660, 0.60}`.
- `:753-758`:
```cpp
const double sy = (sp.y() > 0.0) ? -1.0 : 1.0;
const double yaw_dock = is_excl ? TeamYaw(sy > 0.0 ? -0.75 * M_PI : 0.75 * M_PI) : TeamYaw(-0.25 * M_PI);
Pose2D pre_dock{sp.x() + sx * pre_off, sp.y() + sy * pre_off, yaw_dock};
Pose2D dock{sp.x() + sx * d_off, sp.y() + sy * d_off, yaw_dock};
```
- N của Red: pre_dock `(-1.896, 1.896)`, dock `(-2.151, 2.151)`, yaw 0.75π. Đây là ảnh gương chính xác của S. Góc L2 `(-1.5, 1.5)` cách pre_dock 0.56 m.
- Mép STL phía bắc chưa kiểm chứng. Chạy 1 lần G3 với fixture spot=N trước G4.

**Cutoff N:**
- Ở OBSERVE→PICK của job N, yêu cầu `sim_time + 45.0 + 3.0 <= 176.0` (tức t ≤ 128).
- Nếu quá giờ: BR **vẫn lấy chồng 2** nhưng đặt xuống sàn L1 ở `(TeamX(-2.30), -0.50)` (Rule 5.1.4 chỉ áp cho ground). Lý do: phải dọn Transfer, nếu không TR sẽ thả Sky đè lên chồng (lỗi C2).

**J1 (Transfer chỉ có một chồng):**
- Theo lịch, chồng 1 bị BR lấy khoảng 57 s, chồng 2 tới khoảng 83 s (dư 26 s).
- Hàng rào phần cứng là J1 scan của TR (mục 2). Trong G4 bật chế độ giữ: n ≥ 6 trong 3 lần quét → `v=0` và kiểm tra lại mỗi 0.5 s, bỏ cuộc khi `t ≥ match_duration_−8`.
- Không bao giờ để BR mang chồng đi gần chồng thứ hai (2 + 1 > 2 → 6.4).

**J2 (lúc kết thúc trận):**
- BR dừng ở `match_duration_−2.0` (`:213`). Standoff 0.72 / 0.68 > 0.52, nên J2 tự thỏa.
- Kiểm bằng parser: ở frame cuối, khoảng cách từ BR tới mỗi spot đã có khối ≥ 0.55.

**Bảng các khả năng vượt B-S2 (125 điểm)** (`judge_engine.cpp:600-633`; L2 nhân 2 ở `:602`; judge **không có** điểm vùng):

| Phương án | Δ điểm | Khả thi 180 s | Rủi ro | Quyết định |
|---|---|---|---|---|
| Sky #2 lên N | +45 → 170 | Chặng Sky thứ hai của TR (55.6 s) sau 141 s → khoảng 197 s ✗ | — | NO. Chỉ khi chặng Sky ≤ 35 s **và** BR nhanh hơn 5 s/chu kỳ |
| **Tháp B ở L2 Shared `(TeamX(-1.25), -1.25)` thay cho N** | **+30 → 155** (E1 20 + E2 40) | BR dock ở rìa L1 `(TeamX(-1.83), -1.25, TeamYaw(0))`. Đường đi khoảng 1.2 m so với N khoảng 4 m, nên chu kỳ ngắn hơn 10–15 s. ext = 0.58 − 0.32 = 0.26. Phải nâng ≥ 0.36 **trước** khi extend (bậc +0.30) | Chưa có luật xác nhận đặt Earth lên L2 khi BR đứng ở L1 (judge chỉ bắt BR lên L2 với Sky, `:339-351`). Đối thủ có thể đặt Sky lên (cần BR của họ leo L2) | **Ứng viên M3 #1** sau G4. Chạy 1 test fixture |
| Tháp L1 Shared | 0 | Mandate không đạt được | Tặng Sky cho đối thủ | NO |
| Mustika | +250 | Cần Mandate trước khoảng 120 s, thực tế ≥ 205 s | — | NO |
| Chồng thứ 3 lên Transfer | +10 | TR rảnh từ khoảng 143 s, tới nơi khoảng 181 s | — | NO |
| Điểm vùng/khu vực | — | Judge không có | — | n/a |

**Thứ tự triển khai:**
1. Phần hạ tầng ở 1.1.
2. G2 (10 lần) rồi G3 (10 lần).
3. G3 với fixture spot=N (3 lần).
4. G4: 6 lần (3 Đỏ + 3 Xanh), yêu cầu ≥ 4/6 đạt 125 và 6/6 ≥ 85.
5. M3: test tháp L2.
````

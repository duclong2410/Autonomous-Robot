I read the brief, the evidence file and `br_node.cpp:427-539`. I also read three things outside the scope you set, because they change the answer: the scan callback (`mission_base.cpp:130-148`), the LiDAR block in the BR SDF, and `TransferArea`.

## What the evidence shows

- **Red 86, first attempt:** the robot was 10.8 cm short in X, by the ground-truth (GT) position from the simulator.
- **Blue 30, first attempt** (trace t≈95-101): SLAM said x=2.830, but GT was 2.665. That is 16.5 cm short, plus about 10 cm off in Y.
- **Blue 30, retry** (t≈113): X was fine (0.66 to the block), but GT `br.y=-1.42` against the block's `-1.551` is 13 cm sideways. SLAM thought the robot was at `-1.537`. So the retry failed on Y drift, not X.

Both the vision targets and the dock pose are in the SLAM frame, so drift that builds up after the `transfer_y` reloc never cancels. The fix is to measure the block **relative to the robot** at the moment of docking.

## 1. Closed-loop Transfer pick

**Key point: don't drop the world clamp `[-1.53,-1.07]`; offset it.** Measure the block in the robot's own frame, turn that into SLAM-world using the *current* SLAM pose, and take `δ = live − detected_pick_xy_`. `δ` is the drift since observation, which happened right after the reloc. Then use `dock += δ`. That way the clamp keeps its meaning in the freshly relocalised frame. If you clamp the live estimate directly, Blue 30's 12 cm Y miss comes back.

**LiDAR caveat (`mission_base.cpp:133,142`):** the "carrying" mask removes front points `0.05<lx<0.75, |ly|<0.28` whenever the jaw is in `(-0.025, 0.14)`:
- **Earth** (open jaw −0.042): not masked, so LiDAR works. Latch the reading *before* the jaws close.
- **Sky** (open jaw 0.015): the LiDAR window is always masked, so Sky must use vision in the robot frame.

**A. Helpers** (next to `EstimateTransferTruePose`):
```cpp
// Base-frame (x_face, y_mid) of the block face ahead. Horizontal LiDAR z≈0.85 hits the Earth face (0.60–0.95).
std::optional<Eigen::Vector2d> MeasureFrontFace(double exp_y_rel) const {
  std::vector<Eigen::Vector2d> win;
  for (const auto& q : state_.lidar_pts_local)
    if (q.x() > 0.36 && q.x() < 1.40 && std::abs(q.y() - exp_y_rel) < 0.30) win.push_back(q);
  if (win.size() < 10) return std::nullopt;
  std::sort(win.begin(), win.end(), [](const auto& a, const auto& b) { return a.x() < b.x(); });
  const double x0 = win[2].x();  // reject 1-2 stray returns
  std::vector<double> fx, fy;
  for (const auto& q : win) if (q.x() < x0 + 0.04) { fx.push_back(q.x()); fy.push_back(q.y()); }
  if (fx.size() < 8) return std::nullopt;
  std::sort(fx.begin(), fx.end()); std::sort(fy.begin(), fy.end());
  const double width = fy.back() - fy.front();
  if (width < 0.22 || width > 0.42) return std::nullopt;  // not a single Earth face
  return Eigen::Vector2d(fx[fx.size() / 2], 0.5 * (fy.front() + fy.back()));
}
// Sky: pos_world came from T_wc(SLAM at frame time), so inverting with the current pose cancels drift.
std::optional<Eigen::Vector2d> VisionFrontRel(const Pose2D& p, const Eigen::Vector2d& exp_w) const {
  const double c = std::cos(p.yaw), s = std::sin(p.yaw);
  for (const auto& d : latest_dets_) {
    if ((d.pos_world.head<2>() - exp_w).norm() > 0.35 || state_.sim_time - d.stamp_s > 0.15) continue;
    const double dx = d.pos_world.x() - p.x, dy = d.pos_world.y() - p.y;
    return Eigen::Vector2d(c * dx + s * dy, -s * dx + c * dy);  // raw near-face point, base frame
  }
  return std::nullopt;
}
```
Add members `Eigen::Vector2d pick_live_xy_, pick_rel_; int pick_live_n_{0}; double pick_live_t_{-1}, pick_ext_cmd_{0.33}, pick_ey_rel_{0}; int pick_redock_{0};`. Reset `pick_live_n_=0` wherever `pick_docked_=false` is reset on entry.

**B. Live target.** Insert right after `Pose2D p = slam_.EstimatePose();` (L458), before `ex`/`ey`:
```cpp
const double c = std::cos(p.yaw), s = std::sin(p.yaw);
const double half = 0.175;  // your Earth half-depth; vision uses 0.165, confirm
const Eigen::Vector2d d0 = detected_pick_xy_ - Eigen::Vector2d(p.x, p.y);
const Eigen::Vector2d exp_rel(c * d0.x() + s * d0.y(), -s * d0.x() + c * d0.y());
std::optional<Eigen::Vector2d> rel;  // block CENTRE, base frame
if (exp_rel.x() < 1.35) {
  if (cur_carry_ == GripTarget::EARTH) { if (auto f = MeasureFrontFace(exp_rel.y())) rel = Eigen::Vector2d(f->x() + half, f->y()); }
  else if (auto v = VisionFrontRel(p, detected_pick_xy_)) rel = Eigen::Vector2d(v->x() + half, v->y());
}
if (rel && (*rel - exp_rel).norm() < 0.25) {
  const Eigen::Vector2d live(p.x + c * rel->x() - s * rel->y(), p.y + s * rel->x() + c * rel->y());
  pick_live_xy_ = pick_live_n_ ? Eigen::Vector2d(0.6 * pick_live_xy_ + 0.4 * live) : live;
  pick_rel_ = *rel; pick_live_t_ = state_.sim_time; pick_live_n_++;
}
if (pick_live_n_ >= 3) {
  const Eigen::Vector2d delta = pick_live_xy_ - detected_pick_xy_;  // drift since observation
  dock.x += delta.x(); dock.y += delta.y();
}
```
Also cap the final approach so 15 Hz LiDAR keeps up. At L490, use an upper limit of `(ex < 0.20 ? 0.15 : 0.35)`.

**C. Check depth and side offset before committing.** In the docked branch (L465), before `pick_docked_ = true;`:
```cpp
const bool fresh = pick_live_n_ >= 3 && state_.sim_time - pick_live_t_ < 0.3;
if (fresh && (std::abs(pick_rel_.x() - dock_dist) > 0.03 || std::abs(pick_rel_.y()) > 0.06) && pick_redock_ < 2) {
  pick_redock_++; pick_realign_back_ = true; break;  // back up to ex>=0.28 and re-approach on the live target
}
pick_ext_cmd_ = fresh ? std::clamp(pick_rel_.x() - 0.32, 0.26, 0.36)  // = d_front + 0.175 - 0.32
                      : ((cur_carry_ == GripTarget::EARTH) ? 0.33 : 0.36);
pick_ey_rel_ = fresh ? pick_rel_.y() : 0.0;
```
Two more edits:
- At L505, replace the constant with `last_cmd_.extend_x = pick_ext_cmd_;`.
- Optional: start the jaw close at L507 on `JointPos("extend_joint", 0) >= pick_ext_cmd_ - 0.01` instead of the fixed `act_t > 0.55`.

**Check once in a log run:** print `win.size()` from `MeasureFrontFace` with no block ahead and jaws open. It should be about 0. If not, the jaw fingers are in the scan plane and the `0.36` minimum needs raising. Add a log line `[BR live_dock] face=… ey_rel=… δ=… n=…` to confirm δ reaches about 10-16 cm in runs like Red 86 and Blue 30.

## 2. `need_sweep`: yes, but not with `det.y − dock.y`

The bug at L498-500 is that it tests an **absolute world-Y band** `[-1.605,-1.475)`. In Red 86 the block at `-1.528` was exactly on the clamp `-1.528`, so its true offset was zero, yet the one-jaw sweep still fired while the robot was 10 cm short. `det.y − dock.y` doesn't fix this: it is zero by construction unless the clamp bites, and it's in the stale SLAM frame. Gate on the live, robot-relative offset with depth already checked (step C). Replace L498-500 and L514-518:
```cpp
const bool need_sweep = cur_carry_ == GripTarget::EARTH &&
                        std::abs(pick_ey_rel_) > 0.020 && std::abs(pick_ey_rel_) <= 0.060;
const bool sweep_left = pick_ey_rel_ > 0.0;  // block left of centreline → left jaw pushes it toward centre
...
if (need_sweep && act_t <= 0.95) {
  if (sweep_left) last_cmd_.left_jaw  = std::min(0.010, last_cmd_.left_jaw  + jaw_rate * dt);
  else            last_cmd_.right_jaw = std::min(0.010, last_cmd_.right_jaw + jaw_rate * dt);
}
```
- This keeps the current behaviour: Red's left jaw is south, Blue's right jaw is south. It also drops the `team_` branch.
- Offsets above 0.06 never reach the sweep; step C re-docks them instead.
- The L431 guard stays as it is. It correctly checks whether the block is beyond the clamp at observation time.

## 3. M3a go-forward

From what the brief says, Path C needs no changes (Sky-first, BR staging at `(TeamX(-2.72), -1.95)`, extra Earths on `L1_*_N`). I haven't read the M3a plan document itself. Two conditions come from this fix:
- **Final approach from staging:** staging at y=−1.95 is south of the Transfer area (`y_min=-1.8`). The approach into the pick must end with a straight westward leg (eastward for Blue) of at least 0.25 m. Otherwise the face won't be inside the LiDAR window (`|y_rel|<0.30`, `x<1.35`) and the live lock won't engage. The turn onto that leg is also where yaw drift builds up.
- **Sky picks from Transfer:** if BR picks a Sky from Transfer in M3a, it goes through the vision-only path (`VisionFrontRel`), because the LiDAR is masked at jaw 0.015. M2 only tests Earth picks, so make sure that path gets at least one run before you rely on it.

**M2 gate:** in the 3+3 runs, log GT vs SLAM at each grasp. At least one run should have ≥8 cm drift and still get `ok=1` on the first attempt. Otherwise the 3+3 doesn't show that the drift fix works.
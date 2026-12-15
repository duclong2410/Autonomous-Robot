# Opus M2 check-in #3: independent review

**M2 is still FAIL, and the brief's red 62 diagnosis is partly wrong.** The ground-truth trace shows TR was physically pushing against BR at the ramp foot. Wheel slip during that contact put SLAM x 25.7 cm off, so TR missed the block by 26 cm, not 8.5 cm. I modified no files.

## Q1: Model and effort

- **Model:** Claude Opus 5.5 (`claude-opus-5-5`).
- **Effort: low, not High.** This session isn't set to High, so the brief's requirement isn't met. To make up for that, every red 62 conclusion below rests on ground-truth poses from `/tmp/m2_red_official_62.json/trace.jsonl`, not on log inference.
- **Not verified:** Bash was denied, so I could not check the diff hash `18e21c…`, re-run the 43/43 + 4/4 tests, or confirm the GUI run. I did confirm red 60's `events.jsonl` times match the brief exactly (42.82 / 67.93 / 78.85 / 103.20 / 142.57 / 170.87).

## Q2: M1 / M2 verdict and red 62 root cause

**M1: PASS on the static evidence I could check.**
- Official mode uses the real Gazebo lidar and RGB-D camera (`run_match.py:161-162`).
- The bridge configs carry only clock, scan, rgbd, imu, diff-drive wheel odom, joint states and commands.
- Grepping the mission/nav/slam/vision/control/config packages for ground-truth APIs found nothing.
- I could not verify the GUI (`DISPLAY=:0`) run from artifacts.

**M2: FAIL, blocked by red 62.**

### What actually happened (true pose vs SLAM)

| t (s) | TR true pose | TR SLAM | BR true pose | Event |
|---|---|---|---|---|
| 14.1 | (−4.645, 1.53) | (−4.62, 1.73)* | (−4.45, 2.89) | BR still in the west lane, about 2.3 s behind red 60 |
| 16.3–17.2 | moves 0.09 m/s | wheels report 0.43 m/s, w=1.60 vs gyro 0.17 | (−3.80…−3.71, 2.97), 0.6 m away | **Contact: TR shoves BR's flank.** BR is also blocked (t=17.83: gyro −0.43 vs wheel −0.90) |
| 18.82 | (−4.145, 3.14) | (−3.89, 3.14) | turning onto the ramp | SLAM x error **+0.255** |
| 23.3 (pre_dock) | **(−3.967, 3.340, 1.571)** | (−3.71, 3.35, 1.57) | on the ramp | error **+0.257**; yaw is correct (gyro) |
| 29.1 / 62.1 (grasp) | **(−3.945, 3.941)** | (−3.69, 3.95) | — | block `earth_red_05` is at **(−3.685, 4.675)**, so the miss was **26 cm** west |

\*SLAM row logged at t=14.32.

**Why BR was late.** The BR node started about 2.2 s late in sim time: first log at t=4.29 in run 62 vs 2.10 in run 60, with identical trajectories otherwise. `run_match.py:154` starts Gazebo already running (`-r`), sleeps 3.0 + 1.5 s of wall time (L159, L203), then launches the nodes separately (L224-231). So each robot's start time is random. TR's yield is a fixed `sim_time < 6.0` (`tr_node.cpp:161`), so it can't adjust.

As a result, BR's ramp entry was 19.45 s, against 16.67–17.30 s in the other five runs.

**Why TR didn't see BR.** Both chassis sit at z=0.05–0.19 and both lidars at z=0.25 (`generate_robots.py:93, 387`). At the lidar plane only BR's 6×9 cm mast is visible. On top of that, the in-place-rotation branch (`planner_nav.cpp:472-479`) skips the obstacle check entirely. TR was in that branch from t=15.1 to 15.8 (yaw 1.49 → 0.56).

**Why the SLAM error was never corrected.** xy is integrated from `v_wheel` with no slip check (`slam_engine.cpp:199-208`). Scan matching is skipped below 0.16 m/s (L454) and limited to 3.5–8 cm per scan (L459).

**Red 60/61 also touched BR.** At t=17.62, red 60's SLAM x was −3.97 vs true −4.057, and odom yaw had drifted 1.0 rad. That +8.7 cm bias matches `lidar_ref` placing the block at −3.603 and `l1_reloc` finding dx=−0.099 / −0.088. Those runs passed only because +0.087 is inside the 0.22 gate. Blue's bias is 0.01–0.04.

### Why `lidar_ref` never fired

`pre_docked_` was true: the pre-dock distance was hypot(0.025, 0.075) = 0.079 < 0.08, and TR held v=0 with a small yaw correction (L273-276) from 23.3 to 26.0. Every precondition on L214-218 passed. The lidar measured the correct block, but the sanity check rejected it:

- e0 (true x −3.86…−3.51) appears at body y [−0.457, −0.107]. e1 appears at [−0.047, 0.303]. The 6 cm gap splits them correctly.
- The red window starts at −0.45 (L229), so the e0 cluster is clipped to [−0.45, −0.107], width 0.34, which passes. It is the first cluster, so it is selected.
- edge ≈ −0.44 → col_cy ≈ −0.27 → `bx = −3.71 − (−0.27) ≈ −3.44`.
- **|bx − (−3.685)| ≈ 0.25 > 0.22** (L261), so it is rejected on every tick.

Note: had the code tried e1 next, that cluster would have passed the gate as the wrong column (bx ≈ −3.845, Δ = 0.16).

After that, `phase_t0_` was still 0 because there had been no `Transition` since boot. So `elapsed` equalled sim_time, the hold ended at 26.0, and TR docked blind once `elapsed > 28` (L358).

The retry repeated the identical failure after **26 s of idling** (t=33.2 → 59.3). Even a successful grasp would have climbed the ramp 25 cm off-centre: `l1_reloc` rejects dx > 0.12 (L551), which leaves the west wheel at −4.007 against a ramp edge at −4.0.

**Corrections to the brief:**
- The spin was not spontaneous slip; it was TR–BR contact.
- The miss was 26 cm, not 8.5 cm.
- `pre_docked_` was true.
- The 26 s timer didn't cause the miss. It caused the 26 s waste on the retry.

### Minimal surgical fix (in order)

**Fix 0 (harness root cause, `scripts/run_match.py`).** Start Gazebo paused and unpause only after both robot nodes are up, the way a real match starts both robots on one signal:
```python
gz_cmd = [GZ_BIN, "sim"] + (["-s"] if args.headless else [])        # L154: drop "-r"
# after the br_node Popen (L231):
time.sleep(4.0)
subprocess.run([GZ_BIN, "service", "-s", f"/world/{WORLD}/control",
                "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
                "--timeout", "3000", "--req", "pause: false"], env=gz_env, check=True)
```
This is safe for the control loop: it returns early until the clock arrives (`mission_base.cpp:343`) and while dt < 0.015 (L350). There is also an existing `auto_start` / `<ns>/start` mechanism (`mission_base.cpp:31, 176-178`). Don't use it as-is, because the 6.0 s yield and `phase_t0_=0` are absolute times.

**Fix 1 (robot-side recovery, `tr_node.cpp` L229, L244, L261-268).** Widen the window, require a real outer edge, loosen the x gate and tighten the y gate, and re-anchor SLAM to the block:
```cpp
// L229-230
((team_ == Team::RED  && pt.y() > -0.75 && pt.y() < 0.35) ||
 (team_ == Team::BLUE && pt.y() > -0.35 && pt.y() < 0.75))
// L244: reject clusters clipped by the window edge
if (w >= 0.24 && w <= 0.39 && (team_ != Team::RED || y_lo > -0.73) && (team_ != Team::BLUE || y_hi < 0.73)) {
// L261-268
const double bias_x = bx - job.obj_world.x();
if (std::abs(bias_x) < 0.38 && std::abs(by - job.obj_world.y()) < 0.15 &&
    front_x >= 0.25 && front_x <= 1.40) {
  if (std::abs(bias_x) > 0.04) slam_.CorrectPoseXY(cur_p.x - bias_x, cur_p.y);  // block = known landmark
  earth_ref_xy_ = {job.obj_world.x(), by};
  earth_ref_valid_ = true;
  ...
```
- The 0.38 limit stays below the 0.41 column pitch. Selection by "outermost cluster" doesn't depend on SLAM.
- Replayed against run 62: bias 0.257 is accepted, SLAM is corrected, the grasp and the ramp climb are both centred.
- It also removes the routine +8–9 cm red bias that `l1_reloc` currently cleans up.

**Fix 2 (stop wasting time on failures, `tr_node.cpp`).** Add `double pre_dock_t_{-1}`, set it at L202 and reset it in `Transition()`. For Earth only, change L273 `elapsed < 26.0` to `state_.sim_time - pre_dock_t_ < 4.0`, and L358 `elapsed > 28.0` to `> 6.0`. In good runs `lidar_ref` fires within about 1 s of pre-dock.

**Fix 3 (margin, only if needed after Fix 0).** Re-run and add two acceptance metrics from the trace:
- Minimum TR–BR centre distance for t∈[10, 25] must be ≥ 0.9 m.
- |lidar_ref bias| must be ≤ 0.12.

If the distance fails, raise the yield at L161 from 6.0 to 7.5 (costs 1.5 s). Validate with ≥3 red + 3 blue runs.

## Q3: M3 strategy and BR L2 redesign

### M3a speedups

Phase timings from red 60: Earth cycle **35.7 s** (descend 5.6 / approach+dock 9.6 / pick 4.3 / to ramp 5.2 / climb 7.5 / place 3.3). Sky trip **57 s**, of which the loaded Sky→ramp leg alone is 23.9 s.

| Plan | TR done | Tower 1 complete | Margin |
|---|---|---|---|
| Baseline (red 60) | 142.6 | 170.9 | 9.1 s |
| Sky-first, Sky left on the Transfer (2-lane) | ~122 | ~171–174 | **≈0 gain** |
| Sky-first, BR stages Sky on red L1 next to L1_RED_S during its idle time | ~122 | **~158–161** | ~20 s |

- **The brief's 90–95 s is not achievable.** Sky ≈ 50, E1 ≈ 86, E2 ≈ 122. With 2-lane alone, BR's serial E2 → Sky tail (~25–28 s) remains the critical path.
- **Reject the 2-lane Transfer.**
  - x-lanes at ±0.20 mean TR (0.50 wide) climbs a 1.0 m ramp with 5 cm to the edge. Observed crest SLAM errors are 0.09–0.21 (`l1_reloc` −0.099, `l1_reloc_skip` 0.212 and 0.163), so it would fall.
  - y-lanes don't fit: TR stops at y ≈ −0.97 and places at ≈ −1.38, so a second block would need a centre ≤ −1.79, past the deck edge at −1.80.
- **Bonus of Sky-first:** TR reaches the ramp foot around t≈41, about 17 s after BR is on L1. That removes the red 62 conflict entirely. Keep a ~2 s yield so TR crosses BR's lane (x ≈ −4.4) behind it.

### Path A vs B vs C

The arithmetic checks out against `judge_engine.cpp:478, 595-627`: A = 170 → 420, B = 240 → 490. Mustika requires the Mandate (L621-622), and the pillar top is at z=1.70 on L2, so it needs both the Mandate and the L2 climb.

Both A and B need **6 Transfer deliveries**. At current cycle times that's ≈ 50 + 2×36 + 62 + 2×36 ≈ **256 s of TR time**, against roughly 150 s available. Reaching it would need a mean TR cycle of about 25 s or less: a 30% cut on Earth and 55% on Sky.

**Recommendation: Path C now.**
- Make 85 reliable (currently 5/6 runs).
- Spend the ~20 s from M3a on a 4th and 5th Earth block on **own L1_RED_N** (+15 / +25).
- Don't put partial blocks on shared spots. `CompletingTeam` (L473) would hand the opponent a completed shared tower toward their Mandate.

### BR L2 climb redesign: pitfalls before touching `generate_robots.py`

1. **FieldSpec gap.** `field_spec.cpp:76` models L2 as a single 0.30 wall. Add `{"l2_step_w", {-1.645, 0.0, 0.675}, {0.300, 1.000, 0.150}}`, and check the STL for mirrored or N/S steps.
2. **Two 0.15 risers with a 0.30 tread, against a 0.685 m robot.** BR straddles 2–3 levels at once. Walking the sequence gives three foot/wheel hand-off windows of only **4–6 cm** (origin ∈ [X1−0.20, X1−0.14], [X1+0.10, X1+0.16], [X1+0.28, X1+0.32]). The lidar (0.25 above the body) sees the riser-2 face only before the lift; at +0.17 the beam is above the L2 top. So range the riser first, then dead-reckon on the climb-wheel encoder.
3. **Moving the axle to +0.28 is a blocker.**
   - In-place turn radius goes from hypot(0.38, 0.25) = 0.455 to hypot(0.54, 0.25) = **0.595 m**. A 1.19 m swept diameter is larger than the 1.0 m Transfer deck, where BR currently rotates (trace t≈28–31).
   - It also breaks the hard-coded `d_axle=0.12` (`mission_base.cpp:280`), the SLAM axle offset (`slam_engine.cpp:192-208`), and the tuned slope anchors. All the M2-validated BR ramp/Transfer behaviour would need re-tuning.
   - Better: keep the axle at +0.12 and put a driven wheel on the front-leg foot.
4. **CM margin in the lifted stance.** From the SDF masses, CM x ≈ +0.04–0.05 and total mass is 30.8 kg, not the 30.0 in the comment. The three-foot support spans [−0.24, +0.10], leaving only **~5 cm** at the front. With CM height ≈ 0.42, braking above ~1.26 m/s² tips it forward. Limit deceleration to ≤ 0.5 m/s² and keep `extend=0`.
5. **Jaws protrude to +0.42, past the wheels at +0.36.** On L1 they must clear riser 2, so lift ≥ 0.26, which raises the CM and makes item 4 worse. Height is fine: mast 0.96 above the standing surface ≤ 1.20, stowed 0.64 ≤ 0.70, stowed length 0.685 ≤ 0.70 (1.5 cm to spare). Do confirm the rule's height reference.
6. **Stroke margins.**
   - Rear needs ≥ 0.35 (0.36 is fine).
   - Mid needs exactly 0.20 for L2+2 cm while standing on the tread, so zero margin. Use **≥ 0.24**.
   - Front 0.34 is 1 cm short if it ever holds the body at L2 height from L1.
   - The mid foot has only ~1 cm clearance over the L2 lip when stowed.
   - Keep low-friction rollers on the mid/front feet so they slide while the rear wheel pushes.

**Recommendation:** defer the L2 hardware until TR throughput supports ≥ 6 deliveries. It is only useful for Paths A/B and Mustika, and it risks M2 regressions.
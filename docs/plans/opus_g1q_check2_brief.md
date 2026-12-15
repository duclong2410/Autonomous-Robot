# Opus Brief — G1q `red_02` & `blue_02` Verification Findings (3 Residual Issues)

Apply Caveman terse style. Applied all fixes from `opus_g1_blue01_report.md` to `tr_node.cpp` (`43/43 + 4/4 PASS`).
Ran `G1q` (95s headless): BOTH `red_02` & `blue_02` scored `20 pts`, `0` `5.1.4`, `0` `[BR pick guard]`, `0` `[TR grip_low]`, `0` `[TR place slip]`, `BR grasp` clean (`y=-1.450/-1.484`, `ext=0.153/0.155`).

**Three residual criterion failures found in trace/logs:**

1. **`red_02` `earth_red_14` shifted `124.10 mm` (`> 5 mm`!) at `t=63.50` (`task=1` bottom Earth `e05`):**
   - During `task=0`: `earth_red_14` moved `0.00 mm` ✓ (`blue_02` `earth_blue_12` max shift = `0.95 mm` ✓).
   - At `task=1` `t=59.58`: `[TR lidar_ref] block=(-3.611,4.643) bias_x=0.074 front=1.106 edge=-0.166 w=0.329` fired right as `TR` finished turning (`t=58.58 yaw=0.98`, `t=60.08 yaw=1.52`, `err_pre_yaw ≈ +0.05 < 0.055` at `L243`!).
   - At `1.28 m` distance, `0.05 rad` yaw error created `+0.064 m` fake X error (`bias_x = +0.074`) -> `L296` shifted SLAM -> at dock `t=63.00`, `slam_x = -3.682` while **real `red_tr x = -3.718` (`-3.6 cm` left)** -> `left_jaw` (`open_l=-0.014`, outer `0.213`, at `-3.931`) clipped column `e1` (`e04` right face `-3.920`) by `1.1 cm`, pushing `e04` + `e14` to `(-4.140, 4.787)`.

2. **`PICK_LIFT_CHECK` backed out with `ext = 0.164..0.173` (`> 0.08`):**
   - Changing retract rate `0.50 -> 0.25 * dt` (`L469`) means retracting `0.405 -> 0.02` takes `1.54 s` after `elapsed > 0.65 s` (`t = 2.19 s`), while `[TR grasp]` checks `elapsed > 1.8` (`L481`) and `arm_retracted` times out at `elapsed > 2.20` (`L473`).

3. **False `lag_contact` mid-air during `LOWER` (`red_02 task=1`: `lj=0.105` bottom Earth! `blue_02 task=0`: `lj=0.092`):**
   - Look at `red_02`: `earth_red_05` (`bottom_earth`, true floor contact `lj ≈ 0.021..0.025`) stopped at **`[TR lower_stop] task=1 reason=lag_contact lj=0.105 cmd=0.082`** (`8 cm` mid-air! `lag = 0.023 > 0.022`, luckily dropped flat to `0.776`).
   - `blue_02` `task=0` (`top_stacked`): `reason=lag_contact lj=0.092 cmd=0.070` (`lag = 0.022`, `t0_ramp` `(e_z - tr_z) = 0.5894..0.5993` vs `0.6168` in `red_02` -> ~2 cm jaw slip or just `lag_contact` early fire!).
   - Compare: at `slow_thresh = 0.22`, PID (`p=900, i=120, d=95`) lag during deceleration (`0.30 -> 0.10 m/s`) reaches `~0.022 m` after only `0.25 s` (`slow_settled`).

## Questions
Give exact `tr_node.cpp` edits (file:line) to fix:
1. `lidar_ref` (`L243-298`): tighten `err_pre_yaw` / `w_wheel` / `bias_x` / re-check near dock so `|real_x - target_x| <= 0.01 m` at dock?
2. `PICK_LIFT_CHECK` (`L462-485`): retract speed/timeout so `ext <= 0.08` cleanly before backup?
3. `LOWER` (`L714-735`): eliminate false mid-air `lag_contact` (`lj > 0.08`) while keeping real contact detection?

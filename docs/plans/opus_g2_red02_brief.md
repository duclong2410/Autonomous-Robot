# Opus 5.5 High Consultation: G2 Tall-Blade Test (`red_dbg3`, `red_dbg4`, `red_02`)

## 1. Results After Your Previous Guidance
1. **`red_dbg3` (`stroke = 0.040`, Q3 lift `0.24 / 0.45`):** Failed (`max_shift_mm = 342.7`, top block still slid off during retract; `extend_joint` also stalled at `0.191`). Reverted `stroke` to `GripperClassifier::TargetJawStroke(EARTH)` (`0.095`).
2. **`red_dbg4` (tall TR blade `size = 0.16 x 0.014 x 0.42`, `pose z = 0.14`):** Held both blocks cleanly through pick, retract (`dy = -0.3 mm`), and backup (`dy = +8.8 mm`, `dz = 349.7 mm`). Only failed at `t=11.50` because `--seconds 14` triggered `tr_node.cpp:280` (`sim_time >= match_duration_ - 2.5`) hard-braking `w: 0.75 -> 0` in 1 tick.
3. **`red_02` (full 40s G2-B headless trial with tall blade `0.42 m`):**
   - `score.json`: `10 pts`, `transfer_deliveries = 2`, `fail = 0`, `fr = 0`, `vr = 0`, `needs_review = false`.
   - `leg_pick_to_release = 24.86 s`.
   - `check_stack_trial.py` passed `bad_rules`, `transfer_pose` (`b=[-3.492,-1.478,0.775]`, `t=[-3.494,-1.454,1.125]`), `transfer_events`, `tr_slip`, `grasp` (`ok=1`), `stop_y` (`-1.050`), `lower_timeout`, `j1_empty` (`n=0`).
   - Failed ONLY on: `top_shift_mm=81.2>10; final_top_offset>10mm` (specifically `final dy = +24.3 mm`, `dx = -1.7 mm`).

## 2. Exact `red_02` Trace Breakdown (`tb - b`)
- `t=18.09` (ramp foot): `d=(2.2, 2.2) mm`, `sh=3.1 mm`.
- `t=19.10` (climbing `0.145 rad` ramp): `d=(-0.3, +58.7) mm` (`0.350 * sin(0.145) = 50.6 mm` is pure rigid ramp-tilt geometry, plus `~8.1 mm` slip).
- `t=21.60` (mid-ramp, `cz=0.24`): `d=(-0.8, +61.7) mm` (`+3 mm` creep).
- `t=23.40` (ramp top, `cz` slewed `0.24 -> 0.45`): `d=(-1.0, +78.9) mm` (`50.6 mm` geometry + `+28.3 mm` slip).
- `t=26.30 .. 39.98` (flat Transfer & after drop): **`d=(-1.7, +24.2) mm` (`final_top_offset = 24.3 mm`)**.

## 3. Concise Questions for Opus
1. **`check_stack_trial.py:52` ramp geometry bug:** During ramp climb (`pitch = 0.145 rad`), even a rigid 0-slip 2-block stack (`0.35 m` center separation) has world XY offset `0.350 * sin(0.145) = 50.6 mm > 10 mm`. Should `check_stack_trial.py` gate horizontal `top_shift` only while TR/BR are on flat floor (e.g., check XY shift via `final_top_offset <= 10 mm` + pre-ramp XY shift `<= 10 mm`, or exclude the ramp window `y in (-0.95, 2.75)` where `0.35*sin(pitch) = 50.6 mm`) while still enforcing `z_gap in [0.340, 0.360]` and `BAD` rules across all frames?
2. **Eliminating the remaining `24.3 mm` ramp creep (to get `final_top_offset <= 10 mm`):** Why did `tb` creep `+24 mm` backward (`-X_body`, toward TR) inside the `0.42 m` tall blades during ramp climb (especially during the `0.24 -> 0.45` lift slew at `t=21.6..23.4`), and what is the smallest fix in `generate_robots.py` or `tr_node.cpp` (e.g. blade length/compliance/rear tab, or jaw `kp`/stroke, or end-of-match decel clamp at `tr_node.cpp:280`)?
3. **Also note Sky clearance check:** Did you see any risk with the `0.42 m` tall blade during Sky pick or G1/G4, or anything else before we patch and run the 10x G2 batch?

# Progress Check-in #2 & M2/M3 Verification Brief (for Claude Opus 5.5 High)

## 1. Progress Since Check-in #1 (`docs/plans/opus_m2_checkin_review.md`)
Implemented your previous recommendations:
- `br_node.cpp`: moved `spot_targets_[0]` from `(-2.650,-2.650)` to `(-2.615,-2.615)` (`>= 9.6 cm` clear of `Robocon2027.stl` `z=0.650` kerbs), kept `d_off=0.72/sqrt(2)`, `ext_target=0.40`, overlapped `lift` & `wrist_roll` slew during `pre_dock -> dock` (`dock_v=0.16`), added contact-stall detection in `LOWER`, lowered `SKY` `LOWER` `target_actual` from `0.700` to `0.575` (`floor_cmd=0.520`) to eliminate the 15 cm free-fall bounce seen in `red 55` (`Rule 6.6.1`).
- `generate_robots.py` & `robot_controller.hpp`: lowered `BR` `lift_joint` `<lower>` `-0.03 -> -0.10` (`lift_cmd=-0.060` on Transfer Sky so jaws span `[0.68, 0.82]` around CoM `0.70` instead of top 5 cm), restored `TR` `<lower>-0.03</lower>` (`lift_cmd=-0.02` on Ground Sky, 9/9 reliable), set `TargetJawStroke(SKY)=0.130` (~54 N/jaw).
- `tr_node.cpp`: widened `lidar_ref` `|pt.y()| < 0.32`, added IMU slope-crest anchor (`CLIMB` `-0.99`, `DESCEND` `2.82`) + smooth `DESCEND` deceleration + direct `-pi/2` goal yaw on `GOTO_RAMP_BOTTOM` + `dx < 0.12` gate on `l1_reloc` (`est->x()` only, preserving `slope_anchor` `y`).

## 2. Exact Results of Latest Test (`red 58` GUI + `blue 15` headless, 41/41 CTest + 4/4 pytest PASS)
- **TR achieved 6/6 (`100%`) across both runs**: `task 0` ~`43.5s`, `task 1` ~`77.2s`, `task 2 (Sky)` ~`140.0s`, ALL `ok=1`, ZERO stalls, `slope_anchor` accurate.
- **Exact remaining failure in BOTH `red 58` (15 pts) and `blue 15` (25 pts)** verified in `trace.jsonl`:
  - `TR` stopped at `y = -1.012..-1.022` and `PLACE_RELEASE` (`tr_node.cpp:562`) step-dropped `lift_z` from `0.52 -> 0.055` (`-0.465 m` instant jump!), dropping Earth at `y = -1.529` (`blue 15`) and `-1.564` (`red 58`). Also `red 58` `t=44.03` showed `tr.z=0.609` bump from that slam.
  - Meanwhile `br_node.cpp:354` clamps `dock.y` to `[-1.49, -1.12]` (to prevent `Rule 6.1` at Transfer south edge `y=-1.800`). Because Earth landed `4–7 cm` south (`-1.53..-1.56`) of the `-1.49` clamp, `BR` approached `4–7 cm` off-center north (`red 58` grabbed edge `jaws=(-0.009,-0.009)` and dropped on backup; `blue 15` hit edge `jaws=(0.071,0.071)` empty).

## 3. Proposed Surgical Fix Before Re-Running 3+3 M2 Freeze
1. **`tr_node.cpp` (`CLIMB_RAMP_TO_TRANSFER` + `PLACE_RELEASE`)**:
   - In `PLACE_RELEASE`, smoothly slew `lift_z` down at `-0.35 m/s` (never instant `0.52 -> 0.055` slam!) to `0.075` (Earth, ~1.5 cm soft set, zero chassis bounce) / `-0.02` (Sky).
   - Set `crest_anchored_` Y target to `-0.955` when rear caster clears `-0.80` (actually wait: check `red 51` `tr.y = -0.935`, `tr.z = 0.594` vs `-0.96`: stopping at `y = -0.96` puts driven wheels `x=+0.12` at `y = -1.08` — `28 cm` past ramp crest — and drops Earth at **`y = -1.40 ± 0.03`**, dead center of Transfer `[-1.80, -0.80]`, matching `red 51`'s `-1.43` cleanly and giving `9 cm` margin inside `BR`'s `[-1.49, -1.12]` clamp!).
   - Alternatively, if `tr.y` stops at `-1.00`, can `TR` release yaw/extend cleanly or back up `6 cm`? Keeping `y = -0.96` + smooth `-0.35 m/s` lower eliminates BOTH chassis bounce AND `-1.54` south overrun!

## 4. Questions for Opus 5.5 High (Batching M2 Closeout + M3 Kickoff)
Please inspect `tr_node.cpp:505-585`, `br_node.cpp:350-465`, `scripts/generate_robots.py:320-520`, and `src/robocon_control/include/robocon_control/robot_controller.hpp:129-200`:
1. Confirm whether stopping `TR` at `y = -0.96` (`crest_anchored_`) with smooth `-0.35 m/s` `lift_z` ramp in `PLACE_RELEASE` avoids any ramp-lip slide (`blue 12`) AND centers Earth around `-1.40` cleanly inside `BR`'s `[-1.49, -1.12]` clamp. Any corner case we missed (e.g. `STAGE1_END` timing)?
2. For `BR` Sky pick (`lift_z = -0.060`, `<lower>-0.10`, `TargetJawStroke(SKY) = 0.130`), verify no jaw/arm collision with Transfer deck (`z=0.60`) or chassis (`x_base=0.30`).
3. **M3 Pre-check (Critical)**: Look at `generate_robots.py` (`front_leg` at `x=+0.10`, `rear_leg` at `x=-0.24`, driven wheels at `x=+0.12`) vs `Robocon2027.stl` (`L1 0.60 -> 0.75 step (0.30m deep) -> 0.90 L2`, `L1_SHR_S` / `L2` climb geometry). Before we design M3:
   - What exact longitudinal wheel/leg placement (`front_leg`, `mid`, `rear_leg` X coords, stroke >= `0.17 m` -> `-0.34..-0.36`, stowed `<= 0.70 x 0.70 x 0.70`) guarantees statically stable 3-point support over a `0.30 m` tread x `0.15 m` riser stair without hanging drive wheels or violating `<= 1.20 m` active height?
   - For M3 total score maximization in `180 s` (`85` Tower 1 + `L2`/2nd tower + `Mustika`): given TR finishes Tower 1 Transfer at `~140 s`, what exact M3 task scheduling (e.g. Mustika from `140 -> 175 s` overlapping BR L2 climb vs speeding up Tower 1 -> Tower 2 `Earth-first/two-slot Transfer`) yields highest expected championship score cleanly within `180 s`?

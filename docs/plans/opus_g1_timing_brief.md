# Opus Brief — G1 `red_01` Complete Diagnosis: Clean 45 pts, Missed Sky by ~5s (`target <= 174 s`)

Apply Caveman terse style. Inspect `tr_node.cpp`, `br_node.cpp`, `slam_engine.hpp:61`.

## 1. Evidence (`artifacts/g1/red_01`, 180s GUI, RTF=1.0)
- Score: **45 pts** (`transfer=3`, `l1=2`, `sky=0`, `fail=0`, `fr=0`, `vr=0`, `needs_review=false`).
- Zero `5.1.4`, zero `[BR pick guard]`, zero `[TR grip_low]`, zero early `lag_contact`.
- **`BR Sky` retention is rock-solid:** `ext=0.154 <= 0.155`, `jaws=(0.084,0.084)`, **`sky_04` `z` during entire `GOTO_SPOT_BUILD` (`t=165.96..179.98`) dropped ONLY `1.0 mm`** (`1.0091 -> 1.0081 m`, vs `10 mm` limit!).
- Reason `sky=0`: **time ran out `~4-5 s` short of 180 s** (`br` stopped at `t=178.00` by `match_duration - 2.0` at `(-2.29,-1.89,-0.58)` while holding `sky_04`). Need **`Sky <= 174 s` (~10–11 s faster overall)** for clean `6/6`.

## 2. Exact Timing Breakdown (`red_01`)
**TR:**
- `task=0` (`top_stacked`): `0.0 -> 25.96` (pick dock; `lidar_ref` + `lidar_ref2 bias_x=-0.0019`), `25.96 -> 30.80` (close+retract, `ext=0.076`), `30.80 -> 37.72` (ramp bottom `6.92s`), `37.72 -> 45.90` (climb), `45.90 -> 50.34` (`LOWER lj=0.042` + release; note 1 `[TR place slip] late sub=2 dpitch=-0.0097 dyaw=0.0618` during `OPEN`), `50.34 -> 56.04` (descend).
- `task=1` (`bottom`): `56.04 -> 66.72` (pick dock `10.68s`; **`[TR lidar_ref] dyaw=-0.0198`, `[TR lidar_ref2] dyaw=-0.0194`** — matches your `CorrectYaw` note!), `66.72 -> 71.82` (close+retract `ext=0.076`), `71.82 -> 78.04` (ramp bottom `6.22s`), `78.04 -> 86.36` (climb), `86.36 -> 90.14` (`LOWER lj=0.024`), `90.14 -> 95.86` (descend).
- `task=2` (`SKY`): `95.86 -> 115.10` (`19.24s` drive S), `115.10 -> 119.68` (`ext=0.158`), `119.68 -> 143.38` (`23.70s` drive N, `linear_v` cap `0.90`?), `143.38 -> 151.38` (climb), `151.38 -> 154.24` (place Sky; `EV 153.07`).
  - Note: TR `task=0+1` finished Transfer at `90.14s` vs `m59`'s `~81s` (`+9s`); Sky exited Transfer at `154.24s` vs `m59`'s `~142s` (`+12s`).

**BR (`t=154.24 -> 180.0`):**
- Waited idle at Transfer `118.72 -> 154.24` (`35.5s`!).
- `154.24 -> 156.42` (`2.18s`): `OBSERVE` (`EV 153.07`, wait `robot_tr=1` until `154.24`).
- `156.42 -> 160.58` (`4.16s`): approach & `live_dock` (`max_v`? creeping last `1.5s`).
- `160.58 -> 165.82` (`5.24s`): grasp & retract `ext=0.386 -> 0.154` at `0.12 m/s`.
- `165.82 -> 168.60` (`2.78s`): backup `-0.25 m/s` to `x=-2.24`.
- `168.60 -> 178.00` (`9.40s` incomplete!): `GOTO_SPOT_BUILD` spent `5.5s` (`168.6 -> 174.1`) just spinning `-3.14 -> -1.56` at `max_w = 0.30`! Still needed `~5-6s` more to finish `pre_dock -> dock -> PLACE_BLOCK` (`total Sky BR ~29s` vs `~23s` earlier!).

## 3. Questions (Exact code edits to shave `>= 11 s` -> `Sky <= 174 s` cleanly while keeping stability!)
1. **TR Earth `CorrectYaw` (`slam_engine.hpp:61`, `tr_node.cpp`):** Add `CorrectYaw` since `task=1` showed `dyaw = -0.0194` (`> 0.01`), and check `[TR place slip] late sub=2 dyaw=0.0618` (raise `dyaw` thresh `0.060 -> 0.080` or suppress `late sub >= 2` noise?).
2. **TR cycle speedup (`>= 6-8 s` without losing grip stability):** Where are safe seconds in TR `task=0,1,2`? (e.g., `pre_still`/`dock_still` `0.30 -> 0.15..0.20s`? `SKY` drive `linear_v` cap `0.90 -> 1.10`? `GOTO_RAMP_BOTTOM` Earth `w` clamp `0.60 -> 0.75`? `task=0/1` `retract` `0.25 -> 0.35` now that grip is centered & `pick_lift=0.52`? Wait: check `tr_node.cpp` drive speed caps too!).
3. **BR `SKY` cycle speedup (`>= 4-5 s` while keeping `1 mm` drop!):** Check `OBSERVE` (`154.24`), `PICK` (`5.24s`: `ext` retract `0.12 -> 0.15`? backup `-0.25 -> -0.35`?), and `GOTO_SPOT_BUILD` (`SKY max_w 0.30 -> 0.40` with `1.2*dt` ramp, `max_v 0.35 -> 0.45`, or start slow lift `0.32 -> 0.55` during final approach of `!spot_pre_staged_`?).

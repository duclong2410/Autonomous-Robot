# Opus 5.5 High Review & G2/G3 Confirmation Brief

## 1. Frozen-Build G1 Gate Evidence (3 Red + 3 Blue, GUI `DISPLAY=:0`, `RTF=1.0`, `--disable-mustika`, `180s`)

Unit/build status on this frozen tree:
- `colcon test`: 43/43 PASS; `pytest tests/`: 4/4 PASS (prior to frozen G1 batch; no edits since).

All 6 consecutive runs on the same frozen Release build (`artifacts/g1/{red_12,red_13,red_14,blue_03,blue_04,blue_05}`) passed `verify_match.py` with `85 pts`, `transfer=3`, `l1=3`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, `needs_review=false`, `0` `[TR place slip]`:

| Run | T1 / E1 (s) | T2 / E2 (s) | T3 / Sky (s) | TR `lower_stop` | BR `lower_stop` | Notable Warnings / Logs |
|---|---|---|---|---|---|---|
| `red_12` | 45.79 / 71.55 | 83.65 / 110.85 | 144.33 / **173.29** | t0,t1,t2: `floor` (`0.024,0.024,-0.017`) | l0 `stall(0.081)`, l1 `0.403`, l2 `0.690` | Clean; `t0,t1 bias_x=0.0039,0.0022`; `t3 bias_x=0.0107` |
| `red_13` | 46.15 / 72.10 | 84.86 / 111.59 | 145.76 / **174.05** | t0,t1,t2: `floor` (`0.024,0.023,-0.017`) | l0 `0.054`, l1 `0.405`, l2 `0.689` | Clean; `t0,t1 bias_x=-0.0000,-0.0017`; `t3 bias_x=0.0121` |
| `red_14` | 45.54 / 71.28 | 80.87 / 110.15 | 144.15 / **173.07** | t0 `lag_contact(0.239)`, t1 `lag_contact(0.089)`, t2 `lag_contact(0.001)` | l0 `0.055`, l1 `0.405`, l2 `0.689` | `[TR grip_low] task=0 off=0.193`; `[BR pick guard] y=-1.575 vs clamp=-1.515 (trip=1,2)`; `t1 bias_x=0.0127` |
| `blue_03` | 45.59 / 71.63 | 83.55 / 110.64 | 144.55 / **171.74** | t0,t1 `floor(0.024,0.023)`, t2 `lag_contact(0.022)` | l0 `0.055`, l1 `0.405`, l2 `0.689` | Clean; `t0..t3 bias_x=-0.0030,-0.0089,-0.0069` |
| `blue_04` | 46.08 / 72.22 | 84.17 / 110.64 | 144.85 / **173.64** | t0,t1,t2: `floor` (`0.024,0.024,-0.018`) | l0 `0.054`, l1 `0.399`, l2 `0.689` | Clean; `t1 bias_x=-0.0114`, `t3 bias_x=-0.0102` |
| `blue_05` | 45.63 / 71.96 | 87.43 / 114.01 | 148.14 / **176.79** | t0,t1,t2: `floor` (`0.024,0.024,-0.017`) | l0 `0.054`, l1 `0.405`, l2 `0.689` | Clean; `t1 bias_x=-0.0136`, `t3 bias_x=-0.0083` |

## 2. Current Code Deltas (vs `HEAD`)
- `src/robocon_slam/`: added `SlamEngine::CorrectYaw(double yaw)` (`slam_engine.hpp:65`, `slam_engine.cpp:170-174`).
- `src/robocon_nav/`: added `LocalNavigator::SetLoadedSpeed(double v)` (`planner_nav.hpp:108`).
- `src/robocon_mission/src/tr_node.cpp`:
  - `MeasureEarthFace` uses `p.yaw - d`; `top_stacked` Earth uses `pick_lift = 0.58`; `GOTO_RAMP_BOTTOM` sets loaded speed (`0.95` Sky / `0.80` Earth) and `ALIGN_RAMP` shortcut + smooth lift/decel + `w_cap` slew.
  - `LOWER` keeps `slow_thresh = 0.22` (Earth), `0.10 s` velocity sample window, `lag_contact > 0.014` (`place_lj_vel_ > -0.025`).
- `src/robocon_mission/src/br_node.cpp`:
  - `PICK_TRANSFER_BLOCK`: `lift_z = 0.08` while `!pick_docked_` (clears 5 cm L1 curb), Sky `ext_off = 0.38` (Earth `0.32`), fallback `0.33`, Sky retract `0.14`, backup `-0.35`, Sky `backup_x_thresh = 1.75` (`timeout = 4.2`).
  - `GOTO_SPOT_BUILD` & `PLACE_BLOCK`: `NavigateTo(pre_dock)` with `sky_aim_first`, `pre_off = 0.88 / sqrt(2)`, `max_v/w = 0.45`, pre-raise Sky `lift_z = 0.62`, `dock_v = 0.20`, Sky `ext_rate = 0.22`, `down_rate = 0.10`.
- `scripts/generate_official_world.py`, `scripts/run_match.py`, `scripts/check_stack_trial.py`: G2/G3 trial flags & verifier already implemented.

## 3. Questions for Opus (Concise Answers Requested)
1. **G1 Gate Verdict:** Does this 6/6 frozen-build result (`85 pts`, `fail=0`) pass G1, or should we fix `[TR grip_low] task=0 off=0.193` (`red_14` `lag_contact` at `lj=0.239` when `top_stacked`) / `blue_05` `176.79s` before starting G2?
2. **G2/G3 Spec Verification (`docs/plans/opus_g2_g3_specs.md`):** Confirm all parameter/line interactions with the current `tr_node.cpp` and `br_node.cpp` (in particular: `kStackExt = 0.16` per `opus_g1_blue01_report.md:101`, interaction with `re_anchor` / `ALIGN_RAMP` / `GOTO_RAMP_BOTTOM` speed & slew, and `br_node.cpp` `lift_z = 0.08` pre-dock + ramp/accel filter). Give exact diffs/adjustments if anything in `opus_g2_g3_specs.md` needs updating before we code G2 (`stack_mode` TR).

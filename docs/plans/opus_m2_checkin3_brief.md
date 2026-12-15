# Request for Claude Opus 5.5 (High Effort): M1+M2 Independent Verification & M3 Design Check-in #3

**ROLE & CONSTRAINTS**:
- You are **Planner & Independent Reviewer (Claude Opus 5.5, High effort)**.
- **READ-ONLY on product code**: Do NOT edit any source/build files (`src/`, `scripts/`, `sim/`, `config/`, `tests/`). Return your structured review & recommendations in `worker_done` (or plain response if direct).
- Quote exact file paths, line numbers, symbols, and observed test numbers you inspect. Wait for no approval prompts if possible—only use read/grep/glob/cat commands.

## 1. Current Frozen Build & Evidence to Verify (`HEAD e1065508`, working tree diff hash `18e21c004130ce3541fe66bc830c7398a4b6252af0367a867e10f1d1493f6853`)
Recent commits/edits on top of previous checkin #2:
- `src/robocon_vision/src/vision_pipeline.cpp` (L297-300): increased `RejectDeckAndCurbPixels` clearance for `mask_yellow` from `0.035` -> `0.060` so Transfer deck tan/yellow curb bleed (`z <= 0.658m`) doesn't merge with Sky cube (`z=0.60..0.80m`).
- `src/robocon_vision/test/test_robocon_vision.cpp`: added `RejectsElevatedTransferCurbBleedUpTo655mmAdjacentToSky` and fixed `T_wc` var typo in `RejectsNeighborSkyRowAndDetectsTargetUnderSlamDrift`.

### Verification Executed on This Exact Build:
1. `colcon test` & `pytest`: **43/43 C++ tests PASS** (`robocon_vision` 10/10, `robocon_control` 5/5, `robocon_core` 4/4, `robocon_judge` 7/7, `robocon_mission` 2/2, `robocon_nav` 4/4, `robocon_slam` 4/4) + **4/4 pytest PASS**.
2. Official 180s `--rtf 1.0 --target-towers 1 --disable-mustika` suite (artifact directories under `/tmp/m2_*_official_*.json/`):
   - **Red 60 (GUI `DISPLAY=:0`)**: **85 pts**, `transfer_deliveries=3` (`42.82s`, `78.85s`, `142.57s`), `l1_blocks_placed=3` (`67.93s`, `103.20s`, `170.87s`), `sky_blocks_on_top=1`, `failure_count=0`, `forced_retry_count=0`, `voluntary_retry_count=0`, `needs_review=false`.
   - **Red 61 (headless)**: **85 pts**, 3 deliveries, 3 L1, 1 Sky on top, `0` fail/retry, `needs_review=false`.
   - **Red 62 (headless)**: **0 pts** (`failure_count=0`, `needs_review=true` tie-break 9.3.5). TR failed `task=0` grasp twice at `pose=(-3.691, 3.953, 1.573)` (`jaws=(0.096,0.096)`) and stopped.
   - **Blue 17 (headless)**: **85 pts**, 3/3/1, `0` fail/retry, `needs_review=false`.
   - **Blue 18 (headless)**: **85 pts**, 3/3/1, `0` fail/retry, `needs_review=false`.
   - **Blue 19 (headless)**: **85 pts**, 3/3/1, `0` fail/retry, `needs_review=false`.

## 2. Diagnostic Evidence on `Red 62` Failure (`/tmp/m2_red_official_62.json/tr_node.log`)
Inspect `/tmp/m2_red_official_62.json/tr_node.log`, `src/robocon_mission/src/tr_node.cpp` (L160-386), `src/robocon_nav/src/planner_nav.cpp` (L455-584), and `src/robocon_mission/src/mission_base.cpp` (L276-340):
- From `t=6.0s` TR drove North (`yaw ~ 1.49..1.57`).
- At `t=15.82..18.82s` near `slam=(-4.51, 2.91, 0.51)`:
  - `t=15.82`: `slam=(-4.51,2.91,0.51) odom=(-4.50,2.87,0.56) vw=(0.48,-0.82) gz=-1.04 cmd=(0.47,1.19)`
  - `t=17.32`: `slam=(-4.16,3.03,0.26) odom=(-4.08,3.35,2.14) vw=(0.43,1.60) gz=0.17 cmd=(0.42,1.60)`
  - `t=18.82`: `slam=(-3.89,3.14,0.69) odom=(-4.42,3.63,-2.61) vw=(0.00,0.90) gz=0.90 cmd=(0.00,0.90)`
- By `t=21.82..24.82`, TR arrived near `pre_dock`: `slam=(-3.71, 3.35, 1.57)`, `odom=(-4.63, 3.46, -1.70)`, `vw=(0,0) cmd=(0,0)`.
- **Zero `[TR lidar_ref]` printed!** Why? Either `pre_docked_` was false OR `earth_ref_valid_` check (`tr_node.cpp:214-273`, checking `elapsed < 26.0` where `elapsed` starts at phase entry `t=0`, plus `std::abs(cur_p.x - job.obj_world.x()) < 0.30` and cluster bounds) didn't fire before `elapsed >= 26.0`, so `elapsed > 28.0` bypassed `lidar_ref` and TR docked blindly at `(-3.691, 3.953)` (`8.5 cm` West of normal `-3.606`) — missing the cube twice (`t=31.36` & `t=64.30`).

## 3. Questions & Review Items Needed in Your Response

1. **Effort Verification**: Confirm your active effort level (must be High).
2. **M1 & M2 Verdict**:
   - Can M1 (Official arena, valid sensors, zero GT leaks, GUI `DISPLAY=:0` verified) pass?
   - For M2 (`3/3 Blue 85/0`, `2/3 Red 85/0 + 1/3 Red 0`), confirm M2 is **FAIL (blocked by `red 62`)**, verify our root-cause diagnosis of `red 62` by inspecting `tr_node.log` / `tr_node.cpp` / `planner_nav.cpp` / `slam_engine.cpp`, and prescribe the **exact minimal surgical fix** (e.g., why did `t=15.8..18.8` spin/wheel-slip, why did `lidar_ref` never fire at `t=23.3..26.0`, should `elapsed` timer start after `pre_docked_` or should `lidar_ref` run independently of `pre_docked_`, should yaw recovery/re-localization trigger if `earth_ref_valid_` fails or `pose.x` isn't aligned to the cube center?).
3. **Batch M3 Strategy & Design Plan** (based on `src/robocon_judge/src/judge_engine.cpp:430-630`, `src/robocon_core/src/field_spec.cpp:24-100`, `scripts/generate_robots.py`, and observed Red 60 event times: `E1=42.8s, E2=78.9s, Sky=142.6s -> Tower1=170.9s`):
   - **Speedups (M3a)**: Switching TR to **Sky-first** + **2-lane Transfer** (`Sky` south on spawn exit -> far lane `x=-3.70`, `Earth #1/#2` north near lane `x=-3.30`) looks like it saves ~35-45s on Tower 1 (finishing TR deliveries ~`90-95s` instead of `142.6s`). Please verify trajectory/Transfer-collision safety and estimate time margin left in `180s`.
   - **Best Championship Path (M3b/c)**: Compare **Path A** (`L1_RED_S` + `L1_SHR_S` -> Mandate `+170 pts`, then BR climbs L2 for `Mustika` = **`420 pts` total**) vs **Path B** (`L1_RED_S` + `L2_SW` -> Mandate `+240 pts`, then `Mustika` = **`490 pts`**) vs **Path C** (`L1_RED_S` + half/partial or `L1_SHR_S` + defense) under a realistic `180s` budget (`TR` speed limits, `BR` cycle ~`24-28s`/block, `L2` climb duration). Which yields the highest **expected tournament win probability** and zero forced retries?
   - **BR L2 Climb Redesign Review**: Evaluate the 3-support leg layout (`driven wheels +0.28`, `front_leg +0.10 stroke >= 0.34`, `mid_leg -0.06 stroke >= 0.20`, `rear_leg -0.24 stroke >= 0.36`, `height <= 0.70` stowed / `<= 1.20` active) against real `Robocon2027.stl` L2 stair (`x in [-1.795, -1.495], |y| <= 0.50, z=0.75 -> 0.90`), plus adding the `z=0.75` step to `FieldSpec`. Identify exact geometric/CM/stowed-height pitfalls before we modify `scripts/generate_robots.py`.

# Request for Claude Opus 5.5 (High Effort): M2 Frozen 6-Run Diagnosis & Root-Cause Prescription (Check-in #4)

**ROLE & CONSTRAINTS**:
- You are **Planner & Independent Reviewer (Claude Opus 5.5, High effort)**.
- **READ-ONLY on product code**: Do NOT modify any source/build files (`src/`, `scripts/`, `sim/`, `config/`, `tests/`). Quote exact file paths, line numbers, symbols, and observed numbers you inspect.
- Pre-extracted trace trajectories for all 3 anomalies are in `docs/plans/opus_m2_checkin4_evidence.txt` (222 lines) so you can `Read` them directly without any chained bash calls! Logs are in `/tmp/m2_{red,blue}_official_*.json/{tr_node,br_node,events.jsonl,score.json}`.

## 1. Current Frozen Build (`HEAD e1065508`, working tree diff hash `7595f94296212d2d3d2d1813d520a6027c0d8dd74c6390001312e0ad60330876`)
Changes since Check-in #3:
- `scripts/run_match.py`: synchronized Gazebo unpause (`pause: false` after nodes/bridges up).
- `src/robocon_mission/src/tr_node.cpp`: `7.5s` start yield, widened `lidar_ref` cluster window with boundary-clip rejection, `bias_x < 0.38` + `CorrectPoseXY`, `pre_dock_t_`.
- `src/robocon_control/include/robocon_control/robot_controller.hpp` & `src/robocon_mission/src/br_node.cpp`: `BrEarthJawStroke() = 0.092` (with `act_t > 1.50` lift delay), `BrSkyJawStroke() = 0.130`, `open_jaw = 0.015`, `jaw_rate = 0.25`, `SKY` retract-wait filter in `OBSERVE_TRANSFER`.

### Full 6-Run Frozen Suite Results (`--rtf 1.0 --seconds 180 --target-towers 1 --disable-mustika`):
- **Red 66 (GUI `DISPLAY=:0`)**: **85 pts**, `0` fail/retry, `needs_review=false`. Min TR–BR dist `[10,25]` = **1.042m**, `[TR lidar_ref] bias_x = -0.002 / -0.001`.
- **Red 67 (headless)**: **85 pts**, `0` fail/retry, `needs_review=false`.
- **Red 68 (headless)**: **85 pts**, **`forced_retry_count=2`**, `needs_review=true` (`Rule 6.6.1` at `102.39s` and `106.93s` during `earth2` placement — NO `[BR lower_stop]` logged on `layer=1`).
- **Blue 20 (headless)**: **85 pts**, `0` fail/retry, `needs_review=false`.
- **Blue 21 (headless)**: **25 pts**, **`failure_count=1`** (`Rule 5.1.4` floor drop at `108.70s`; `[BR vision]` saw `earth_blue_01` at `raw=(3.288, -0.908)` while `BR` `dock.y` clamped to `-1.12` -> `21 cm` lateral Y miss knocked block off Transfer!).
- **Blue 22 (headless)**: **45 pts**, **`forced_retry_count=1`**, `needs_review=true` (`sky_06` placed at `172.04s`, then `Rule 6.6.1` at `173.72s` — NO `[BR lower_stop]` logged on `layer=2`, and trace shows `s` dragged backward from `(2.664,-2.524)` to `(2.45,-2.31)` at `t=173.48..175.48`).

## 2. Specific Questions for Check-in #4
Inspect `docs/plans/opus_m2_checkin4_evidence.txt`, `src/robocon_mission/src/tr_node.cpp` (`PLACE_RELEASE` L540-670), `src/robocon_mission/src/br_node.cpp` (`OBSERVE_TRANSFER` L270-325, `PICK_TRANSFER_BLOCK` L354-470, `PLACE_BLOCK` L582-705), `src/robocon_control/include/robocon_control/robot_controller.hpp` (`LowerStallTracker`), and `scripts/generate_robots.py`:

1. **Red 68 (`layer=1` push/displacement, `Rule 6.6.1` at `t=102.39s`)**: Why did `e1` land at `(-2.614, -2.700)` (`~9 cm` South of `(-2.615, -2.615)`) while `e2` hovered/lowered at `(-2.404, -2.590) -> (-2.538, -2.646)` and pushed `e1` West to `(-2.711, -2.715)`? Why wasn't `[BR lower_stop]` triggered on `layer=1`, AND why did `e1` land at `-2.700` Y vs `spot_targets_[0].y = -2.615`?
2. **Blue 21 (`raw.y = -0.908` near North Transfer lip)**: Why did `TR` place `earth_blue_01` at `y ~ -0.91` (`TR` `t=75.86`: `pose=(3.49, -0.97)` — wait, did `TR`'s `place_stop_y_`, `place_ext`, OR `TR` retracting jaws bump `e2` North, OR did `BR` miss-detect/knock it because `dock.y` was clamped `[-1.49, -1.12]`)? Check `docs/plans/opus_m2_checkin4_evidence.txt` lines 1-45 and `/tmp/m2_blue_official_21.json/{tr_node,br_node}.log`!
3. **Blue 22 (`sky_06` dragged off `earth2` at `t=173.48s` during `RAISE_CLEAR`/`RETRACT_BACKUP`)**: Look at `docs/plans/opus_m2_checkin4_evidence.txt` lines 170-222 (`s.z = 1.439` at `172.08..173.28` -> `s` pulled back toward `(2.20, -2.03)` at `173.48..175.48`). Check exact kinematics of `wrist_link`, `extend_link`, `left_jaw`/`right_jaw` when `wrist_roll = -1.5708` (`generate_robots.py` L545-618) vs `RAISE_CLEAR` (`clear_actual = 0.81` vs `sky` top `1.500 m`) and `OPEN_WAIT` (`lift` hold vs jaw clearance)!
4. **Minimal Surgical Fix Set & M2 Verdict**: Confirm **M2 is FAIL** (`2/3` clean Red + `1/3` clean Blue), and give the exact minimal surgical fix list for all 3 issues so `3/3 Red + 3/3 Blue` pass `85/0/0/false` deterministically before moving to M3a/Path C.

# Check-in #9 Brief — Root-Cause Stabilization & Max-Score Path (Red + Blue)

## Timestamp
- Previous check-in (#8): 03:01 UTC (`docs/plans/opus_m2_checkin8_review.md`)
- Current check-in (#9): ~03:08 UTC (`claude-opus-5-5`, `--effort high`, read-only)
- Direct user request: Ask Opus for the root-cause solution to stabilize BOTH Red and Blue reliably and lock the optimal path to maximum valid score.

## Observed Evidence from Red 90 & Blue 33 (prior to F1-F4 patch)
1. **Red 90 (`score=45, fail=0, fr=0, vr=0, rev=False`)**:
   - Transfer pick worked on all 3 blocks (`fresh=1, redock=0, ok=1` all 3 layers).
   - On `layer=2` (`sky_04`), `[BR place_ext] target=(-2.652,-2.637) d_center=0.726 ext=0.460`.
   - `trace.jsonl` shows `sky_04` stopped descending at `z=1.434..1.436 m` (`earth2` top = `1.300 m`, corner-down diagonal `0.10*sqrt(2)=0.141 -> 1.441 m`) for 1.0s (`t=175.36..176.36`) before jaws opened at `t=176.22`, then settled at `z=1.400 m` with `ClassifySkyTopFace == SPLIT` (`neutral`, losing `+40` pts).
   - Compare `Red 87` (`85 pts`): `sky_04` reached `z=1.412 -> 1.399 m` cleanly. Root cause: at `BrSkyJawStroke=0.125` + `1.0 rad/s` wrist pitch + `0.28 m/s` `ext=0.460` deceleration, `sky_04` (`inertia=0.01225`) lagged ~45 deg inside the jaws during `-90 deg` pitch.
2. **Blue 33 (`score=25, fail=1, fr=0, vr=0, rev=False`)**:
   - `blue_tr` dropped `earth_blue_01` at GT `y=-1.540` (SLAM saw `-1.577`), triggering `[BR pick guard]` clamp `-1.530` -> `live_dock rel=(0.673, -0.061)`.
   - Exactly as Opus #8 F1 predicted (`gap=0.454` -> `0.052 m` side clearance), `|ey|=0.061 > 0.048` hit the jaw on `EXTEND` and pushed `earth_blue_01` off Transfer (`FAILURE`).

## Changes Just Applied (currently compiling in Release)
1. `src/robocon_control/include/robocon_control/robot_controller.hpp:111`: `BrSkyJawStroke() = 0.134` (~59 N/side with slow `0.12/s` close).
2. `src/robocon_mission/src/tr_node.cpp:609`: `place_ext = std::clamp(place_stop_y_ + 1.425 - 0.300, 0.15, 0.19)` (shifts Earth deliveries ~4 cm north away from `-1.53` clamp while keeping >=1 cm bumper clearance).
3. `src/robocon_mission/src/br_node.cpp`:
   - Implemented Opus #8 `F1–F4`: `need_sweep <= 0.048`, lift gated on `pick_jaw_done_t_ + 0.10`, `MeasureFrontFace width <= 0.40`, `|delta| <= 0.20`, `dock.y = clamp(base_dock_y + delta.y(), -1.515, -1.085)`, unified `half_off = 0.175`, `[BR pick oob]` warn.
   - Added `y_clamped` world-frame yaw aim (`±0.08 rad` toward `pick_live_xy_` when `|pick_live.y - dock.y| > 0.035`) to pull remaining clamp offset below `0.048 m` cleanly without corner collision against `-1.80` barrier.
   - Slowed `layer=2` `wrist_roll` to `0.70 rad/s` and `EXTEND` to `0.18 m/s` to stop `sky_04` pitch lag.

## Questions for Opus 5.5 High
1. Audit these newly applied edits in `robot_controller.hpp`, `tr_node.cpp`, and `br_node.cpp` for BOTH Red and Blue: is `BrSkyJawStroke=0.134` + `0.70 rad/s` + `0.18 m/s` + `TR place_ext=-1.425` + `y_clamped` yaw aim sound, or is there any subtle physics/SDF collision/timing flaw left before running `Red 91 + Blue 34` and the frozen `3+3` M2 matrix?
2. Lock the concrete championship roadmap for **both Red and Blue maximum reliable score** within 180s (after M2 `3+3` passes): evaluate exact cycle budget and failure-proof sequence from M2 (`85`) -> M3 (`Path C`: Tower 1 + `L1_RED_N`/`L1_BLU_N`, `110–125+ pts`) -> Shared Tower / L2 / Mustika (`355+ pts`? feasible vs risk within 180s at `max_step_size=0.01`?). Give clear go/no-go verdict on the current patch.

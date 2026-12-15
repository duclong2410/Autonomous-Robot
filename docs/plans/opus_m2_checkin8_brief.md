# Check-in #8 Brief (M2 Verification Fix + M3 Path C Pre-Check)

## Timestamp & Cadence
- Check-in #7 completed: 02:29 UTC (`docs/plans/opus_m2_checkin7_review.md`)
- Check-in #8 initiated: ~02:56 UTC (`<= 40 min` mandatory cadence)
- Model/Effort: `claude-opus-5-5`, `--effort high`, read-only (`Read,Grep,Glob`)

## Root Causes Diagnosed from Red 89 (45 pts, fr=1) & Blue 32 (15 pts, fail=1)
1. `MeasureFrontFace` in `src/robocon_mission/src/br_node.cpp`:
   - Rejected `width > 0.42` (diagonal of rotated `0.35m` Earth cube is `0.495m`).
   - Filtered LiDAR window around initial SLAM `exp_y_rel` instead of live-updated `pick_live_xy_` and rejected `(*rel - exp_rel).norm() >= 0.25`, dropping high-drift retries (`fresh=0, n=0` on `Blue 32`).
2. Clamp vs Redock & Sweep Deadband (`Red 89` `layer=1` south-of-clamp block `y=-1.611`):
   - `pick_redock_` triggered `redock=2` on `std::abs(pick_rel_.y()) > 0.06` even though `dock.y` was clamped at `-1.53` (`+0.067m` offset impossible to reduce further by driving).
   - `need_sweep` capped at `<= 0.060` skipped sweeping the `0.067m` offset block.

## Fix Implemented & Verified by Build + Unit Tests
In `src/robocon_mission/src/br_node.cpp`:
- `MeasureFrontFace`: widened Y window `< 0.40` (was `0.30`) and width upper bound `<= 0.52` (was `0.42`).
- `PICK_TRANSFER_BLOCK`: `tgt_w = (pick_live_n_ >= 3) ? pick_live_xy_ : detected_pick_xy_`; widened live innovation gate to `< 0.40` (was `0.25`); clamped `dock.y = std::clamp(pick_live_xy_.y(), -1.53, -1.07)`.
- `redock` & `need_sweep`: skipped Y-redock trigger when `y_clamped` (`pick_guard_sweep_active_ || dock.y <= -1.529 || dock.y >= -1.071`), and raised `need_sweep` upper bound to `<= 0.095`.
- Clean Release build (`7/7` packages) + `43/43` C++ tests + `4/4` pytest PASS.
- `Red 90` & `Blue 33` GUI runs (`180s @ rtf=1.0`, `DISPLAY=:0`) launching concurrently with this review.

## Pre-Check Requested for M3 (`Path C` — Champion 110–125+ pts)
Once M2 `3/3 Red + 3/3 Blue` freezes and passes, M3 changes will target:
1. `src/robocon_mission/src/tr_node.cpp` (`tasks_`): Switch `TR` to Sky-first (`SKY1(-0.40,-4.25)` first, then Earth storage + `SKY2(-0.40,-3.85)` + extra Earths). Check if `TR` needs initial yield/timing tweaks vs `BR`.
2. `src/robocon_mission/src/br_node.cpp`: Stage `SKY1` near L1 at `(TeamX(-2.72), -1.95)` (check exact clearances against L1 walls, `L1_RED_S`/`L1_BLU_S` `spot_targets_[0]`, and BR footprint), build `Earth1 + Earth2` on Tower 1, pick staged `SKY1` onto `layer=2`, then add blocks on exclusive `L1_RED_N`/`L1_BLU_N` with clock guard `t <= 176s - p95 - 3s`.

## Review Questions for Opus 5.5 High
1. Audit the `br_node.cpp` (`L91-127, 477-615`) fix for Red/Blue symmetry, edge cases in `y_clamped` / `need_sweep <= 0.095`, and Sky `BrSkyJawStroke=0.125` + `wrist_roll` timing before running the `3/3 Red + 3/3 Blue` frozen M2 certification matrix.
2. Pre-check the M3 `Path C` plan against `field_spec.cpp`, `tr_node.cpp`, and `br_node.cpp`: identify any collision/timing/staging pitfalls at `(TeamX(-2.72), -1.95)` or `L1_RED_N`/`L1_BLU_N` before we edit M3.

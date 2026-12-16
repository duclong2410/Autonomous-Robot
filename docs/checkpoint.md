# Project Checkpoint — ABU Robocon 2027 Autonomous Robot

**Timestamp:** 2026-12-16 15:23 ICT (`branch robot-development`, paused for rest)  
**Workflow Role Assignment (Updated 2026-12-16):**
- **Technical Lead / Planner / Reviewer:** GPT-6.3 Astra High (`codex`, `gpt-6.3-astra`, effort `high`, read-only on product code; active Orca terminal `term_9ca6f019-f5c2-4d1f-b518-58f28b8f2ade`, `$caveman` enabled)
- **Coordinator & Sole Implementer/Tester:** Antigravity
- **Claude Opus 5.5 High:** Standby fallback (`term_efce0ede-3f1f-426f-957e-ecb36a03f60b`)
- **Sol:** Disabled
- **M4 (Instructor Simulation Server):** Postponed until explicitly requested

## 1. Completed & Verified Baseline
- **G1–G4 Approved:** G4 `B-S2` passed 6 consecutive matches (3 Red + 3 Blue @ 125 pts, `0` failures/forced retries).
- **Rulebook V1.1 Audit Completed:** Saved in [docs/rulebook_compliance.md](rulebook_compliance.md) and [docs/competition_strategy_rules.md](competition_strategy_rules.md) (§4 synced to `C2`, `C4`, `M3-0` `5+5` exit gate, `M3-1` order).
- **Handover to GPT-6.3 Astra High Completed:**
  - Archived Opus's prior M3-0/M3-1 decisions in [docs/plans/opus_m3_0_m3_1_decisions.md](plans/opus_m3_0_m3_1_decisions.md).
  - Astra reviewed `red_13` ([docs/plans/astra_m3_0_red_13_review.md](plans/astra_m3_0_red_13_review.md)), caught BR's false pickup, and guided the 5 `red_14` engineering fixes.
- **Implemented `red_14` Engineering Fixes:**
  1. `NavLimits::v_empty` restored to `0.95` with `LocalNavigator::SetEmptySpeed(v)` (`1.10` only for TR stack `v11` Sky empty approach); TR `eff_yield` restored to `5.5s`; symmetric ramp padding for Red/Blue (`planner_nav.hpp/.cpp`, `tr_node.cpp`).
  2. TR Sky `pivot_x` mirror compensation (`pre_dock.x - TeamX(0.120) + TeamX(0.036)`), stationary 2-frame RGB-D lock (`rgb_stamp`/`depth_stamp` skew `<=0.03s`, age `<=0.15s`), no blind close timeout, scan-time interpolated outer Transfer wall X anchor (`TeamX(-3.9954)`) (`mission_fsm.hpp`, `mission_base.cpp`, `tr_node.cpp`).
  3. BR actual Sky acquisition in `PICK_TRANSFER_BLOCK` (`<=0.020 m` lat / `|fwd-0.68|<=0.030 m`, preload without `act_t` bypasses, `lift>=0.240`, jaw band `[0.180, 0.218]` for `0.10s`, `VisionPipeline::SampleBaseYellowBox` lift witness, resting veto) (`vision_pipeline.hpp/.cpp`, `br_node.cpp`).
  4. BR Sky `RelocalizeFromL2Walls` scan-time interpolated rewrite (`<=0.04s` bracket, age `<=0.12s`, motion-gated, 2-scan agreement, independent X/Y latches) (`mission_base.cpp`, `br_node.cpp`).
  5. BR Sky `GOTO_SPOT_BUILD` local axle-coordinate `P`/`G` branch + obstacle fallback + transit lift/wrist prep + decoupled `2.8s` extension watchdog (`br_node.cpp`).

## 2. Build, Unit Tests & Geometry/Compliance Checks (Current Code)
- **Colcon build:** `robocon_nav`, `robocon_vision`, `robocon_mission` built cleanly (`0` new compiler warnings).
- **C++ unit tests (`colcon test` across all 6 packages):** **44/44 PASS** (`0` errors, `0` failures, `0` skipped).
- **Pytest (`pytest tests/`):** **4/4 PASS**.
- **FK & Arena/Block Checks:**
  - Parent-tree BR FK (`upper_jaw` on `extend_link`, `lift<=0.605`): max height **`1.175 m <= 1.18 m`**.
  - World SDFs (`red_14` vs `red_15` identical): 40 Earth (`0.35 m`, `0.60 kg`), 12 Sky (`0.20 m`, `0.22 kg`), `sim/worlds/robocon2027_arena.sdf` & `sim/models/robocon2027_field/` untouched.

## 3. Latest Simulation Runs & Astra's Completed `red_15` Diagnosis
- **`step4_v11_red_14`** (`/tmp/m3_0_red_14/`, 180s GUI Red `v11 yellow`): **PASS — 125 pts** (`fail=fr=vr=0, needs_review=false`, `[TR sky_ref] ex=0.096 ey=0.009`, `0` repivot, `8.1` @ `140.31s`, `[BR grasp] wit=11 veto=0`, `3.5.6/8.2` **`team="red"` @ `165.19s`**).
- **`step4_v11_red_15`** (`/tmp/m3_0_red_15/`, 180s GUI Red `v11 yellow`): **HOLD — 85 pts** (`sky_10` placed on `L1_RED_S` @ `164.670s` as `team="neutral"`).
- **Astra High Root-Cause Diagnosis Completed ([docs/plans/astra_m3_0_red_15_review.md](plans/astra_m3_0_red_15_review.md)):**
  - **Root defects in TR Sky pickup (`tr_node.cpp` lines 849–881 & 930–979):**
    1) `PICK_LIFT_CHECK` (`max(0.14, last_cmd_.extend_x - 0.20*dt)`) snapped `extend_x` outward **`40 mm` in 1 tick (`0.100 -> 0.140`)** and its completion check `ext <= 0.16` passed BEFORE any motion!
    2) `red_15` lost `58 mm` carry height before Transfer lowering (first `8 mm` during pickup before wrist yaw, `38.4 mm` on flat return leg), arrived `-31.1 mm` left / `382.5 mm` height, hit `[TR lower_stop] reason=lag_contact lj=+0.065`, then pivoted over Transfer edge along exact `0.100*sqrt(2) = 0.141421 m` arc (`±0.61 mm`) onto an adjacent face before BR pitched `-π/2`, producing `neutral` top (`|s| < 0.90`).
  - **Approved Fix Instructions Ready to Implement Next Session:**
    1) `tr_node.cpp` `PICK_CLOSE` (`stack_mode_ && sky_layout_=="v11" && SKY`): target `0.110 m` extension @ `0.22 m/s`, wait `|ext-0.110|<=0.005, lift<=0`, base still, ramp strokes `0.025 -> 0.130` @ `0.12 m/s`, hold `>=0.12 s`, 3 fresh joint samples spanning `>=0.10 s` with gap `0.370-L-R` in `[0.180, 0.220]` and `|L-R|<=0.010`, ground retry if not closed by `2.3s`.
    2) `tr_node.cpp` `PICK_LIFT_CHECK`: hold `0.110 m` ext while lifting to `0.360` @ `0.42 m/s`; once actual `lift >= 0.285` and cmd=`0.360`, smoothly slew `ext -> 0.140` @ `0.10 m/s` (`h = clamp(dt, 0, 0.04)`), require `|ext-0.140|<=0.005, lift>=0.285, |wrist|<=0.04` + grip checks for 3 fresh samples (`>=0.10s`) before 0.10s departure hold; `2.3s` lift watchdog stops safely aloft instead of timing out into retract/open.
    3) `mission_fsm.hpp` / `mission_base.cpp` joint timestamp/sequence tracking (max age `0.12 s`) + `PLACE_RELEASE::EXTEND` 3-sample readiness + diagnostic stop if `lower_stop > +0.010 m` during supervised verification + unit tests for slews/gaps/stamps + passive `/world/robocon2027/pose/info` quaternion observer script for supervised trial.

## 4. Modified / Added Files
- `src/robocon_nav/...`, `src/robocon_vision/...`, `src/robocon_mission/...`, `docs/checkpoint.md`, `docs/competition_strategy_rules.md`, `docs/plans/astra_{handover_brief,m3_0_red_13_review,red15_followup,m3_0_red_15_review}.md`, `docs/plans/opus_{m3_0_m3_1_decisions,m3_0_resume_brief}.md`.

## 5. Exact Next Action On Resume
1. Check `pgrep -af "[g]z"` (must be empty) and verify Astra `term_9ca6f019-f5c2-4d1f-b518-58f28b8f2ade` has `$caveman` active (`High` effort).
2. Implement Astra's 3-part TR Sky pickup/carry & joint-stamp readiness fix from [docs/plans/astra_m3_0_red_15_review.md](plans/astra_m3_0_red_15_review.md), add the required unit tests + passive orientation diagnostic observer, rebuild, and re-run `colcon test` + `pytest`.
3. Run a supervised diagnostic run (`Sky` quaternion check: flat `z=0.700`, `<20 mm` horizontal rest drift, own-axis dot `>=0.95` west Red / east Blue on Transfer, `>=0.90` up through buzzer).
4. Restart and pass the full `M3-0` Exit Gate (`5 Red + 5 Blue` 180s GUI `v11 yellow`, `1x competition_ws Red`, `1x G1 stack_mode=false Red`) -> Astra `M3-0 PASS`.
5. Continue sequentially per roadmap: **`M3-1`** (`C10` -> `I-SKY` -> `C2b` Flip) -> **`M3-2`** (`S-170`) -> **`M3-3`** (`A7-b` + Mustika `S-170M`/`S-420`) -> **`M5`** (`2v2` scrimmages & Final Independent Astra PASS). Keep **M4** postponed.

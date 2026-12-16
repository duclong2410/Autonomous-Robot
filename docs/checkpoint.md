# Project Checkpoint — ABU Robocon 2027 Autonomous Robot

**Timestamp:** 2026-12-16 15:18 ICT (`branch robot-development`, paused for rest)  
**Workflow Role Assignment (Updated 2026-12-16):**
- **Technical Lead / Planner / Reviewer:** GPT-6.3 Astra High (`codex`, `gpt-6.3-astra`, effort `high`, read-only on product code; active Orca terminal `term_9ca6f019-f5c2-4d1f-b518-58f28b8f2ade`)
- **Coordinator & Sole Implementer/Tester:** Antigravity
- **Claude Opus 5.5 High:** Standby fallback (`term_efce0ede-3f1f-426f-957e-ecb36a03f60b`)
- **Sol:** Disabled
- **M4 (Instructor Simulation Server):** Postponed until explicitly requested

## 1. Completed & Verified Baseline
- **G1–G4 Approved:** G4 `B-S2` passed 6 consecutive matches (3 Red + 3 Blue @ 125 pts, `0` failures/forced retries).
- **Rulebook V1.1 Audit Completed:** Saved in [docs/rulebook_compliance.md](rulebook_compliance.md) and [docs/competition_strategy_rules.md](competition_strategy_rules.md) (§4 synced to `C2`, `C4`, `M3-0` `5+5` exit gate, `M3-1` order).
- **Handover to GPT-6.3 Astra High Completed:**
  - Archived Opus's prior M3-0/M3-1 decisions in [docs/plans/opus_m3_0_m3_1_decisions.md](plans/opus_m3_0_m3_1_decisions.md).
  - Astra reviewed `/tmp/m3_0_red_13/` (`85 pts`) vs `red_12` (`125 pts`), caught BR's false positive pickup (`sky_10` stayed on Transfer for all 212 samples), and issued 5 first-time-right engineering fixes in [docs/plans/astra_m3_0_red_13_review.md](plans/astra_m3_0_red_13_review.md).
- **Implemented `red_14` Engineering Fixes:**
  1. `NavLimits::v_empty` restored to `0.95` with `LocalNavigator::SetEmptySpeed(v)` (`1.10` only for TR stack `v11` Sky empty approach); TR default `eff_yield` restored to `5.5s` (`planner_nav.hpp`, `tr_node.cpp`). Ramp inflation bounds mirrored symmetrically for Red/Blue (`planner_nav.cpp`).
  2. TR Sky `pivot_x` mirror compensation (`pre_dock.x - TeamX(0.120) + TeamX(0.036)`), stationary 2-frame RGB-D lock (independent `rgb_stamp`/`depth_stamp` skew `<=0.03s`, age `<=0.15s`), no blind timeout close, and scan-time interpolated outer Transfer wall X anchor (`TeamX(-3.9954)`) before ramp approach (`mission_fsm.hpp`, `mission_base.cpp`, `tr_node.cpp`).
  3. BR actual Sky acquisition in `PICK_TRANSFER_BLOCK` (`<=0.020 m` lateral / `|fwd-0.68|<=0.030 m` at rest, real jaw preload without `act_t` bypasses, `lift>=0.240`, tighter jaw band `[0.180, 0.218]` sustained `0.10s`, rising yellow RGB-D patch witness via `VisionPipeline::SampleBaseYellowBox`, resting-deck veto) (`vision_pipeline.hpp/.cpp`, `br_node.cpp`).
  4. BR Sky `RelocalizeFromL2Walls` rewrite using scan-time interpolated poses (`<=0.04s` bracket, age `<=0.12s`, motion-gated `|w|,|gz|<=0.12, |v|<=0.25, |pitch|<=0.04`), near-corner bounds, 2-scan agreement, independent X/Y latches (`mission_base.cpp`, `br_node.cpp`).
  5. BR Sky `GOTO_SPOT_BUILD` local axle-coordinate branch (`P`/`G` waypoints, live corridor obstacle check + planned fallback, transit lift/wrist prep, decoupled `2.8s` extension watchdog) (`br_node.cpp`).

## 2. Build, Unit Tests & Geometry/Compliance Checks (Current Code)
- **Colcon build:** `robocon_nav`, `robocon_vision`, `robocon_mission` built cleanly (`0` new compiler warnings).
- **C++ unit tests (`colcon test` across all 6 packages):** **44/44 PASS** (`0` errors, `0` failures, `0` skipped — includes new `SampleBaseYellowBoxRejectsJawsAndDetectsLift` and `TestPoseHistoryAndMirror`).
- **Pytest (`pytest tests/`):** **4/4 PASS**.
- **FK & Arena/Block Checks:**
  - Parent-tree BR FK (`upper_jaw` mounted on `extend_link`, unrolled; `lift<=0.605`): max height **`1.175 m <= 1.18 m`**.
  - World blocks (`/tmp/m3_0_red_14/world.sdf`): 40 Earth (`0.35 m`, `0.60 kg`), 12 Sky (`0.20 m`, `0.22 kg`), `sim/worlds/robocon2027_arena.sdf` & `sim/models/robocon2027_field/` untouched vs `HEAD`.

## 3. Latest Simulation Runs (`M3-0` Exit Gate Status)
- **`step4_v11_red_14`** (`/tmp/m3_0_red_14/`, 180s GUI Red `--stack-mode --sky-layout v11 --sky-visual yellow`): **PASS**
  - **Score:** **125 pts** (`transfer=25/5`, `l1=100/5`, `sky_blocks_on_top=1`, `fail=0, fr=0, vr=0, needs_review=false`, `0` 6.x violations).
  - `[TR sky_ref]` `ex=0.096, ey=0.009` (`0.86s` lock-to-close, 0 repivot), `[TR sky_ret_x_anchor] dx=-0.1090` -> `[TR l1_reloc] dx=-0.015`, Sky `8.1` @ **`140.31s`**, `[BR grasp] ok=1 gap=0.194 wit=11 veto=0 to=0`, 0 wall chatter, `[BR sky_local]` -> `PLACE_BLOCK` @ `162.57s`, **`sky_10` RED top @ `165.19s`**.
- **`step4_v11_red_15`** (`/tmp/m3_0_red_15/`, 180s GUI Red `--stack-mode --sky-layout v11 --sky-visual yellow`): **HOLD (Stop Rule Triggered on `Red 2/5`)**
  - **Score:** **85 pts** (`transfer=25/5`, `l1=60/4`, `sky_blocks_on_top=0`, `fail=0, fr=0, vr=0`).
  - Upstream pipeline again hit fast split (`[TR sky_ref] ey=0.009`, `8.1` @ `142.81s`, `[BR grasp] ok=1 wit=10 veto=0`, `[BR sky_local]` -> `PLACE_BLOCK` @ `162.11s`), and `sky_10` landed at `(-2.688, -2.705, 1.400)` on `L1_RED_S` @ **`164.670s`**, BUT judge emitted `team="neutral"` (`ClassifySkyTopFace` did not return `RED`).
  - **Observed anomaly:** During TR `PLACE_RELEASE` on `red_15`, `[TR lower_stop] task=2 sky=1 reason=lag_contact lj=0.065 cmd=-0.002 hold=0.068` (vs `red_14` `floor lj=-0.017`); `trace.jsonl` shows `sky_10` was already ~58 mm lower during TR carry/lower, paused at `z=0.7414` (`sqrt(2)*0.10 + 0.60`), and tipped `0 -> 47.12°` eastward onto an adjacent face between `142.12s` and `142.94s`.
  - **Astra diagnosis in progress:** [docs/plans/astra_red15_followup.md](plans/astra_red15_followup.md) sent to GPT-6.3 Astra High (`dispatch: ctx_e1a2453a062f`, `run_a8a32cc88ae3`). Early worker note already confirmed `58 mm` pre-lower carry loss + cube tip around Transfer edge; full root-cause & fix instruction queued on `ctx_e1a2453a062f`.

## 4. Modified / Added Files (Included in Progress Commit)
- Source & Tests: `src/robocon_nav/include/robocon_nav/planner_nav.hpp`, `src/robocon_nav/src/planner_nav.cpp`, `src/robocon_vision/include/robocon_vision/vision_pipeline.hpp`, `src/robocon_vision/src/vision_pipeline.cpp`, `src/robocon_vision/test/test_robocon_vision.cpp`, `src/robocon_mission/include/robocon_mission/mission_fsm.hpp`, `src/robocon_mission/src/mission_base.cpp`, `src/robocon_mission/src/tr_node.cpp`, `src/robocon_mission/src/br_node.cpp`, `src/robocon_mission/test/test_robocon_mission.cpp`.
- Docs & Plans: `docs/checkpoint.md`, `docs/competition_strategy_rules.md`, `docs/plans/astra_handover_brief.md`, `docs/plans/astra_m3_0_red_13_review.md`, `docs/plans/astra_red15_followup.md`, `docs/plans/opus_m3_0_m3_1_decisions.md`, `docs/plans/opus_m3_0_resume_brief.md`.

## 5. Exact Next Action On Resume
1. Verify no stale Gazebo processes (`pgrep -af "[g]z"`).
2. Read Astra High's completed `red_15` diagnosis & fix instructions from Orca (`$ORCA orchestration check --run run_a8a32cc88ae3 ...` / `$ORCA orchestration worker-read --dispatch ctx_e1a2453a062f --source auto`; reuse live Astra tab `term_9ca6f019-f5c2-4d1f-b518-58f28b8f2ade` — do NOT spawn duplicate Codex workers).
3. Implement Astra's fix, rebuild (`colcon build --packages-select robocon_mission`), re-verify all unit tests (`>= 44/44`) & `pytest` (`4/4`).
4. Run full `M3-0` Exit Gate from `0/5`: **5 consecutive Red + 5 consecutive Blue** 180s GUI `v11 yellow`, **`1x competition_ws Red`**, and **`1x G1 stack_mode=false Red`** -> submit evidence to Astra High for independent **`M3-0 PASS`**.
5. Continue sequentially per roadmap: **`M3-1`** (`C10` -> `I-SKY` -> `C2b` Flip) -> **`M3-2`** (`S-170`) -> **`M3-3`** (`A7-b` + Mustika `S-170M`/`S-420`) -> **`M5`** (`2v2` scrimmages & Final Independent Astra PASS). Keep **M4** postponed.

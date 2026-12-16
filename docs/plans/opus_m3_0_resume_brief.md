# M3-0 Resume & Optimization Review Brief (for Claude Opus 5.5 High)

Resuming after a reboot/checkpoint (`commit babe558` on `robot-development`).
Constraints: Read-only advisor (`do NOT edit product code`), Caveman concise English, First-Time-Right championship optimization, M4 postponed, V1.1 rule compliance (`docs/rulebook_compliance.md`, `docs/competition_strategy_rules.md`), zero ground-truth cheats or TR<->BR comms.

## 1. Current Verified State (`docs/checkpoint.md` & `M3-0` Progress)
- **Unit & Pytest**: `colcon test --packages-select robocon_judge robocon_vision robocon_mission` **43/43 PASS** (`0 errors, 0 failures, 0 skipped`); `pytest tests/` **4/4 PASS**.
- **Done in `M3-0`**:
  - Judge & field (`C1, C4, C5, C8, C9`): `src/robocon_judge/src/judge_engine.cpp`, `robocon_judge_node.cpp`, `test_judge_engine.cpp` (`3.5.4/FAQ 3n` L2 BR presence for Earth & Sky, `FAQ 8b` flat + `<=0.251` bbox, `FAQ 6a` corridor revocation, `C8` extended-jaw `held_by` `d_jaw < 0.28` + Earth touchdown `abs(z_rel - 0.5*earth_size) < 0.025`, `C9` jaw tips + wheel L2 check).
  - Robots & World (`C2, C3, C5, C6`): `scripts/generate_robots.py` (BR max height `1.180m <= 1.20m`, `10mm/25mm` Start Zone margins, fixed `cam_tilt_joint` PID `p=0.40, i=0.02, d=0.015` eliminating `±2.0 rad/s` velocity saturation at `0.19 rad`); `planner_nav.cpp` banned V1.0 non-existent step `±[1.45,1.85], |y|<=0.85`; `generate_official_world.py` + `run_match.py` default `--sky-layout v11` (`12` Fig 4 Sky blocks).
  - `step3_red_05` (`competition_ws`, 180s GUI): **125 pts, fail=0, fr=0, vr=0**.
  - `VisionPipeline::LocateGroundSky` (`src/robocon_vision/src/vision_pipeline.cpp`) + `tr_node.cpp` `v11` Sky pickup:
    - Added L1 South wall `-2.999` LiDAR anchor (`l1_y_anchor`), 3-stage `v11_stage_` approach at `y=-5.015` with `+0.12m` wheel-pivot offset, still-camera gate (`sky_cam_still`), orange-gold jaw rejection (`G >= 0.85*R` + `world.z <= 0.215`), and `retreat_cleared_` straight reverse out of Transfer.
- **Latest Run (`artifacts/m3_0/step4_v11_red_09`, 180s GUI `--team red --stack-mode --sky-layout v11`)**:
  - **85 pts** (`transfer_deliveries=5`, `l1_blocks_placed=4`, **`failure_count=0, forced_retry_count=0, voluntary_retry_count=0`**, `needs_review=false`).
  - Timeline:
    - `45.50 / 45.88`: `earth_red_05/15` -> Transfer; `70.21 / 70.23`: placed on `L1_RED_S`.
    - `84.46 / 85.11`: `earth_red_04/14` -> Transfer; `115.76 / 115.78`: placed on `L1_RED_N`.
    - `111.79` (`tr_node.log` `[TR sky_ref]`): `task=2 block=(-0.359,-4.638) slam_y=-4.638 wall_ybias=0.000`.
    - `126.41` (`~14.6s` later): `[TR grasp] task=2 ok=1 lift=0.309 ext=0.148 wrist=-0.00 jaws=(0.089,0.089) pose=(-0.410,-5.064,1.572)`.
    - `155.39`: `sky_10` delivered to Transfer; `157.03`: `phase 6 -> 7` (`RETREAT_CHECK_MANDATE`).
    - `178.58`: BR reached `(-2.11, -2.00)` heading to `L1_RED_S`, ~4-5s short of 180s buzzer!

## 2. Targeted Questions for Opus 5.5 High (Inspect Workspace Files & `step4_v11_red_09` Logs First)
1. **Why did `TR` spend ~14.6s (`111.79 -> 126.41`) from `sky_ref` to `grasp` in `step4_v11_red_09` (and why is `block.x = -0.359` ~4 cm right of `-0.400`), and where can we cleanly shave >=10s across `tr_node.cpp` / `br_node.cpp` so `v11` Sky completes `<= 168s` (`>= 12s` margin) on BOTH Red and Blue with `0` fail/FR?**
   - Check `artifacts/m3_0/step4_v11_red_09/tr_node.log` (`t=90..158`) and `br_node.log` (`t=150..180`), plus `src/robocon_mission/src/tr_node.cpp` (`GOTO_PICK_APPROACH`, `RETREAT_CHECK_MANDATE`) and `src/robocon_mission/src/br_node.cpp`.
2. **Confirm exact `M3-0` Exit Gate (fast, high-signal verification)** and give **First-Time-Right (`M3-1`) implementation spec** so we can start `M3-1` immediately upon closing `M3-0`:
   - `M3-1` scope (`docs/competition_strategy_rules.md`): `I-SKY` bicolor Sky split-face orientation + `FAQ 6e` shared priority tracker + in-place `180°` Sky flip (`<=5 cm` lift, same tower).
   - Provide exact files, symbols, parameters, physics/geometry checks, and acceptance gates.

Report concise, evidence-based technical instructions and call `worker_done` when finished.
Placement: this machine (local), the user named it.

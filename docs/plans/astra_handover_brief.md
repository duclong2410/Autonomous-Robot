# Technical Lead Handover Brief — GPT-6.3 Astra High

You are now **Technical Lead / Architect / Independent Reviewer** (`gpt-6.3-astra`, effort `high`, strictly read-only on product code) under the updated **FIRST-TIME-RIGHT & CHAMPIONSHIP OPTIMIZATION** workflow. Antigravity is coordinator and sole code implementer/runner. Claude Opus 5.5 High is on standby; Sol is disabled; **M4 remains postponed**. All inter-agent messages must be in English.

## 1. Mandatory Reading (Read Before Proposing Any Code Change)
1. [docs/checkpoint.md](docs/checkpoint.md) — Current baseline, build/test state, modified files, and active M3-0 blocker.
2. [docs/rulebook_compliance.md](docs/rulebook_compliance.md) — Official ABU Robocon 2027 V1.1 rulebook audit (`C1`–`C12`).
3. [docs/competition_strategy_rules.md](docs/competition_strategy_rules.md) — Championship strategy rules (`O1`–`O8`, `S-170`, `M3-0` → `M5` roadmap, synced §4).
4. [docs/plans/opus_m3_0_m3_1_decisions.md](docs/plans/opus_m3_0_m3_1_decisions.md) — Prior architectural decisions from Claude Opus 5.5 High (Tier A/B M3-0, `5+5` Exit Gate, `C10`, `I-SKY`, `C2b` Flip).

## 2. Current Task Requiring Your FIRST-TIME-RIGHT Engineering Decision (`M3-0` Blocker)
Prior to your handover, `step4_v11_red_12` scored **125 pts (`0` FR/VR/fail)** with Sky placed at **175.64s** (`3.64s` over the `<=172.0s` M3-0 gate).
After applying Opus Stage-2 speedups (`NavLimits::v_empty=1.10`, `eff_yield=2.5`, Sky ground speed `1.10`, `RETREAT -0.60`, BR Sky `max_v=0.55, max_w=0.65`), **`step4_v11_red_13`** (`/tmp/m3_0_red_13/`) regressed to **85 pts (`l1=60/4`, `sky_blocks_on_top=0`)**, NOT because of a physics drop, but because `BR` entered `PLACE_BLOCK` at **`t=177.68s`** (2.32s before clock expiry!).

From `/tmp/m3_0_red_13/tr_node.log` & `br_node.log`, two exact mechanisms consumed ~14 seconds:
1. **TR 8-second repivot (`t=114s -> 122.05s`):**
   - `[TR l1_y_anchor] prev_y=-5.011 -> -5.024 (n=56)` before pivot.
   - `[TR sky_ref] task=2 block=(-0.369,-4.633) slam_y=-4.637 wall_ybias=0.004 ex=0.107 ey=-0.041`.
   - `|ey| = 0.041 > 0.035` triggered `repivot_stage_` (`8s` round trip!), pushing `task=2 grasp` to `123.43s` and Transfer release to `154.05s` (also check `[TR l1_reloc_skip] dx=0.163 > 0.12` on Sky ramp top).
   - Inspect `src/robocon_mission/src/tr_node.cpp` around `v11_stage_` (lines 420–605) & `l1_reloc` (`1035–1055`). Why did `ey` hit `-0.041` (`pivot_x` offset `0.12` vs actual caster/pivot ICR drift, or `ex/ey` sign/gate) and how do we prevent unnecessary 8s repivots first-time-right?
2. **BR 11.18-second L1 transit for Sky (`phase 4->5 @ 166.50s` -> `phase 5->6 @ 177.68s`):**
   - Inspect `src/robocon_mission/src/br_node.cpp` around `RelocalizeFromL2Walls` and `GOTO_SPOT_BUILD` (`885–965`).
   - During `166.5s..168.8s` (while BR was rotating at `max_w=0.65` on L1), `[BR l2_wall_reloc]` logged `(6,0)` oscillating `slam.x` by ~10 cm back-and-forth every 20 ms (`-2.113 -> -2.217 -> -2.115 -> -2.227`), and `172.58s -> 177.68s` (`5.1s`) was spent turning `-1.52 -> -2.32` + docking 20 cm to `(-2.23, -2.21)`.
   - Analyze `RelocalizeFromL2Walls` (why only 6 points caused ±5 cm X chatter during rotation, why `reloc` ran after `spot_pre_staged_` or continuously while yawing, and how long Sky turn+dock+lower takes). Also inspect where else TR/BR safely save seconds so Sky placement consistently hits **`<= 165–168s`** (well below `172.0s` max / `168.0s` median) across both Red and Blue without touching `judge` physics or compromising G4 Earth accuracy.

## 3. Deliverables Requested From You Right Now
1. Confirm full handover recovery of the project state, rulebook constraints, and championship goals (`M3-0` -> `M3-1` -> `M3-2` -> `M3-3` -> `M5`).
2. Provide **exact, first-time-right engineering root causes and implementation-ready code instructions** (file paths, functions, conditions, exact math/thresholds, acceptance check) for fixing both `red_13` blockers (TR `sky_ref`/repivot accuracy + BR `RelocalizeFromL2Walls` chatter + Sky L1 timing margin) so we can run `step4_v11_red_14` and immediately proceed through the `5+5` `M3-0` Exit Gate.
3. Flag any potential Red/Blue mirror symmetry pitfalls before we run the 5-Blue portion of the gate.

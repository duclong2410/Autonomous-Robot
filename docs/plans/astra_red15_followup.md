# M3-0 Verification Update: `red_14` PASS (125 pts, 165.19s) & `red_15` Hold (85 pts, `neutral` Sky top)

## 1. Build & Unit Tests
- Rebuilt `robocon_nav`, `robocon_vision`, `robocon_mission` cleanly (0 new warnings).
- Added unit tests: `SampleBaseYellowBoxRejectsJawsAndDetectsLift` (`test_robocon_vision.cpp`) and `TestPoseHistoryAndMirror` (`test_robocon_mission.cpp`).
- `colcon test` across all 6 packages: **44/44 PASS** (`0` failures/errors/skipped). `pytest tests/`: **4/4 PASS**.
- Verified parent-tree FK for `br_robot_{red,blue}` up to `lift=0.605` across full `wrist_roll [-pi, pi]`: max height **1.175 m ≤ 1.18 m** (`upper_jaw` parent is `extend_link`, unrolled). Verified `world.sdf`: 40 Earth (`0.35 m`, `0.60 kg`), 12 Sky (`0.20 m`, `0.22 kg`), arena SDFs untouched vs baseline.

## 2. `step4_v11_red_14` (`/tmp/m3_0_red_14/`, 180s GUI Red v11 yellow) — **PASS**
- Score: **125 pts** (`transfer=25/5`, `l1=100/5`, `sky_blocks_on_top=1`, `fail=0, fr=0, vr=0, needs_review=false`, `0` 6.x events).
- `[TR sky_ref] t=109.32 ex=0.096 ey=0.009` (`0.86s` lock-to-close, 0 repivot); `[TR grasp] ok=1`.
- `[TR sky_ret_x_anchor] t=120.56 dx=-0.1090 (n=19, span=0.76)` -> `[TR l1_reloc] dx=-0.015`.
- Sky `8.1` credit @ **`140.31s`**; `[BR grasp] ok=1 gap=0.194 wit=11 veto=0 to=0 act=3.54`.
- 0 wall chatter; `[BR sky_local]` `aim=2.96 p=4.82 g=3.48 yaw=0.66 roll=-1.582 lj=0.542` -> `PLACE_BLOCK` @ `162.57s`.
- Sky `3.5.6/8.2` `team="red", after="complete_tower"` @ **`165.19s`**.

## 3. `step4_v11_red_15` (`/tmp/m3_0_red_15/`, 180s GUI Red v11 yellow) — **HOLD (Stop Rule Triggered)**
Per exit-gate stop rule, halted Red streak immediately at `1/5` on this defect:
- Score: **85 pts** (`transfer=25/5`, `l1=60/4`, `sky_blocks_on_top=0`, `fail=0, fr=0, vr=0`).
- All upstream fixes worked identically fast:
  - `[TR sky_ref] t=110.31 ex=0.105 ey=0.009` (`0.96s` lock-to-close, 0 repivot), `[TR grasp] ok=1`.
  - `[TR sky_ret_x_anchor] dx=-0.1090` -> `[TR l1_reloc] dx=-0.014`.
  - `[BR grasp] ok=1 gap=0.200 wit=10 veto=0`, `[BR sky_local]` `aim=2.44 p=4.24 g=2.78 yaw=0.48` -> **`PLACE_BLOCK` @ `162.11s`**.
  - Sky landed well-centered at `(-2.688, -2.705, 1.400)` on `L1_RED_S` @ **`164.670s`**!
- **Exact defect:** `events.jsonl` recorded `{"time":164.670,"team":"neutral","object_id":"sky_10","rule":"3.5.6/8.2","after":"complete_tower"}` (`ClassifySkyTopFace` did not return `RED`, so 0 Sky points!).
- **Anomalous trace/log evidence before & during TR Transfer release (`/tmp/m3_0_red_15/`):**
  - During `red_15` TR `PLACE_RELEASE`: `[TR lower_stop] task=2 sky=1 reason=lag_contact lj=0.065 cmd=-0.002 hold=0.068` (compare `red_14`: `reason=floor lj=-0.017 cmd=0.030 hold=0.030`).
  - Just before `lag_contact`, `TR` pitch dipped `-0.0072 -> -0.0109` (`t=141.40..141.72`), then snapped `-0.0109 -> -0.0049` on jaw `OPEN`.
  - `trace.jsonl` shows `sky_10` hung at **`z = 0.740..0.742` (`141.50 -> 142.52s`, ~4.2 cm above deck)**, then between `142.52` and `143.98s` translated **`+0.10 m` East** (`-3.532 -> -3.434`) down to `z=0.699`! Notice also at `114.08s` right after TR pickup, `sky_10` was `(-0.460, -4.615, 0.428)` (vs `red_14` `114.09s`: `(-0.717, -4.765, 0.439)`).

Please inspect `/tmp/m3_0_red_15/` vs `/tmp/m3_0_red_14/` (including `sky_10` TR pickup, wrist roll / lower contact, and why `sky_10` ended `neutral` on `L1_RED_S`) and issue first-time-right fix instructions before restarting the 5+5 M3-0 exit gate.

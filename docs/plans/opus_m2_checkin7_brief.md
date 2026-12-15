# Claude Opus 5.5 High — 40-Minute Check-in #7 (TR Verification + Transfer Pick Slam-Drift Fix + M3a Pre-Check)

Read `docs/plans/opus_m2_checkin7_evidence.txt` and `src/robocon_mission/src/br_node.cpp` around `PICK_TRANSFER_BLOCK` (`L425-520`) (`Read` / `Grep` / `Glob` only — do not run Bash commands and do not edit product code).

## 1. Status Since Check-in #6 (01:51 UTC)
We applied all Check-in #6 surgical fixes (`judge_engine.cpp`, `robot_controller.hpp` `BrSkyJawStroke=0.118`, `tr_node.cpp` ramp/floor contact, `br_node.cpp` dynamic `place_ext`, `layer=1` pre-lift `0.62..0.70`, `layer=2` `floor_cmd=0.585`, `lj+0.012` relief, slow raise):
- **`m2_red_official_82`** (GUI `180s @ 1.0x`): **85 pts** (`xfer=3, l1=3, sky=1, fail=0, fr=0, vr=0, rev=False`), Sky Z stayed locked at `1.010 m` with `0 mm` vertical slip!
- Then `Red 83` & `Red 84` exposed two small bugs (`layer=2` premature `lag_contact` at `lj=0.694`, `TR` `place_ext` too close to bumper `-0.972`, and `pick_guard` `trip=2->3` immediate abort), which we fixed cleanly (`TR` now stops at `-0.985` with `place_ext >= 0.18`; `pick_guard_sweep_active_` added; `layer=2` `down_band=0.075`).
- In the two follow-up GUI verification runs (**`Red 86`** = 25 pts, **`Blue 30`** = 25 pts):
  - **TR was 6/6 perfect** (`xfer=3` in both, zero ramp slides, zero floor-jacking, clean `lag_contact` / `floor` stops).
  - Both runs hit the **same Transfer-pick miss (`ok=0` in `PICK_TRANSFER_BLOCK`)**:
    - Look at `Red 86` (`br_node.log` & trace): `e15` rested at GT `(-3.528, -1.565)`; `BR` vision said `center=(-3.484, -1.528)`. During `PICK_TRANSFER_BLOCK`, `BR` SLAM thought it reached `(-2.810, -1.503)`, while GT `br` was actually **`(-2.702, -1.469)` (`10.8 cm` short in X + `3.4 cm` off in Y!)**. Extending to `0.33` only reached `-3.35`, so the jaw tip poked the Earth corner and pushed the block `-8 cm` further west (`-3.61 -> -3.76`, falling off Transfer -> `Rule 5.1.4`).
    - Look at `Blue 30` (`layer=1`): `center=(3.504, -1.502)` -> `ok=0` at `pose=(2.830, -1.527)` -> pushed block to `3.740` -> retry pushed it to `3.977`!

## 2. Questions for Opus Check-in #7
1. **Closed-Loop Transfer Pick Fix (`br_node.cpp:425-485`)**:
   Why rely on open-loop `dock_dist = 0.65` from stale SLAM (`-2.0 -> -2.8`) when `BR` has:
   - Horizontal LiDAR at `z = 0.25 + 0.60 = 0.85 m` (`Earth` top is `0.95 m`, so LiDAR hits the `Earth` front face point-blank!), AND
   - Front RGB-D (`latest_dets_`) updated every `0.1s` while docking!
   How should we combine **live close-range LiDAR front-face X range + live vision lateral `y` error (`ey`) + clamping `extend_x` to true measured block distance (`d_front + 0.175 - 0.32`)** (for Earth; and live RGB-D / closer `dock_dist` + `extend_x` for Sky) so `BR` NEVER pokes a block short or pushes it off the back edge of Transfer, even under `10-15 cm` SLAM drift?
2. **Pre-Validation Check on `Red 86` / `Blue 30` Need-Sweep & `need_sweep` Risk**:
   In `Red 86`, `need_sweep` closed ONLY `left_jaw` first while `BR` was `10 cm` short of the block, kicking it sideways/westward. Should we gate `need_sweep` strictly on `|det.y - dock.y| > 0.04` AND verify `x` depth first via LiDAR before closing jaws?
3. **M3a Go-Forward Check**: Confirm no changes to M3a plan (`Path C`: Sky-first + BR staging at `(TeamX(-2.72), -1.95)` + extra Earths on `L1_RED_N`/`L1_BLU_N`) once M2 passes 3+3 cleanly.

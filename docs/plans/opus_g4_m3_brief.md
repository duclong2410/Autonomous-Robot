# G2/G3/G4 Gate Evidence & M3/M5 Championship Proposal (for Claude Opus 5.5 High)

## 1. Current Verification Status (M4 remains postponed)

### G2 — TR 2-Earth Stack (`artifacts/g2/`)
- Frozen run set: `red_07..11` (5/5) + `blue_01..05` (5/5) -> **10/10** delivered (`10 pts`, `transfer_deliveries=2`, `failure_count=0`, leg `24.48-25.26s`, stack XY offset `0.43-4.17mm`).
- Strict `check_stack_trial.py`: **8/10 PASS**; `blue_03` (`z_min=0.339622`) and `blue_04` (`z_min=0.339627`) missed `0.340` by `0.38 mm`.

### G3 — BR 2-Earth Stack + Spot N Mirror (`artifacts/g3/`)
- Frozen Spot S set: `red_01..05` + `blue_01..05` -> **10/10** placed (`30 pts`, `l1_blocks_placed=2`, `failure_count=0`, cycle `28.88-29.96s`, XY offset `0.10-4.59mm`).
- Strict `check_stack_trial.py`: **7/10 PASS**; `red_02` (`z_max=0.360127`, +0.13mm), `blue_03` (`flat=10.03mm`, +0.03mm), `blue_05` (`flat=10.20mm`, +0.20mm).
- Spot N (`--br-spot 1`): `red_n01` & `blue_n01` -> **2/2 PASS** (`30 pts`, `fail=0`).

### G4 Failures Diagnosed & Resolved Before Frozen 6/6
1. **`g4/red_01` (85 pts)**: BR `0.35 kg` lower jaws dropped `0.22 kg` Sky -> restored BR lower jaws to `0.60 kg` (`p=1200, i=100, d=25`), keeping upper jaws at `0.25 kg` on `extend_link`.
2. **`g4/blue_02` (85 pts)**:
   - Discovered undocumented L1->L2 steps in `sim/models/robocon2027_field/meshes/Robocon2027.stl` at `|x| in [1.495, 1.795], y in [-0.500, +0.499], z in [0.600, 0.750]`. `blue_br` returning from `L1_BLU_N` clipped `(+1.795, +0.499)` while `SLAM` drifted `-2 m` along Y. Fixed in `src/robocon_nav/src/planner_nav.cpp` (`FloorLevel::LEVEL1` now blocks both L1->L2 steps inflated by `rob_r=0.34`).
   - TR `lidar_ref` threshold (`0.008`) vs `lidar_ref2` (`0.004`) triggered extra backup re-docks on Blue.
3. **`g4/blue_03` (85 pts)**:
   - Blue `task=1` (`earth_blue_02`) experienced `-0.032 m` `SlamEngine` X-drag after `CorrectPoseXY`, causing a 5.1s re-dock (`sky` reached Transfer at `149.21s`). Fixed in `src/robocon_mission/src/tr_node.cpp` by tracking `earth_ref_xy_.x()` directly to live LiDAR `f->bx` during approach instead of fighting `SlamEngine` with `CorrectPoseXY`.
   - In `br_node.cpp` `PlaceSubState::OPEN_WAIT`, ramping from `+0.134` (`BrSkyJawStroke`) at `0.12/s` with `i_gain=100` windup delayed Sky release past the 180s buzzer. Fixed by setting `left_jaw = right_jaw = -0.042` immediately on `cur_layer_ == 2` in `OPEN_WAIT`.

### G4 Frozen-Build 3+3 GUI Gate (`artifacts/g4/`, 180s GUI, `DISPLAY=:0`, `RTF=1.0`)
- **`blue_04`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `171.46s`, margin `8.54s`).
- **`red_03`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `171.90s`, margin `8.10s`).
- **`blue_05`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `173.11s`, margin `6.89s`).
- **`red_04`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `171.26s`, margin `8.74s`).
- **`blue_06`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `172.52s`, margin `7.48s`).
- **`red_05`**: **125 pts PASS** (`transfer=5`, `l1=5`, `sky=1`, `fail=0`, `fr=0`, `vr=0`, Sky placed `171.83s`, margin `8.17s`).
- Unit tests: `43/43` `robocon_mission` & `robocon_nav` PASS; `4/4` `pytest tests/` PASS.

## 2. M3 & M5 Championship Proposal (for Opus Approval)
We want to push above 125 pts in 180s and verify 2v2 (`--robots both`) before Final Review:

1. **M3 — Shared L2 2-Earth Stack (`125 -> 155 pts`)**:
   - Verified in `src/robocon_judge/src/judge_engine.cpp`:
     - Rule 3.5.4 (`all_wheels_on_l2`) ONLY applies to **L2 Sky Block**, NOT L2 Earth Blocks.
     - L2 blocks score `2x`: `earth1 = +20`, `earth2 = +40` = **`+60 pts`** (net `+30 pts` over `L1_*_N`, raising 180s total from `125` to **`155 pts`**!).
   - Geometry (`src/robocon_core/src/field_spec.cpp`):
     - Spots `L2_SW = (-1.250, -1.250, 0.900)` (Red side, `y=-1.250` clear of L1->L2 step `y in [-0.50, 0.50]`) and `L2_SE = (+1.250, -1.250, 0.900)` (Blue side).
     - `Spot` center is `0.250 m` inside `L2Platform` (`x = ±1.500`, top `z = 0.900`).
     - Replacing `jobs_[1]` (`Spot 1`: `{TeamX(-2.660), +2.660, 0.60}` -> `{TeamX(-1.250), -1.250, 0.90}`) means:
       - BR docks on L1 at `x = TeamX(-1.84), y = -1.25, yaw = TeamYaw(0.0)` (`0.59 m` to spot center -> `ext ~ 0.27 m`, lift `lj ~ 0.36..0.42 m <= 0.87` upper limit; lower jaws carry `earth1` bottom at `0.60 + 0.38 = 0.98 > 0.90` L2 edge before extending!).
       - Saves ~12 s vs driving to/from `L1_*_N` (`y=+2.12`), giving even MORE margin before placing Sky!
       - Also check if TR still targets `earth_red_04/14` (same 5 deliveries = `25` Transfer + `40` L1 Earth + `60` L2 Earth + `40`? Wait: `L1_S` = `10+20+40 = 70`, `L2_SW/SE` = `20+40 = 60`, Transfer = `5*5 = 25` -> **`70 + 60 + 25 = 155 pts`**!).
2. **M5 — 2v2 Full Arena Duel (`--robots both`)**:
   - Run full 180s GUI 2v2 matches (`--robots both --disable-mustika --stack-mode`) to verify both Red & Blue independently achieve symmetric high scores (`>= 125` or `>= 155`) without cross-center collisions or judge faults (e.g., Sky storage contest at `sky_04/sky_06`, check `tasks_` selection if TR collides at Sky zone or keep `sky_04` for Red `x=-0.4` vs `sky_06` for Blue `x=+0.4` — note `y=-4.25` vs `-4.65`: let's verify Red vs Blue Sky block positions have `>= 0.8 m` separation!).

## Questions for Opus
1. Do you approve G2/G3/G4 progression given the 6/6 frozen G4 GUI passes (`125 pts`, `0` fail/retry)?
2. For M3 (`155 pts`), do you approve replacing `spot_targets_[1]` in `stack_mode_` with Team L2 Shared spot (`L2_SW` for Red / `L2_SE` for Blue at `TeamX(-1.25), -1.25, 0.90`) reached from L1 (`x = TeamX(-1.84), y = -1.25`), plus checking G1 (`stack_mode=false`) regression and `robocon_core`/`judge_engine` rule compliance?
3. For M5, do you recommend 2x `--robots both --disable-mustika --stack-mode` 180s GUI duel checks after M3?

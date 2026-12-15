# Claude Opus 5.5 High — 40-Minute Check-in #6 (M2 Batch Results & 3 Root-Cause Fixes)

Read `docs/plans/opus_m2_checkin6_evidence.txt` and referenced line ranges in `src/robocon_mission/src/br_node.cpp` and `scripts/generate_robots.py` (`Read` / `Grep` / `Glob` only — do not run Bash commands and do not edit product code).

## 1. Status Report on 6 Consecutive M2 Runs (`HEAD e1065508`, frozen build)
We fixed `layer=1` false stall & `Rule 5.1.4` + Opus Check-in #5 items F1–F6, rebuilt Release (`43/43` CTest + `4/4` pytest PASS), and ran ALL 6 pre-declared GUI runs (`Red 79-81`, `Blue 24-26`, `180s @ RTF=1.0`, zero cherry-picking):

- **TR delivered 100% (`3/3` transfers) in EVERY single run (6/6 runs, 18/18 blocks)!**
- Results:
  - `Red 79`: **85 pts**, `fail=0, fr=0, vr=0, rev=False`
  - `Red 80`: **15 pts**, `fail=0, fr=0, vr=0, rev=False`
  - `Red 81`: **45 pts**, `fail=0, fr=0, vr=0, rev=False`
  - `Blue 24`: **45 pts**, `fail=0, fr=0, vr=0, rev=False`
  - `Blue 25`: **45 pts**, `fail=0, fr=3, vr=0, rev=True`
  - `Blue 26`: **85 pts**, `fail=0, fr=2, vr=0, rev=True`

So M2 does NOT pass 3/3 Red + 3/3 Blue cleanly yet, and the 6 runs isolated **exactly 3 BR-only defects**:

### Defect #1 (`Red 80`): `robot_in_transfer` false-positive loop in `br_node.cpp:300-305`
- `Red 80` logged `[BR observe wait] want=1 robot_tr=1 cand cls=1 pos=(-3.412,-0.676,0.771) dims=(0.30,0.24,0.27)` statically from `t=47` to `t=180`.
- Cause: `br_node.cpp:300-305` sets `robot_in_transfer=true` for ANY cluster with `y in (-1.08,-0.40)`, `z > 0.68`, `dims.maxCoeff() > 0.25`. A static ramp-mouth/barrier artifact at `y=-0.676` (`dims=0.30x0.24`, north of Transfer's `-0.80` edge) froze BR permanently even after TR drove away.
- Proposed fix: require `d.pos_world.y() < -0.76 && (d.dims_est.maxCoeff() > 0.42 || d.pos_world.z() > 0.855)` on that rule (`TR` chassis is `>=0.44 m` / mast `>0.855`).

### Defect #2 (`Red 81`, `Blue 24`): Sky vertical slip during retract/roll (`br_node.cpp:443, 475` + `scripts/generate_robots.py:517, 575`)
- In `Blue 24`, Sky slipped `-13.4 cm` vertically inside jaws (`0.963 -> 0.829`) right during `EXTEND` retract, then fell when turning (`[BR grip lost] jaws=(0.131,0.131)`).
- Geometry cause: `br_robot` `base_link` z=`0.12`, `jaw` z=`0.13`, `lift_joint` lower limit = `-0.05` (`pick` `lift_z = -0.045`). On L1 (`z=0.60`), jaw center = `0.805`, jaw span (`size_z=0.14`) = `[0.735, 0.875]`, while Sky (`0.20 m` tall) sits at `[0.600, 0.800]` — only the **top `6.5 cm`** of Sky is clamped!
- Proposed fix: lower `lift_joint` limit `<lower>-0.085</lower>` (`pick` Sky `lift_z = -0.070`, giving `[0.710, 0.850]` = `9.0 cm` grip on Sky while staying `11 cm` clear above L1 floor), reduce retract rate on Sky (`0.16 -> 0.12`), and verify `Sky` stowed height remains `<= 0.70 m` (`test_geometry_oracle.py`).

### Defect #3 (`Blue 25` `t=105.55` & `Blue 26` `t=174.72`): Tower displaced (`Rule 6.6.1 FORCED_RETRY`)
- **In `Blue 25`**: `eb11` (`[2.628, -2.544, 0.775]`) moved `+9 cm` to `[2.712, -2.595]` during `EXTEND` (`t=105.55..106.05`) BEFORE `LOWER`, while `eb01` was at `z = 1.193` (bottom `1.018 > eb11_top 0.950`), AND then `eb01` landed offset and slid off (`cmd=0.385`). Why did `eb11` move at `t=105.55` when `br` was stationary at `(2.076, -2.004)`? Could `eb01` bottom edge clip `eb11` under gravity pitch sag (`lift` at `0.57` cantilevered to `0.40`), OR is `br_robot` hitting `eb11`, OR is `eb01` `lower_stop` holding `cmd < lj`?
- **In `Blue 26`**: `sky_06` was placed cleanly (`t=173.38 complete_tower`), then at **`t=174.72` (exact start of `RAISE_CLEAR`!)**, all 3 blocks shifted sideways together (`eb01` & `eb11` lifted `+2.5 cm` on one edge -> tipped and slammed back -> `Rule 6.6.1`). Why did `RAISE_CLEAR` (`cur_layer_==2`, `wrist_roll=-1.5708`, `open_chk=-0.030`) snag `sky_06`? Should `OPEN_WAIT` wait for full `-0.042` (wider jaw clearance `0.454 m`) + `RAISE_CLEAR` lift slower (`0.20` vs `0.40 m/s`), OR rotate `wrist_roll`? (No, rotating `wrist_roll` while around Sky swings jaws into Sky; full `-0.040` opening + checking `Sky` extend offset / `RAISE_CLEAR` lift!).

## 2. Questions for Opus Check-in #6
1. **Physics Root Cause of `Blue 25` & `Blue 26` (`Rule 6.6.1`)**: From `evidence.txt` and `br_node.cpp` / `generate_robots.py`, what is physically striking/tilting `eb11` in `Blue 25` (`t=105.55`) and `sky6` in `Blue 26` (`t=174.72`)? Notice in BOTH `Red 78` (`t=104.8..105.4`) AND `Blue 25` (`t=105.5..106.0`), `earth1` moved `8-9 cm` AWAY from `BR` at the exact moment `EXTEND` ran! What exact change stops BOTH `Blue 25` AND `Blue 26` `Rule 6.6.1` completely?
2. **Verify Defect #1 & Defect #2 Fixes**: Confirm our proposed fixes for `robot_in_transfer` (`Red 80`) and Sky grip depth (`Red 81`, `Blue 24`) have zero unintended regressions (`costmap`/Transfer/Oracle height limit `<= 0.70 m`).
3. **Go-Forward Plan**: Any other edge case to address in this single BR stabilization patch before running the fresh `3/3 Red + 3/3 Blue` M2 certification matrix?

# Check-in #10 Brief (CLAUDE-LED WORKFLOW) — M2 4/5 Pass + Red 95 Root Cause & M3 Pre-Direction

## Current Verified Status (commit 1e9307d, `10:36 +07:00`)
- Clean build (`7/7` packages, `43/43` C++ tests + `4/4` pytest PASS) pushed to `origin/robot-development` (`1e9307d`).
- **Simulation results on commit `1e9307d` (`180s @ rtf=1.0, DISPLAY=:0`):**
  - `Red 92`: **85 pts CLEAN** (`trans=3, l1=3, sky=1, fail=0, fr=0, vr=0, rev=False`)
  - `Blue 35`: **85 pts CLEAN** (`trans=3, l1=3, sky=1, fail=0, fr=0, vr=0, rev=False`)
  - `Red 93`: **85 pts CLEAN** (`trans=3, l1=3, sky=1, fail=0, fr=0, vr=0, rev=False`)
  - `Red 94`: **85 pts CLEAN** (`trans=3, l1=3, sky=1, fail=0, fr=0, vr=0, rev=False`)
  - `Red 95`: **15 pts** (`trans=3, l1=0, sky=0, fail=0, fr=0, vr=0, rev=False`) — upstream TR bug!

## Exact Evidence for Red 95 (`TR` hooked Earth block back onto ramp)
In `/tmp/m2_red_official_95.json`:
1. `tr_node.log` (`task=0`):
   - `[TR slope_anchor] climb prev_y=-0.960 -> -0.972`
   - `[TR place] task=0 sky=0 stop_y=-0.991`
   - `[TR lower_stop] task=0 sky=0 reason=lag_contact lj=0.075 cmd=0.044 hold=0.078`
2. `trace.jsonl` (`t=42.49 .. 46.49`):
   - `t=42.49`: `tr=[-3.511, -0.986, 0.598]`, `e15=[-3.508, -1.402, 1.003]`
   - `t=43.49`: `tr=[-3.510, -0.973, 0.600]`, `e15=[-3.513, -1.444, 0.847]` (`+7.2 cm` above resting `z=0.775`!)
   - `t=43.99`: `tr=[-3.516, -0.841, 0.617]`, `e15=[-3.511, -1.330, 0.842]` (`TR` backing down ramp!)
   - `t=44.49`: `tr=[-3.522, -0.540, 0.597]`, `e15=[-3.509, -1.011, 0.833]`
   - `t=46.49`: `e15=[-3.504, -0.678, 0.757]` (dragged onto ramp crest, blocking `task=1` too, so `BR` waited 150s in `OBSERVE_TRANSFER`).
3. **Geometry check (`scripts/generate_robots.py:231`, `tr_node.cpp:643, 675-695`):**
   - `TR` jaw link pose z=`0.13`, box height=`0.14` -> jaw bottom = `lift_joint + 0.13 - 0.07 = lift_joint + 0.06`.
   - Earth cube resting on Transfer is `0.350 m` tall.
   - `tr_node.cpp:678` (`PlaceSubState::RAISE`) transitions to `RETRACT` as soon as `JointPos("lift_joint") >= 0.28 || sub_t >= 0.9`, where jaw bottom = `0.28 + 0.06 = 0.340 m` (`1.0 cm` BELOW Earth top `0.350 m`!) and `RAISE` command target is only `0.34`! Plus `RETRACT` pulls `extend_x -> 0.0` while `lj` is barely ~`0.28..0.34`, and `earth_too_high` at `L643` stopped `LOWER` at `lj = 0.075` (`7 cm` before Transfer!).

## Directives Requested from Claude Opus 5.5 High
1. **Confirm & direct exact `tr_node.cpp` fix for `Red 95`**: exact `RAISE` target/threshold (`lj >= 0.39`, `lift_cmd = 0.44`?), `LOWER` `earth_too_high` (`lj > 0.055`? Wait for full touchdown before `OPEN`), `OPEN` chk (`-0.036`?), and whether `RETRACT` / `DESCEND_RAMP` needs any safety gate so `TR` can NEVER hook a block onto the ramp on Red or Blue.
2. **Concrete M3 preparation instructions (following Check-ins #8 & #9)**:
   - How to trim Tower 1 cycle time from `140–175s` down to `<= 120s` safely WITHOUT sacrificing stability (exact places in `tr_node.cpp` / `br_node.cpp` to save 20–30s cleanly).
   - Confirm exact `M3 Path C` step-by-step design (after we freeze & certify `3/3 Red + 3/3 Blue` M2 first): `TR` task order, staging `(TeamX(-2.50), -0.40)` vs Transfer clearance check, `L1_RED_N`/`L1_BLU_N` docking (`yaw_dock`, `sy = -1`, `0.26`/`0.32`), and clock cutoff formula.

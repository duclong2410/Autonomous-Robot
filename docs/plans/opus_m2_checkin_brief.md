# M1+M2 Hardening Check-in & Technical Review Brief (for Claude Opus 5.5 High)

**Build tested**: base commit `e1065508`, working diff sha256 `65a8ad3510410e98705aa8dbee1e14e6fbba31c9972f680f28297bbeae2d9fbf`.
**Unit/Python Tests**: `41/41` CTest PASSED (`unset RMW_IMPLEMENTATION` because shell had stale `rmw_cyclonedds_cpp`, while runtime uses `rmw_fastrtps_cpp`), `4/4` pytest PASSED.
**Physics/GUI Verification**:
1. `sim/worlds/robocon2027_arena.sdf` loads `libgz-physics-dartsim-plugin.so` (`max_step_size=0.01`, `100 Hz`), NOT ODE (so `<kp>/<kd>/<min_depth>` are ignored under DARTsim).
2. `m2_red_official_51` ran 180s with Gazebo GUI (`DISPLAY=:0`, `X11_READY`). Live topic rates (`ROS_DOMAIN_ID=11`): `/clock` `100.05 Hz`, `/red/tr/rgb/image` `10.00 Hz`, `/red/tr/scan` `14.99 Hz`, `/red/tr/imu` `50.03 Hz`, `/red/tr/odom` `49.75 Hz`, `/tf` `50.05 Hz`; zero `/judge/*`, `/blue/*`, or `/red/br/*` topic leakage.

## 1. Frozen 6-Run M2 Validation Results (`--rtf 1.0 --seconds 180 --target-towers 1 --disable-mustika`)

| Run | Mode | Score | Xfer | L1 Placed | Sky Top | Fail | Retry | Root Result |
|---|---|---:|---:|---:|---:|---:|---:|---|
| `m2_red_official_51` | GUI | **85** | 3 | 3 | 1 | 0 | 0 | PASS (`BR PLACE_BLOCK` Sky at `t=172.94s`, DONE `~176.4s`) |
| `m2_red_official_52` | headless | **85** | 3 | 3 | 1 | 0 | 0 | PASS |
| `m2_red_official_53` | headless | **25** | 3 | 1 | 0 | 1 | 1 | `earth_red_05` (`earth2`) fell during `OPEN_WAIT` (`t=103.41s`), Rule 5.1.4 at `105.62s` |
| `m2_blue_official_08` | headless | **40** | 2 | 2 | 0 | 0 | 0 | `TR task=1` stalled `21s` at `pre_dock`, missed Sky buzzer (`TR` at ramp `t=169.81s`) |
| `m2_blue_official_09` | headless | **45** | 3 | 2 | 0 | 0 | 0 | `BR` reached `PLACE_BLOCK` Sky at `t=177.26s`, frozen by `178.0s` end-of-match guard (`0.7s` short!) |
| `m2_blue_official_10` | headless | **85** | 3 | 3 | 1 | 0 | 0 | PASS |

Note: Sky pick & transit itself passed 100% in ALL 5 attempts where TR/BR reached Sky (`red 51, 52, 53`, `blue 09, 10`)! No Run 45/46/47/50 Sky drops or Rule 6.6.1 chassis bumps recurred.

## 2. Exact Evidence for the 3 Remaining M2 Defects

### Defect A — `m2_red_official_53`: `earth2` knocked off `earth1` during `PLACE_BLOCK` (`OPEN_WAIT`)
From `artifacts/m2_red_official_53/trace.jsonl`:
- `earth_red_15` (`earth1`) was at `(-2.655, -2.704, 0.799)`.
- After changing `br_node.cpp` from `d_off = 0.64/sqrt(2), ext_target = 0.32` to `d_off = 0.72/sqrt(2), ext_target = 0.40` (`+25%` arm extension = more cantilever sag):
  - `t=102.01`: `e2` landed nicely on `e1` at `(-2.705, -2.719, 1.189)` (`br.z = 0.599`).
  - `t=102.41..103.21`: `LOWER` (`target_actual = 0.405`, `floor_cmd = 0.34` in `br_node.cpp:606-610`) kept pushing downward after `e2` hit `e1`, jacking `br` chassis UP `+19 mm` (`br.z: 0.599 -> 0.618`, `e1` nudged `-2.654 -> -2.676`).
  - `t=103.41`: When `OPEN_WAIT` released jaws slowly (`0.12 m/s`, `mu=8.0`), `br` snapped back down (`z: 0.618 -> 0.598`) and the receding jaws dragged/flung `e2` off `e1` (`-2.78 -> -2.99 -> floor`).
- **Proposed Fix A**:
  1. Keep `d_off = 0.68 / sqrt(2)`, `ext_target = 0.36` (still `+4 cm` chassis clearance over `0.64/0.32` with half the extra cantilever droop), AND/OR
  2. Raise `LOWER` `target_actual` for `layer=1` (`earth2`) from `0.405` to `0.422` (`floor_cmd` from `0.34` to `0.39`) and freeze/hold `lift_z` as soon as `lj` stalls for `0.15s` near `target_actual`, OR step-raise `lift_z` by `+0.015` right as `OPEN_WAIT` finishes/during jaw open so jaws unload weight onto `e1` BEFORE retracting/opening! Inspect `br_node.cpp:553-647`.

### Defect B — `m2_blue_official_08`: `TR lidar_ref` rejected valid block by `1 cm` (`0.56 m > 0.55 m` SLAM Y drift!)
From `artifacts/m2_blue_official_08/tr_node.cpp:242` & `trace.jsonl` at `t=55.05s`:
- True `blue_tr` pose: `(3.751, 3.939)`, true `earth_blue_01`: `(3.668, 4.674)`.
- SLAM pose: `(3.61, 3.38)` -> **`+0.559 m` SLAM Y drift** (caused by `DESCEND_RAMP` wheel slip at `-0.95 m/s`).
- Measured LiDAR block Y in SLAM frame was `by = 3.38 + 0.560 + 0.175 = 4.115`. Gate `std::abs(by - job.obj_world.y()) < 0.55` evaluated `|4.115 - 4.675| = 0.560 > 0.55`, rejecting every single scan for `21s` until `elapsed > 26.0`, after which TR drove blind into `earth_blue_01` and burned `40s`!
- **Proposed Fix B**:
  1. Widen `by` gate in `tr_node.cpp:242` from `0.55` to `0.95` (since TR only looks straight north from Transfer ramp apron `y ~ 3.2..4.0` where only Storage blocks exist; row Y is measured directly from `front_x`, no wrong-row risk up to `±0.95 m` unless two stacked layers differ? No, only remaining front block exists in that column!).
  2. Add a LiDAR ground relocalization / fence-Y check when TR exits the ramp (`DESCEND_RAMP` -> `GOTO_PICK_APPROACH` at `y >= 3.25`, or measure north fence `y = +5.999` / ramp-bottom apron Y, wait: Storage Earth blocks sit at `y=4.65..4.95`, North wall is `y=+6.0`!) OR cut `DESCEND_RAMP` wheel slip so SLAM Y doesn't drift `0.56 m`!

### Defect C — `m2_blue_official_09`: Cycle margin too tight (`177.26s`, missed 180s buzzer by `0.7s`)
Look at ALL runs: Tower 1 (`3` blocks) finishes at `t=172.9s..177.3s` out of `180s`! Look for safe time-savers inside M2 before moving to M3:
- `TR`: Why does TR take `~145s` for 3 blocks (`~45s` + `36s` + `64s`)?
  - `GOTO_PICK_APPROACH` hold at `pre_dock` + `PICK_LIFT_CHECK` (`lifted_clear` + `0.85s` backup) + `CLIMB_RAMP` slow top speed (`0.78`) + `DESCEND_RAMP` (`-0.95` ends at `y=3.25`, then turns all the way back North to `pre_dock`!).
  - Plus in `br_node.cpp`: `BR` currently stops completely in `OBSERVE_TRANSFER` at `x=-2.10` and `GOTO_SPOT_BUILD` max_v `0.55` / `0.35`, and `spot_lift_ready_` stops completely at `pre_dock` to raise `lift_z` (`1.0-2.5s` dead stop) instead of raising `lift_z` WHILE driving from `x=-2.24` toward `pre_dock`!

## Questions for Opus 5.5 High
Please inspect the actual source files (`src/robocon_mission/src/br_node.cpp`, `src/robocon_mission/src/tr_node.cpp`, `src/robocon_control/include/robocon_control/robot_controller.hpp`, `src/robocon_core/src/field_spec.cpp`) and verify:
1. Do Defects A, B, C root causes and proposed fixes hold against the actual code and DARTsim physics? Any hidden regression risk (e.g., if `target_actual` / unloading before `OPEN_WAIT` makes `earth2` drop from >2cm high or snag jaw)?
2. For Fix B (`TR` SLAM Y drift after `DESCEND_RAMP`), what is the cleanest, zero-ground-truth LiDAR relocalization or deceleration fix so TR never starts `task=1` or `task=2` with `0.56 m` Y error?
3. What specific speedups are highest-leverage and lowest-risk so M2 hits **>= 95% pass rate (`3/3 Red + 3/3 Blue`) cleanly under 155s**, AND prepares the path for M3 (2nd tower + L2 stair climb + Mustika)?
4. Keep M1+M2 review verdict grounded in the evidence above: confirm whether **M1+M2 is NOT yet `PASS`** until Defects A/B/C are fixed and 3/3 Red + 3/3 Blue freeze passes cleanly.

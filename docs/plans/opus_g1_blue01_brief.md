# Opus Brief — G1q `blue_01` Failures (`5.1.4` x2 + Block Slip/Tilt inside TR Jaws)

Apply Caveman terse technical style. Read `tr_node.cpp` (`L197-535`, `L714-760`) + `robot_controller.hpp` + `generate_robots.py` (`L229-275`, `L295-312`).

## 1. Evidence Summary (`artifacts/g1q/red_01` vs `artifacts/g1q/blue_01`)
- **`red_01` (95s): PASS.** 20 pts, 0 `5.1.4`, 0 slip, 0 `grip_low`. `task=0` `lower_stop lj=0.031`, `e15 z=0.7750`; `task=1` `lj=0.060`, `e05 z=0.7750`.
- **`blue_01` (95s): FAIL (2x `5.1.4`).**
  - **Defect 1 (`e11`, `task=0` top_stacked at `z=0.525`):**
    - `t=24.50..26.00`: TR approached `(3.688, 3.944)` (`open_l=-0.042, open_r=-0.032`). At `t=26.51` lifted `e11_z=0.6851 -> 0.7019` (`off≈0`).
    - `t=28.48`: backed to `y=3.717, e11_z=0.6925`.
    - **`t=28.99..29.50`: `phase 2 -> 3` (`GOTO_RAMP_BOTTOM`) lowered `lift_z 0.62 -> 0.52` AND spun `yaw +1.52 -> +1.08 -> +0.72`; `e11_z` dropped `0.6925 -> 0.6289 -> 0.5615` (`~0.088 m` low in jaws!) and tilted inside jaws.**
    - `t=41.82..44.01`: `[TR place] stop_y=-1.045`. During `LOWER`: `e11_z` stopped flat at **`0.8479 m`** (`0.600 + 0.175*sqrt(2) = 0.8475 m` -> **45-deg diamond tilt!**).
    - `t=43.74`: `[TR lower_stop] task=0 reason=stall lj=0.171 cmd=0.150` + `[TR grip_low] task=0 off=0.125`. Wait: TR opened jaws while `e11` was tilted 45° on Transfer -> at `t=44.81..46.24` `e11` rolled down Transfer stairs -> **`5.1.4 FAILURE`**.
    - Note: `g1_red99` ALSO had `off≈0.09 m` (`0.8225 m` ~17° tilt)! Why does TR's top_stacked Earth block slip/tilt in jaws during pick / `PICK_LIFT_CHECK -> GOTO_RAMP_BOTTOM`? (Check jaw height `0.14`, grip `TargetJawStroke(EARTH)=0.015` vs `jaws=(0.013,0.013)`, torque/rotation/lift drop `0.62->0.52`!).

  - **Defect 2 (`e12` dragged during `task=1` `e01` pick, `t=64.36` `5.1.4`):**
    - `task=1` picks bottom block `e01` at `(3.675, 4.675, 0.175)` (x-adjacent to column `e1` at `x=4.085`, `6 cm` nominal gap).
    - Look at `trace.jsonl` (`e12` is TOP block of adjacent column `e1` at `x=4.085, y=4.675, z=0.525`):
      - `t=56.04..59.99` (BEFORE `task=1` even arrived at `x=3.701, y=3.979`!): **`e12` was ALREADY at `(+4.114, +4.769, 0.525)`** (`+2.9cm` X, `+9.4cm` Y from nominal `(+4.085, +4.675)` — bumped earlier during `task=0` `e11`!).
      - `t=60.99`: `e01=(+3.695,+4.685,0.175)`, `e12=(+4.100,+4.800,0.525)`.
      - `t=61.99`: `e01=(+3.689,+4.781,0.329)` (lifted!), `e12=(+4.101,+4.844,0.530)`. Notice `[TR grasp] task=1 ok=1 lift=0.181 ext=0.079 wrist=0.05 jaws=(0.004,0.005) pose=(3.675,3.974,1.573)`!
      - `t=63.02..64.02`: TR retracted & backed up (`3.979 -> 3.579`): `e01=(+3.697,+3.985,+0.384)` AND **`e12=(+4.046,+4.188,+0.540)` WAS DRAGGED SOUTH WITH IT**, then dropped to Storage floor (`e12z=0.175` at `t=64.52`, `5.1.4`!).
      - Wait: how was `e12` dragged?! Could `e12` (`y=4.80`, shifted during `task=0`? No, check `e02` vs `e12`!) have been resting against `e01` / TR jaw (`wrist=0.05`!) or pushed during `task=0` when TR picked `e11` (`open_l=-0.042` = jaw at `-0.192 - (-0.042)` -> `+0.234` from center = `3.688 + 0.234 = 3.922`, `4.085 - 0.175 = 3.910` -> **OPEN LEFT JAW `0.234 m` AT `open=-0.042` OVERLAPS ADJACENT COLUMN `e1` LEFT FACE BY `1.2 cm`!**)?! Wait verify that geometry: `jaw pose y = 0.192`, `jaw thickness = 0.014` (outer face `0.192 + 0.007 = 0.199`), at `q = -0.042`, outer jaw face is at `0.199 + 0.042 = +0.241 m`! Nominal column gap center is `0.41 / 2 = 0.205 m` (`4.085 - 0.175 - 3.675 = +0.235 m`! Plus `pose x = 3.688` shifts another `+1.3 cm` to `3.688 + 0.241 = 3.929 m > 3.910 m` -> **CRUSHES INTO `e12` (`0.525 m`) BY `1.9 cm`!!**)

## 2. Questions
1. Verify jaw/column geometry collision (`open_l/r=-0.042` vs `e0` / `e1` gap `6 cm`!) for BOTH Red (`+X` adjacent) and Blue (`-X`? wait Blue `e0=3.675`, `e1=4.085`, gap is `+X`, `3.688` shifted `+1.3cm` toward `e1`!) — AND explain why `e11` / `e15` slipped/tilted inside TR jaws (`off=0.09..0.125`, `45°` tilt) AND give exact surgical fixes for BOTH (`tr_node.cpp` and/or `robot_controller.hpp` / `generate_robots.py`? Remember to check if `stack_mode` G2 also benefits!).
2. Also note: `[BR grasp] ext=0.152 <= 0.155` in both `red_01` and `blue_01`! Notice `[BR pick guard] off-axis block y=-1.559/-1.562 vs clamp=-1.515` fired twice before picking (`TR place_ext` was `0.15` when `stop_y=-1.043` -> block at `y=-1.56`). Worth addressing `place_ext` or keeping as-is?

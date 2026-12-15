# Opus Brief — G1 Red 99 Failure Diagnostics (5 pts)

Apply Caveman terse technical style. Read `tr_node.cpp` (`L554-780`) and check these exact facts from `artifacts/g1_red99` (all G1 patches applied, `43/43 + 4/4` pass):

## 1. Timeline (`task=0`, `earth_red_15` top_stacked at `z=0.525`)
- `[TR grasp] ok=1 lift=0.564 ext=0.074 jaws=(0.013,0.013)`. Zero carry slip (`body_e=(+0.417,+0.000,+0.5653)` at `t=42.00`).
- `t=42.17`: `phase 5 -> 6` (`CLIMB_RAMP_TO_TRANSFER -> PLACE_RELEASE`), `[TR place] stop_y=-1.043 pitch=-0.010` (`slam=(-3.52,-1.04)`), real `red_tr=(-3.515,-1.0040,0.5987,yaw=-1.498)`.
  - Compare clean `m2_red_official_59`: `red_tr` stopped at `real y=-0.9706`, placed `e15` at `(-?, -1.445, 0.7748)`.
- `t=42.420`: judge fired `TRANSFER +5` (`time=42.420`).
- `LOWER` (`t=42.50..44.01`):
  - `t=42.50`: `e15=(-3.475,-1.5457,1.1506)`
  - `t=43.51`: `e15=(-3.476,-1.5438,0.8393)`
  - `t=43.61..44.01`: **`e15` STOPPED at `(-3.476,-1.5441,0.8225..0.8229)`** (`+0.0475 m` ABOVE Transfer floor `0.600+0.175=0.775`! STL mesh verified flat `0.600` across `x=-3.995..-2.996, y=-1.795..-0.795`; zero other blocks nearby!).
  - `t=44.11..44.61`: **`red_tr` pushed backward** `y=-1.0037 -> -0.9916 -> -0.9165 -> -0.8805`, `tr_z=0.5987 -> 0.5903`, IMU `pitch=-0.0101 -> -0.0692` (rear caster at `-1.004+0.22=-0.784` dropped back onto ramp crest `-0.795`).
- `t=44.57`: `[WARN] [TR place slip] task=0 sub=1 dpitch=-0.0670 dyaw=0.0009 -> in-place recover`.
- `t=44.59` (next tick!): `if (place_slip)` ran BEFORE `if (place_recover_)`, falsely logging `[ERROR] retry exhausted`.
- `t=45.01..178.6`: stuck forever in `PLACE_RELEASE` (`place_recover_=true`, `e15` held at `z=1.1844, y=-1.2914`, `e15_z - tr_z = +0.593`, `pitch=-0.0682..-0.0738`, `arm_safe` never reached? `Transition(CLIMB_RAMP_TO_TRANSFER)` NEVER called!), blocking Transfer for BR the rest of the match.

## 2. Questions (Answer with exact `tr_node.cpp` edits + short ~50s G1 test command)
1. Why did `e15` freeze at `z=0.8225` (`+4.75 cm` above floor `0.775`) at `y=-1.544` during `LOWER`, and then shove `red_tr` backward at `t=44.11`? (`place_ext` overshoot / chassis / jaw / `lift_joint` / `earth_too_high` / STL?)
2. Why did `place_recover_` deadlock (`arm_safe` at `L684` + `place_slip` order `L652 vs L679`), and what is the exact clean fix?
3. Fast verification: can we validate TR task 0..2 Transfer placements cleanly in `--seconds 95` (`--headless` or GUI) before running full 6/6 G1?

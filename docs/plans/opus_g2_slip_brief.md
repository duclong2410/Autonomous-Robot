# Opus 5.5 High Consultation: G2 Top-Block Slip During Retract (`red_01`, `red_dbg`, `red_dbg2`)

## 1. Context & Observed Evidence
After implementing G2 in `src/robocon_mission/src/tr_node.cpp` per `opus_g2_g3_specs.md` + `A1–A4, A7`, we ran three G2 headless trials (`--team red --disable-mustika --stack-mode --hold br --tr-yield 0 --tr-pose -3.685,3.30,1.5708`):

### A. Initial Run (`artifacts/g2/red_01`, 40s) -> Deadlock + +14 cm Top Shift
- `PICK_LIFT_CHECK` (`phase 2`) started at `t=6.19`, commanded `lift_z = 0.14` (step from `0.02`), `off_floor = (lj >= 0.09)`.
- Diagnostic telemetry in `artifacts/g2/red_dbg` (14s, same control logic):
  - At `el=0.02`: `lj=-0.029`, `ext=0.416`, `cz=0.140`, `pitch=-0.0054` (arm sags to lower limit `-0.03` during `PICK_CLOSE`).
  - At `el=0.22`: `pitch` spiked to `+0.0534 rad` (+3.06 deg) due to `lift_z` step `0.02 -> 0.14`.
  - Steady-state `lj` under 2 blocks (`ext=0.408`) saturated at **`0.078`** (PID proportional sag `~0.062 m` below `cz=0.140`), so `lj >= 0.09` stayed FALSE indefinitely -> `extend_x` never retracted.
- `earth_red_15` (top block) slid `+140 mm` North (`y: 4.673 -> 4.815`) during `t=6.17..6.99`.

### B. Smooth Ramp Fix (`artifacts/g2/red_dbg2`, 14s) -> Pitch Eliminated, Retract Ran, Top Block Still Stayed Behind!
Changed `PICK_LIFT_CHECK` (`tr_node.cpp:557-568`) to:
- `off_floor = lj >= 0.08`
- `lift_tgt = (ext > kStackExt + 0.02) ? 0.16 : kStackCarryLow` (`0.22`)
- Smooth lift ramp: `last_cmd_.lift_z = std::min(lift_tgt, last_cmd_.lift_z + 0.16 * dt)`
- Retract starts at `elapsed > 0.85 && off_floor` at `0.15 m/s` toward `kStackExt = 0.16`.

Results in `artifacts/g2/red_dbg2/tr_node.log` & `artifacts/g2/red_dbg2/trace.jsonl`:
- `pitch` stayed flat (`-0.0047 .. -0.0059 rad`), zero nose-dive shock.
- At `el=1.02`: `lj=0.103`, `cz=0.160`, retract began (`ext: 0.408 -> 0.147`).
- `[TR stack grasp] task=0 ok=1 lift=0.142 ext=0.147 jaws=(0.010,0.010)` logged at `el=2.62`; TR entered `phase 3` at `t=10.78`.
- **HOWEVER, `earth_red_15` (top block) barely moved South when `earth_red_05` (bottom block) retracted at `-0.15 m/s`!** Exact `trace.jsonl` poses:
  - `t=6.31`: `b=(-3.689, 4.671, 0.183)`, `tb=(-3.688, 4.674, 0.533)` (`dy=+3.1 mm`)
  - `t=7.03` (lift finished, before retract): `b=(-3.689, 4.665, 0.299)`, `tb=(-3.688, 4.677, 0.649)` (`dy=+11.7 mm`)
  - `t=7.23`: `b=(-3.689, 4.640, 0.306)`, `tb=(-3.688, 4.677, 0.656)` (`dy=+36.6 mm`)
  - `t=7.53`: `b=(-3.689, 4.587, 0.302)`, `tb=(-3.688, 4.676, 0.652)` (`dy=+88.9 mm`)
  - `t=8.04`: `b=(-3.689, 4.511, 0.302)`, `tb=(-3.687, 4.673, 0.652)` (`dy=+162.0 mm`)
  - `t=8.34`: `b=(-3.689, 4.466, 0.302)`, `tb=(-3.687, 4.671, 0.649)` (`dy=+205.3 mm`) -> top block fell off North edge at `t=8.5..9.1`!

## 2. Physics Anomaly & Questions for Opus
Notice that from `t=7.03` to `t=8.34` (`1.31 s`), `tb.z - b.z = 0.350 m` (vertical contact maintained), while `b` moved `-0.199 m` (`~-0.15 m/s`) and `tb` only moved `-0.006 m` (`a_eff ≈ 0.007 m/s²`, i.e., effective friction `mu_eff ≈ 0.0007` despite `<mu>10.100</mu>` in `world.sdf` and `libgz-physics-dartsim-plugin.so.9` in `run_match.py:20`!).
Also note lift sag (`~0.062 m` under 2 blocks) affects `kStackCarryLow` (`0.22 -> lj ≈ 0.16`) and `kStackCarryHigh` (`0.40 -> lj ≈ 0.34 < 0.37` J1 threshold).

**Questions (concise Caveman answers requested):**
1. Why is `earth_red_15` experiencing near-zero horizontal traction on top of `earth_red_05` during retract in DART (`mu_eff ~ 0.0007` despite `<mu>10.100</mu>`)? Is it a DART surface/friction/inertia/collision-box/PID-step artifact, `world.sdf` ODE->DART parsing issue, or something else in `generate_robots.py` / `generate_official_world.py`?
2. What is the **cleanest compliant solution** (preferring robot/controller fixes, or minimal world/robot SDF inspection if needed — note: check whether official arena/block `<surface>` can or should be touched vs TR jaw/motion solution, e.g., extending jaw height `0.60 m` fallback from `opus_g2_g3_specs.md:303-317`, OR clamping/pinning, OR fixing lift/retract/physics)?
3. What lift setpoints should replace `0.22 / 0.40` (given `~0.062 m` `lift_joint` sag under 2 Earth blocks) if we keep or adapt G2?

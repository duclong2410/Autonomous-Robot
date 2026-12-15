# MASTER DIRECTIVE & CHAMPIONSHIP STRATEGY BRIEF (for Claude Opus 5.5 High)

## 1. Master Directive Summary (Mandatory Leadership Framework)
We are resuming after a server restart (`term_ffdc6118-5b28-4873-b3c6-1a346465a8b2` verified `live`; zero duplicate agents; M4 postponed). Please adopt these rules for all technical and strategic leadership going forward:
1. **Primary Objective — Win the Championship:** Do NOT treat `125`, `135`, or `155` points as the final ceiling. Analyze the full 180s match as an integrated optimization problem across mechanics, speeds, paths, task order, L1/L2/Shared/Mustika scoring, and 2v2 opponent interference to maximize **expected win rate, median/min score, reliability across Red & Blue, and time-to-first-complete-tower**.
2. **First-Time-Right Engineering:** Every proposed design/change must derive from verified code, physics, geometry, and logs — never blind tuning. Provide exact files, symbols, parameters, physics checks, edge cases, and measurable acceptance criteria. Preserve the 125-pt G4 baseline as fallback; follow all official Robocon 2027 V1.1 rules (`config/rules_v1_1.yaml`) with zero ground-truth cheats or judge exploits.
3. **Role Split & Style:** Claude Opus 5.5 High = sole technical & strategic lead + independent reviewer (read-only, Caveman style concise precision). Antigravity = coordinator & sole production-code implementer/tester. No Codex unless explicitly authorized.

---

## 2. Q1 Verification & Rule Checks Resolved

1. **G2 `blue_03` / `blue_04` `z_min` Condition (`trace.jsonl` exact trace):**
   - `blue_03`: `z_min = 0.339622` at `t = 29.19`, TR pose = `[3.507, -1.010, 0.599, -1.577]` (**flat Transfer floor**, NOT ramp).
   - `blue_04`: `z_min = 0.339627` at `t = 28.56`, TR pose = `[3.507, -1.009, 0.599, -1.551]`.
   - Frame-by-frame (`blue_03`): at `t=29.09` bottom block hit Transfer (`b_z: 0.8237 -> 0.7721`, `dz=0.35009`, `dx=-0.1mm, dy=+2.0mm`); at `t=29.19` top block landed on bottom (`u_z: 1.1222 -> 1.1118`, `dz=0.33962 -> 0.34002` by `t=29.59`, `dx=-0.1mm, dy=+2.0mm`). Zero tilt — pure vertical ODE contact spring compression at Transfer touchdown!
   - **Action:** Update `scripts/check_stack_trial.py` cleanly: keep `>= 0.340` during flat/ramp carry, allow Transfer touchdown compression `[0.338, 0.360]` once `b[2] <= 0.776`, and apply your G3 band update (`carry_shift <= 15 mm`, `final <= 10 mm`, `z in [0.335, 0.365]`) + add L2 G3 mode (`spot (TeamX(-1.25), -1.25)`, `b_z=1.075`, `t_z=1.425`), documenting all reasons in comments.

2. **Blue `lidar_ref` Re-Dock Confirmed Fixed:**
   - Verified in `src/robocon_mission/src/tr_node.cpp` (commit state frozen across `blue_04/05/06` & `red_03/04/05`): instead of fighting `SlamEngine` ICP with one-shot `CorrectPoseXY`, `tr_node` sets `earth_ref_xy_ = {f->bx, f->by}` and updates `earth_ref_xy_.x()` with `0.7*old + 0.3*f->bx` during approach (`ex > 0.14`), plus updates `earth_ref_xy_.x() = f->bx` at `lidar_ref2`. Result in `blue_04`: `task=1 bias_x` at `lidar_ref2` dropped from `-0.0317` (`blue_03`) to `-0.0058`, 0 backup re-docks, Sky Transfer dropped to `142.96..144.03s`.

3. **Official Rule Check — L2 Earth from L1 (`3.5.4`):**
   - Confirmed in `docs/ke_hoach_astra.md:54` (Rule 3.5 summary: *"BR phải hiện diện vật lý trên L2 khi đặt **Sky** lên tháp L2"*) and `src/robocon_judge/src/judge_engine.cpp:338-351`: Rule 3.5.4 L2-presence check applies **only to `SKY_BLOCK`** on L2. Placing Earth1 (`+20`) & Earth2 (`+40`) on `L2_SW`/`L2_SE` while BR stands on L1 (`+60` L2 pts, `+10` Transfer) is **100% legal**.

---

## 3. Quantitative Baseline Audit (`red_05` — 125 pts, 180s) for Championship Strategy

### Current Timing Breakdown (`artifacts/g4/red_05`, identical within ~1s on `blue_04`)
| Robot / Leg | Start -> End (s) | Dur (s) | Idle / Notes |
|---|---|---|---|
| **TR Start -> Transfer 1 (2E)** | `0.00 -> 45.35` | `45.35` | `5.5s` start yield (`phase 0->1` `23.4s`, pick `5.3s`, turn `4.7s`, ramp climb+place `11.7s`) |
| **TR Transfer 1 -> Transfer 2 (2E)** | `45.35 -> 83.81` | `38.46` | Descend `5.7s`, Storage dock `9.5s`, grasp `5.2s`, turn/apron `6.2s`, climb+place `11.8s` |
| **TR Transfer 2 -> Transfer 3 (Sky)** | `83.81 -> 144.47` | `60.66` | Descend `5.7s`, drive to `(-1.08,-4.22)` **`19.24s`**, pick+back **`4.14s`**, drive ALL way around Ramp North apron `(-3.79, +3.48)` **`18.16s`**, turn `2.86s`, climb+place **`10.56s`** |
| **TR Idle after Transfer 3** | `144.47 -> 180.00` | **`35.53 s IDLE`** | TR parked DONE at `150.15s` with **35.5 s unused!** |
| **BR Start -> Transfer Ready** | `0.00 -> 29.18` | `29.18` | **Idle `18.3s`** waiting at Transfer (`29.18 -> 47.52`) |
| **BR Cycle 1 (`L1_RED_S` 2E)** | `47.52 -> 76.14` | `28.62` | Pick `10.5s`, drive+place `18.1s` (waits `9.8s` for TR 2E) |
| **BR Cycle 2 (`L1_RED_N` 2E)** | `85.92 -> 119.32` | `33.40` | Pick `10.6s`, N-drive+place+return `22.8s` (**Idle `27.4s`** waiting for TR Sky!) |
| **BR Cycle 3 (`L1_RED_S` Sky)** | `146.72 -> 171.83` | `25.11` | Sky placed `171.83s` (`8.17s` margin) |

### Official Rules & Constraints (`config/rules_v1_1.yaml` + `judge_engine.cpp`)
- `transfer = 5/block` (each ID once); `L1 = 10 + 20 + 40 = 70`; `L2 = 20 + 40 + 80 = 140`; `Mustika = 250` (requires Sanctuary Mandate = 2 complete towers simultaneously with `>= 1` on `L1_SHR_*` or `L2_*`, then TR picks Mustika at `(0, +4.25)` AFTER Mandate, hands to BR at Transfer, BR climbs L2 via stairs/300mm jack-legs and drops into Central Pillar `(0, 0, 1.70)`!).
- Carry limits: TR `<= 3 blocks`, BR `<= 2 blocks` (`0` with Mustika). Robot extended `<= 1.40 x 1.00 x 1.20 m`.
- Storage (`earth_red_01..05, 11..15`): **5 stacked pairs** (`10` Earth blocks per team); Sky shared grid (`sky_01..09`): **9 Sky blocks** at `x in {-0.4, 0, +0.4}, y in {-4.65, -4.25, -3.85}`. Notice Red `sky_04 = (-0.4, -4.25)`, Blue `sky_06 = (+0.4, -4.25)` (`0.80m` apart — what about `sky_01=(-0.4,-4.65)` vs `sky_03=(+0.4,-4.65)` or outer `y=-4.65`?).
- Speed limits (`planner_nav.hpp:32-40`): currently `v_empty = 0.95 m/s`, `v_loaded = 0.80 m/s`, `v_ramp = 0.85 m/s`, `omega_max = 1.60 rad/s` (DiffDrive `max_linear_accel=2.0`, `max_angular_accel=4.0`, no wheel speed cap).

### Strategic Questions for Opus (Championship Optimization + M3 First-Time-Right Spec)
Please evaluate quantitatively and issue your **First-Time-Right Championship Plan**:

1. **Score Ceiling Beyond 155 Points (Strategy Comparison within 180s):**
   Compare these candidate strategies quantitatively (expected score, min/median, time-to-Tower1, risk, 2v2 contested risk):
   - **S-155 (`L1_S 2E+Sky` + `L2_SW 2E`)**: 5 blocks, finishes ~159s (`TR` idle `~35s`, `BR` idle `~42s`). Wait: is **task order `S(2E) -> Sky #1 (Tower 1 complete ~110s -> 85 pts banked early!) -> L2_SW(2E)`** strictly better than `S(2E) -> L2_SW(2E) -> Sky #1`?
   - **S-195 (`L1_S 2E+Sky` + `L2_SW 2E` + `L1_N 2E` or `L1_SHR_S 2E` — 7 blocks = 4 TR trips!)**:
     Notice `TR` currently has **`35.5s` idle** (`144.5 -> 180s`), and `2E` round-trip only takes **`38.5s`** (and much less if we optimize `v_empty`, `start_yield_`, `dock` settling, Sky `Phase 3/4` route/speed!). Cutting just ~8-10s across TR's first 3 trips delivers **Trip 4 (`earth_03/13`, `2E` stack)** to Transfer at **`~162–166s` (`+10` Transfer, `+30` L1 Placement = `195 pts`!!)**, or even `L1_SHR_S` `2E` (`+30`)? Plus adaptive cutoff: if Trip 4 arrives too late for BR to place safely before `180s`, TR still banks `+10` Transfer (165 pts) while `155 pts` towers remain 100% protected!
   - **S-205+ / Sky #2 (`L1_S 2E+Sky` + `L1_SHR_S 2E+Sky` = 170 pts + Mandate, OR `L1_S 2E+Sky` + `L2_SW 2E` + `Sky #2` on `L1_SHR_S`?)** vs **Mustika (`420 pts`)**:
     - Can TR + BR realistically complete **`L1_S (2E+Sky)` + `L1_SHR_S (2E+Sky)` (`170 pts`, Mandate unlocked)** fast enough to ALSO deliver & enshrine **Mustika (`+250 -> 420 pts`)** inside `180s`? Remember Mustika needs: TR pick at `(0, +4.25)` AFTER Mandate + ramp climb + Transfer handoff while BR stays holding + BR jack-leg L2 climb (`300 mm` step at `|x| in [1.5,1.8], |y|<=0.5`) + Central Pillar drop + settle before `180.0s`! Give an explicit engineering feasibility verdict (YES/NO + exact cycle budget required).
   - **TR 3-block carry (`carry_limit=3`)**: Is stacking a 3rd block onto TR ever physically feasible in Storage (`2x5` Earth grid, `lift<=0.70`), or is 2E-stack + faster 4-trip cleanly superior?

2. **Concrete Robot Speed & Path Optimization (for TR & BR):**
   - Look at TR `red_05`: why did `Sky` take `60.66s`? Driving empty `3.25 -> -4.22` (`19.2s`) and loaded `-4.22 -> +3.48` (`18.2s`) at `0.95 m/s`! What max safe `v_empty` (e.g. `1.25–1.35 m/s`?), `v_loaded` (Sky `1.20 m/s`? 2E stack `0.95 m/s`?), ramp speed, `start_yield_` (`5.5s` -> `2.5s`?), and `pre_dock`/`dock_still` timings can be safely raised without inducing wheel slip, stack slip, or corner overshoot?
   - Also check `check_stack_trial.py` Q1 updates and any M3 Stage-1 (`155 pts`) vs Stage-2 (`195+ pts` / adaptive) implementation sequence so Antigravity can execute cleanly First-Time-Right.

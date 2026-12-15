# Research Brief — Multi-Block Transport & Build Strategy (Robocon 2027 V1.1)

## Context & Strict Scope
- **Phase:** ANALYSIS & DESIGN ONLY. Do **NOT** recommend immediate code/SDF edits without clear trade-offs and acceptance gates; Antigravity will present your full analysis and recommendations to the user for approval before touching robot design.
- **Current Baseline (preserved at `1e9307d` / `d9c8e3f`):** Single-block TR & BR achieves **85 pts clean** (`L1_RED_S` or `L1_BLU_S`: 3 Transfer + 1 Earth1 + 1 Earth2 + 1 Sky = `15 + 10 + 20 + 40 = 85 pts`), taking **~142 s (TR 3rd delivery)** and **~175 s (BR Sky placed)** in a 180 s match (`Red 92, Blue 35, Red 93, Red 94 = 85 pts`).
- **Strategic Trigger from User:** Official ABU Robocon 2027 Rulebook V1.1 (**Rules 3.4.3, 3.4.4, 4.4.2**) allows **TR to carry up to 3 blocks** and **BR to carry up to 2 blocks** simultaneously (`0` blocks when carrying Mustika). Goal is **winning the championship** (maximizing valid score within 180 s on the unmodified official arena + Gazebo Jetty ODE `max_step_size=0.01`), not just incremental 1-block tweaks.

---

## 1. Verified Arena & Object Geometry (`generate_official_world.py`, `field_spec.cpp`, `rules_v1_1.yaml`)
- **Earth Blocks:** `0.35 × 0.35 × 0.35 m` cube, **`0.60 kg`**, `mu = 10.1`, `inertia = 0.01225`.
  - Spawned in Storage as **`5 × 2 × 2` stacked columns**:
    - Red origin `(-5.325, 4.675)`, Blue `(3.675, 4.675)`
    - Pitch: **`0.41 m` in X (`0.06 m` gap between columns!)**, **`0.50 m` in Y (`0.15 m` gap between rows)**
    - Stacked 2-high in Z: bottom center `z = 0.175 m`, **top center `z = 0.525 m`** (total column height **`0.700 m`**!).
- **Sky Blocks:** `0.20 × 0.20 × 0.20 m` cube, **`0.22 kg`**, `mu = 10.1`, `inertia = 0.01225`.
  - Official `competition_ws` spawns `3 × 3 × 1` at `x ∈ {-0.40, 0.00, +0.40}`, `y ∈ {-4.65, -4.25, -3.85}`, `z = 0.10 m` (`0.40 m` pitch, `0.20 m` gap).
  - Note: Rulebook V1.1 allows up to 12 Sky (6R+6B) in alternating `5×5` grid (`y ∈ [-4.65..-3.85]`). Top face at spawn is `SPLIT`; `-90°` pitch puts Red/Blue face up.
- **Mustika:** Sphere `Ø0.21 m` (`r=0.105 m`), `0.35 kg`, at `(0, 4.25, 0.605)` on Mustika Pillar (`z=0.50 m`). Worth **+250 pts** only if **Sanctuary Mandate** achieved (`>= 2 simultaneous complete towers AND >= 1 complete tower on L1 Shared or L2 Shared`, permanent once achieved!).
- **Arena Levels & Building Spots:**
  - `Ground`: `z = 0.0 m`. Divider gap near Sky allows TR crossing or opposing TR interference (`y ∈ [-4.85, -3.65]`).
  - `Ramp` (`x ∈ [-4.00, -3.00]` Red, `[3.00, 4.00]` Blue): length `3.50 m` (`y = 2.70 -> -0.80`), climbs `0.60 m` (`9.73°` slope).
  - `Transfer`: `1.00 × 1.00 m` at `z = 0.600 m`, Red center `(-3.50, -1.30)` (`y ∈ [-1.80, -0.80]`), Blue `(3.50, -1.30)`. Open mouth into L1 at `x = ±3.00`. `0.05 m` barrier rails on remaining perimeter edges (`y = -1.80`, outer `x = ±4.00`).
  - `L1`: `5.94 × 5.94 m` usable (`z = 0.600 m`), central `L2` island `3.00 × 3.00 m` (`z = 0.900 m`, step `+0.300 m`). Corridor width between `L2` (`±1.50`) and `L1` barrier (`±2.97`) = `1.47 m`.
  - **L1 Building Spots (`0.50 × 0.50 m`):**
    - Own South (`L1_RED_S`/`L1_BLU_S`): `(±2.660, -2.660, 0.600)` (nominal `±2.72, -2.72`)
    - Own North (`L1_RED_N`/`L1_BLU_N`): `(±2.720, +2.720, 0.600)`
    - Shared (`L1_SHR_S`, `L1_SHR_N`): `(0.000, ±2.720, 0.600)`
  - **L2 Building Spots (`0.50 × 0.50 m`, all Shared):** `(±1.250, ±1.250, 0.900)`.
  - **Scoring per complete tower:**
    - L1: `+15 Transfer (3×5) + 10 (E1) + 20 (E2) + 40 (Sky)` = **`85 pts`**. Two L1 towers (1 own + 1 shared) = **`170 pts`** -> unlocks **Mustika (`+250`) = `420 pts`**!
    - L2: `+15 Transfer + 20 + 40 + 80` = **`155 pts`** (requires BR physically climbing `+0.30 m` onto L2!).

---

## 2. Current Robot Specs & Constraints (`scripts/generate_robots.py`, `config/robots.yaml`)
- **Rulebook Dimensions & Mass Limits:**
  - Stowed setup box (`t=0`): **`<= 0.700 × 0.700 × 0.700 m`**
  - Extended anytime in match: **`<= 1.400 (L) × 1.000 (W) × 1.200 (H) m`**
  - Combined mass (`TR + BR`): **`<= 60.0 kg`**
- **Current `TR` (`24.0 kg`):**
  - Chassis `0.54 × 0.42 × 0.14 m`, `base_link z=0.120 m`, front drive wheels (`x=+0.12, y=±0.23, r=0.08, mu=1.6`), 3 low-friction casters (`mu=0.02`: rear `-0.22`, belly `-0.015`, front `+0.22`).
  - `lift_joint` prismatic Z (`0..0.70 m`), `extend_joint` prismatic X (`0..0.45 m`), `wrist_roll_joint` Z (`±3.2 rad`), parallel jaws (`0.16 × 0.014 × 0.14 m`, stroke `-0.045..0.18`).
  - Measured 1-block trip times (`Red 92`): `yield 7.5 s`, Earth1 pick+climb+drop **`34.5 s`**, Earth2 **`35.8 s`**, Sky **`55.6 s`**, return down ramp `~8 s`.
- **Current `BR` (`30.0 kg`, `TR+BR = 54.0 kg` -> **`6.0 kg` spare budget**!):**
  - Chassis `0.54 × 0.42 × 0.14 m`, 4-wheel skid/diff (`x=±0.16, y=±0.225, r=0.08`), `front_leg_joint` + `rear_leg_joint` climbing actuators (`0..0.38 m` for L2, currently unused in M2).
  - `lift_joint` Z (`0..0.90 m`), `extend_joint` X (`0..0.48 m`), `wrist_roll_joint` Y (`0 1 0` pitch `±3.2 rad`), parallel jaws (`0.20 × 0.014 × 0.14 m`).
  - Measured 1-block BR cycle (`Red 92`): **~33–37 s/layer** (`pick ~10.7 s`, drive+align ~12 s, place ~4.3 s, return+observe ~9 s).

---

## 3. Judge & Physics Checks (`judge_engine.cpp`, `robocon_judge_node.cpp`)
- `robocon_judge_node.cpp:147-155` associates held objects via `d_xy < 0.52 m && o.pos.z() > floor_z + half_h + 0.03` (sets `o.held_by = r.name`). Note: **Transfer Area points (`+5`) are awarded when `o.held_by.empty()` and block rests inside Transfer prism!**
- `judge_engine.cpp:168-184` enforces **Rule 6.4 (`TR <= 3, BR <= 2, with Mustika = 0`)**.
- **Rule 4.4.1 / 6.3:** Any block must be lifted off the floor (`>= 0.03 m`) during transport; pushing/dragging/sliding along floor violates Rule 4.4.1/6.3.
- **Rule 5.1.4:** Earth touching Ground outside Storage/Transfer/Spot is invalidated (`FAILURE`).
- **Rule 6.3:** Sky touching Ground outside Ground Shared/Spot causes `FORCED_RETRY` + Sky invalidation.
- **Physics risk:** Gazebo Jetty runs **ODE at `max_step_size = 0.01 s` (`100 Hz`)** with unmodified arena STL (`Robocon2027.stl`). High-CG multi-block stacks under `0.01 s` timestep & diff-drive ramp climbs (`9.73°` + crest transition) are sensitive to toppling, jaw slip, or Transfer overhang!

---

## 4. Specific Analysis Questions for Claude Opus 5.5 High
Please conduct a deep engineering & tactical study covering ALL 6 user questions cleanly and decisively:
1. **TR Carrying 2 Stacked Earth Blocks Simultaneously:**
   - Can `TR` pick a 2-Earth vertical stack directly from Storage (`5×2×2`, `0.70 m` tall, `1.20 kg` total, `0.06 m` X-gap!) in 1 grip (e.g., dual-tier jaws / taller jaw pad / forklift + top clamp / or gripping bottom block while stabilizing top block), transport up the `9.73°` ramp (`z <= 1.20 m` check!), and deposit BOTH onto `1.00 × 1.00 m` Transfer cleanly?
   - Analyze failure modes on `9.73°` ramp (`1.20 m` active height limit vs `0.70 m` stacked load lifted `>= 0.03 m` -> top at `~0.75-0.85 m`, CG shift, rear caster slide on crest, separating 2 blocks on Transfer so `BR` can pick cleanly!).
2. **BR Receiving & Carrying 2 Earth Blocks Simultaneously:**
   - Can `BR` carry 2 Earth blocks at once (`0.70 m` vertical stack `1.20 kg` OR side-by-side tray `0.70 m` width -> check `0.70 m` start box & `1.47 m` L1 aisle & Transfer mouth `1.00 m`!), drive to a Building Spot, and place **both `earth1` (`z=0.175`) and `earth2` (`z=0.525`)** in a single trip?
   - Compare vertical-stack dual-placement (e.g., placing lower block + upper block already on top, OR holding upper block while dropping lower block!) vs 1-by-1 BR cycles (`2 × 34s` vs `1 × ~40s`)!
3. **TR Carrying 3 Blocks (e.g., 2 Stacked Earth + 1 Sky, OR 3 Sky, OR 2 Earth + 1 Earth):**
   - Check physical feasibility inside `0.70 × 0.70 × 0.70 m` stowed / `1.40 × 1.00 × 1.20 m` active envelope, `<= 60 kg` total mass, `Transfer 1.00 × 1.00 m` footprint (`2×0.35m Earth + 0.20m Sky`!), and whether 3-block TR actually saves time vs `2+1`!
4. **Mechanism Design, Forces, Mass, CG, Stability, Dimensions:**
   - Specify exact conceptual mechanism changes for TR and BR (`<= 24-27 kg TR`, `<= 30-33 kg BR`, total `<= 60 kg`), jaw dimensions (`0.06 m` Storage slot clearance!), contact force/friction (`ODE dt=0.01 s`), active height `<= 1.20 m`, and ramp/crest stability.
5. **Quantitative Comparison vs Current Baseline (180 s Match):**
   - Build a concrete comparison table across architectures:
     - **Option A (Baseline + fast cycles):** 1-block TR/BR -> 1 tower (`85 pts`) or +`L1_N` (`115 pts`)
     - **Option B (TR 2-Earth stack + 1 Sky, BR 1-block or 2-Earth):** exact trip count, estimated cycle times, 180 s projected score (1 tower `85`, 2 towers `170` incl. Shared -> unlocks **Mustika `+250` -> `420 pts`**!!), reliability under `dt=0.01s`, and code/SDF complexity.
     - **Option C (Full TR 3-block + BR 2-Earth + Shared L1/L2 + Mustika):** realistic vs theoretical ceiling vs failure risk!
6. **Rulebook V1.1 Legality & Championship Recommendation:**
   - Verify Rules `3.4.3, 3.4.4, 3.4.5, 4.1.2, 4.4.1, 4.4.2, 5.1.4, 6.1-6.6`, plus `robocon_judge_node.cpp` (`d_xy < 0.52` held detection for tall/dual stacks!).
   - Give a decisive **Recommended Championship Architecture** (clear Option + phased rollout + quantitative GO/NO-GO gates) for user approval BEFORE we touch any robot SDF or mission code.

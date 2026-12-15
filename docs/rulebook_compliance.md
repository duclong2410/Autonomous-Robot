# ABU Robocon 2027 — Official Rulebook V1.1 Compliance Audit

**Shared Mandatory Knowledge Base** (Antigravity + Claude Opus 5.5 High + future authorized Codex reviews).

**Sources audited completely:**
- `docs/official_rules/ABU_Robocon_2027_Rulebook_V1.1-1.pdf` (31 pages, Oct 2026) + Figure 4 (`p.15`)
- `docs/official_rules/ABU_Robocon_2027_Appendix_V1.1-1.pdf` (10 pages, Oct 2026, all drawings `p.1–10`)
- `docs/official_rules/ABU_Robocon_2027_Rulebook_V1.1_Redline-1.pdf` (35 pages, V1.0 → V1.1 diffs)
- `docs/official_rules/ABU-Robocon-2027-FAQ-Version-1.0.pdf` (12 pages, FAQ Items 1a–11g)

---

## RETRACTION OF PREVIOUS L2-FROM-L1 APPROVALS

All prior approvals/designs for **S-155**, **S-195**, and **S-225 placing any block on L2 while standing on L1** (including the unmerged prototype in `br_node.cpp` and `docs/plans/opus_championship_plan.md`) are **WITHDRAWN AND HALTED**. They relied on incomplete local notes (`docs/ke_hoach_astra.md`) assuming Rule 3.5.4 applied only to Sky Blocks.

Official texts explicitly forbid placing Earth OR Sky Blocks on L2 from L1:
- **Rule 3.5.4 (p.12) + FAQ 3n:** Rule 3.5.4 applies to Earth Blocks on L2 as well as Sky Blocks.
- **FAQ 3o:** BR **may NOT** place an Earth Block on a Building Spot in the L2 Shared Area while standing on Level 1. BR must be physically present on L2 to place any block on an L2 Building Spot.
- **FAQ 3m:** Placing an Earth Block on L2 without physical presence on L2 = **Failure** (block invalidated & removed, no Forced Retry); placing a Sky Block = **Forced Retry** + block invalidated.
- **FAQ 3l:** "Physically present on L2" requires that **every part of BR touching the Game Field touches only the L2 floor** — nothing may touch L1 or L2 side walls (no hanging, hooking, or jumping).

---

## 1. Robot Design & Mechanical Constraints

| Rule / FAQ (Ref) | Official Requirement | Current Simulation / Code | Status |
|---|---|---|---|
| **11.1–11.3** (p.26) | 1 TR (manual or autonomous) + 1 BR (**fully automatic**) | Autonomous TR + autonomous BR (`src/robocon_mission`) | **PASS** |
| **11.4** (p.26, V1.1 new) | BR must have remote **Freeze/Resume** usable only with referee instruction/permission | `mission_base.cpp:179–192`, `FreezeLatch`, `judge_engine.cpp:507–516` | **PASS** |
| **11.5** (p.26) | Pre-start initial dimensions ≤ **700 × 700 × 700 mm** (L×W×H) inside Start/Retry Zone | TR: `0.65m` long (`x: -0.27..+0.38`), `0.50m` wide, `0.62m` tall; BR: `0.68m` long (`-0.26..+0.42`), `0.49m` wide, `0.58m` tall (`generate_robots.py`) | **PASS (size only)**; **FAIL position (see §2, Rule 4.1.2)** |
| **11.6** (p.26) | TR extended dimensions during game ≤ **1400 × 1000 × 1200 mm** (L×W×H) | TR `lift_joint` upper `0.60m` (`generate_robots.py:172`); upper jaw top `0.58 + 0.60 = 1.18m` | **PASS** (20 mm margin; note carried stack height ambiguity Q1) |
| **11.7** (p.27) | BR extended dimensions during game ≤ **1400 × 1000 × 1200 mm** (L×W×H) | **Length:** `0.26 + 0.42 + 0.48 = 1.16m` (≤1.40m). **Height:** `lift_joint` upper `0.87m` (`:570`); `left/right_upper_jaw` mounted on `extend_link` at `z=0.50` (top `0.58m` at lift=0) (`:675,690`). Commanded lifts: `0.70m` (`br_node.cpp:957`) → **1.28m**, `0.86m` (`:974` Sky) → **1.44m**, `0.80m` (`:1167` Mustika) → **1.38m** | **✗ BLOCKER** (`> 1.20m` max extended height) |
| **11.8** (p.27, V1.1 updated) | Combined TR + BR mass ≤ **60 kg** (incl. batteries, manual controllers, cables; excl. setup/retry devices) | TR `24.0 kg` + BR `30.0 kg` = `54.0 kg` (`generate_robots.py:34,376`) | **PASS** (6 kg hardware budget margin) |
| **11.9, 11.11, FAQ 11e** (p.26–27) | Permitted RF only for TR manual control, BR start switch, Freeze/Resume. **Strict ban on TR↔BR communication**; BR may observe only via onboard sensors | `mission_base.cpp:57–186`: BR subscribes only to clock, IMU, odom, joint_states, scan, RGB-D, start, freeze | **PASS** |
| **11.12–11.16, 11.18, 11.19, 12.2** (p.27–28) | Power ≤24V nominal / ≤42V max, air ≤600 kPa, Class 1/2 lasers, non-damaging suction ok, **physical hardwired red E-STOP** (no remote E-STOP) | Hardware/physical build requirements (`12.2` E-STOP non-remote noted for real robot BOM) | **N/A in sim / Track for hardware** |
| **Code hygiene note** | Clean SDF plugins | `generate_robots.py:751–762` duplicates `left_upper_jaw_joint` & `right_upper_jaw_joint` controller plugins twice | **Fix in M3-0** |

---

## 2. Operating Areas & Field Geometry

### 2.1 Verified Matches (Appendix V1.1 vs `field_spec.cpp` & `robocon2027_field.sdf`)
- Game Field `11000 × 11000 mm` (`±5.5 m`), Boundary barrier `100 mm H × 50 mm W` (App. Fig 3.1, 3.9, 3.10 p.4,9).
- Start/Retry Zones: two `700 × 700 mm` zones separated by `100 mm` flush against South wall (App. Fig 3.2a p.5; `field_spec.cpp:171–175`).
- Storage Area: `1000 × 2000 mm` flush at NW/NE corners (App. Fig 3.2b p.5; `field_spec.cpp:177–180`).
- Ground Shared (Sky) outer `1200 × 1200 mm` (`650 mm` from South wall, `1000 × 1000` 5×5 grid of `200 × 200 mm` cells); Mustika Ground Shared `1000 × 1000 mm` (`750 mm` from North wall, Pillar `Ø270 × 500 mm`, receptacle `Ø180 × 100 mm`) (App. Fig 3.2c–d p.5, Fig 3.5 p.7).
- Level 1: `6000 × 6000 mm` outer (`z=0.600 m`), `30 mm` Perimeter Barrier (`50 mm H`, inner floor `5940 × 5940 mm`); L1 Shared Areas `750 × 1000 mm` North & South center line; `6` L1 Building Spots `500 × 500 mm`; L1 Retry Zones `700 × 700 mm`; Stairs (`3×300 mm × 150 mm` + final `150 mm`, `900 mm` run × `1000 mm` W); Transfer Area `1000 × 1000 mm`; Ramp `3500 × 1000 mm` (`600 mm` rise) (App. Fig 3.3 p.6, Fig 3.6–3.10 p.8–9).
- Level 2: `3000 × 3000 mm`, `+300 mm` above L1 (`z=0.900 m`), `4` corner Building Spots `500 × 500 mm` (`±1.250, ±1.250`), Central Pillar `Ø270 × 800 mm` above L2 (`1700 mm` from Ground, receptacle `Ø180 × 100 mm`) (App. Fig 3.4–3.6 p.7–8).

### 2.2 Critical Geometry & Operating Area Discrepancies

1. **BLOCKER (Sim Fidelity) — L1→L2 Step Must NOT Exist (V1.1 §2 Level 2; Redline p.2 & p.33; App. Fig 3.4, 3.6 p.7–8):**
   - `Robocon2027.stl` still contains the **deleted V1.0 transition step** at `|x|∈[1.495, 1.795], |y|≤0.500, z∈[0.600, 0.750]`.
   - `br_node.cpp:1137` (`step_pose`), `planner_nav.cpp:116–130`, and `ClimbSequencer` rely on this non-existent step. **All prior L2 climb evidence is invalid.** BR must climb a plain **300 mm vertical wall** from any point on L1.
2. **BLOCKER — Start/Retry Zone Overhang (Rule 4.1.2, p.14):**
   - Zones span `y ∈ [-5.50, -4.80]`. `generate_official_world.py:158–159` spawns both robots at `y = -5.15` facing `+Y`.
   - **TR** front edge reaches `-5.15 + 0.38 = -4.77` (**30 mm outside**); **BR** front edge reaches `-5.15 + 0.42 = -4.73` (**70 mm outside**). Rule 4.1.2 forbids any part exceeding vertical zone boundaries at setup end.
3. **MED — Judge Footprint Ignores Extended Arm/Jaws (Rule 4.3.3, p.15):**
   - `robocon_judge_node.cpp:116–121` checks only chassis box (`0.28 × 0.25` half-extents), ignoring arm/jaw forward reach (`~0.90 m`).
4. **MED — BR Post-L1-Entry Airspace & Opponent-L1 Overhang Not Checked (FAQ 3b, 6a, 6b):**
   - `field_spec.cpp:240–251` permits BR below `z=0.62` unconditionally, failing to revoke Ground/Ramp/Stairs airspace once BR enters L1 (`judge_engine.cpp:105–107`) except during L1 Retry exit (FAQ 6a).
   - **FAQ 6b:** BR on L2 must not extend any part vertically over opponent's L1 (critical for Red on `L2_NE`/`L2_SE`), unchecked in judge.
5. **HIGH — Transfer Entry While Touching Ground & Held Priority Rules:**
   - **FAQ 3a/3b:** BR may use stairs or ramp from Ground to enter L1, must NOT touch Transfer before wholly entering Transfer/L1. Once BR enters L1, it cannot re-enter Ground/stairs/ramp except via Retry (FAQ 6a).
   - **FAQ 3t / 6h:** TR may enter Mustika Shared Area ONLY after Sanctuary Mandate AND when not carrying a Mustika (cannot camp there beforehand).

---

## 3. Object Handling, Game Objects & Tower Construction

| Rule / FAQ | Requirement | Code / Sim Reality | Status |
|---|---|---|---|
| **App. §2, §14** (p.31, App. p.3,10) | **20 Earth Blocks/team** (`350 mm ±5%`, `600g ±20%`); **12 Sky Blocks** (`200 mm ±5%`, `220g ±20%`) | `generate_official_world.py:121–127` spawns 20 Earth/team; **`:137–147` spawns only 9 Sky** (3×3 pitch `0.40`, incl. occupied center cell!) with wrong inertia `0.01225` (should be `0.001467`) | **✗ HIGH** |
| **Rule 4.1.4 Fig 4 (p.15), App. p.3,10** | Sky Block has **red top half / blue bottom half** (one face solid Red, opposite solid Blue; 4 sides split half-red/half-blue); 12 blocks lie on sides in mirror-symmetric 5×5 checkerboard with center empty | Sim spawns Sky with ±X red/blue faces all identical yaw (`field_spec.cpp:278–280`). `br_node.cpp:963` hardcodes wrist roll `-90°`, which fails whenever initial cell orientation differs | **✗ HIGH** |
| **3.4.3, 3.4.4, 3.4.6, 6.4, FAQ 3e/3f** | TR max `3` blocks; BR max `2` blocks; `0` blocks with Mustika. Stack of N = N blocks | `judge_engine.cpp:169–183` enforces counts; **`robocon_judge_node.cpp:147–155`** flags any elevated object `<0.52 m` of robot as `held_by`, causing false `6.4` & delayed placement/Transfer events | **✗ MED** |
| **3.4.5, FAQ 3g, 3j, 8a** | TR cannot place on Transfer while touching Ground. Stacking blocks on top of blocks in Transfer is legal | `judge_engine.cpp:263` checks Ground contact (TR places from ramp crest ✅). Note `robocon_judge_node.cpp` proximity bug may delay `8.1` on stacked drops | **PASS (policy) / Fix `held_by`** |
| **FAQ 3q, 8b; 5.1.4; 6.6** | **Bottom Earth Block must lie flat on Building Spot AND be ENTIRELY INSIDE `500 × 500 mm` spot.** Upper blocks may overhang | **`br_node.cpp:17` aims at `(∓2.660, ∓2.660)` (`+60 mm` off center `(∓2.720, ∓2.720)`) and approaches at 45°!** Diagonal width `0.35√2 = 0.495 m` (`2.5 mm` theoretical margin) + `60 mm` shift pushes corners outside `[-2.97,-2.47]`; even axis-aligned at `±2.66` leaves only `15 mm` margin (`5°` yaw = violation!). Meanwhile `field_spec.cpp:262–275` (`tol=0.16`) accepts centers up to `0.41 m` off and ignores rotation/flatness! | **✗ BLOCKER (G4 + Judge)** |
| **3.5.4, FAQ 3l/3m/3n/3o** | Physical L2 presence required for **ALL** L2 blocks (Earth = Failure, Sky = Forced Retry) | `judge_engine.cpp:338–351` checks Sky only and accepts `any_br_on_l2`; `robocon_judge_node.cpp:113` only checks chassis center inside `-0.22 m` box | **✗ BLOCKER (Judge)** |
| **3.5.5, 3.5.8, FAQ 3k, 3s, 4a, 5c, 8a** | Own Earth can be repositioned if no opponent block on top. Multi-block simultaneous place legal (3k). Lifting Sky allowed only to flip and return to same tower (3.5.8); holding Sky to hoard forbidden (3s). Setup Storage ≤2 high, offsets/groupings legal (4a); match Storage ≥3 high legal (5c) | Supported legally; `RecordSkyFlipLift/Return` exists in `judge_engine.cpp` | **PASS / Strategy opportunity** |

---

## 4. Scoring, Retries, Violations, Disqualifications & Shared Areas

- **Scoring (`8.1–8.5`, p.22–23):** Transfer `+5` (awarded **once per block**, V1.1 new), L1 `10/20/40`, L2 `20/40/80`, Mustika `+250` (`judge_engine.cpp:584–637`, `config/rules_v1_1.yaml` ✅).
- **Failures & Retries (`5.1.4, 5.2, 5.3, 6.1–6.6`, p.17–20):**
  - `5.1.4` Failure (Earth touches floor outside Storage/Transfer/Spot, even if held, or placed out of sequence → invalidated, **no Forced Retry**; kept Transfer points stay).
  - `6.2` Dropped Mustika / Mustika held during retry → invalidated + Forced Retry, Mustika Pillar refilled.
  - `6.3` Sky Block dropped / pushed/knocked out of Ground Shared / touches floor outside `{Ground Shared, Transfer, Spot}` / out of sequence → Forced Retry + invalidated (if multiple exit Ground Shared in one incident, only 1 invalidated; others returned). Transfer points kept. Lifted Sky for flip placed on *different* tower → Forced Retry + restored to original tower.
  - `6.6` Tower Protection (replaces V1.0 `7.2`): collapse or block displaced from spot → Forced Retry on touching robot(s) (both teams if both touch), tower restored (blocks placed/in-flight become invalid). Shift wholly inside Spot ≠ collapse (`FAQ 6j`).
  - **Shared Area Priority (`FAQ 6e`) — NOT IMPLEMENTED in judge:** Each L2 Spot and the **entire L1 Shared Area** is held by whichever team's BR / held block enters first (vertical projection airspace counts) until wholly exited; opponent entry = Forced Retry. **Central Pillar has NO priority.**
  - **End-of-match contact (`4.6.3 / FAQ 3r`):** Object touched at buzzer yields 0 **only if touched by the scoring team's robot**. `judge_engine.cpp:593` cancels on any team's touch (**LOW** bug).
  - **Tie-breakers (`9.3.1–9.3.5`, p.24):** (1) Mustika enshrined → (2) Sky count with team color facing up (note: not flipped sideways `9.3.2` vs `3.5.6`) → (3) L2 blocks placed → (4) L1 blocks placed → (5) Judges' decision (`judge_engine.cpp:656–673` ✅).
  - **Disqualifications (`7.1–7.4`, p.21):** Intentional damage (`7.1`), Safety (`7.2`), Unsportsmanlike incl. intentional Sky invalidation (`7.3`), Unauthorized touching (`7.4`, warnings in Participation Guideline).

---

## 5. Remediation Work Packages (`C1–C12`) & Acceptance Gates

- **C1 (BLOCKER, Judge):** Fix `judge_engine.cpp:338–351` (`3.5.4/FAQ 3m–3o`) for **both Earth (`FAILURE`) and Sky (`FORCED_RETRY`)**, checking placing team's own BR (`last_holder_team_`), plus strict `all_wheels_on_l2` contact check (`FAQ 3l`).
- **C2 (BLOCKER, Robot 11.7):** Cap `br` `lift_joint` upper limit `0.87 → 0.65m`, lower `left/right_upper_jaw` mount `0.50 → 0.45m` (`top = 0.53 + 0.65 = 1.18m ≤ 1.20m`), advance lower jaw fingers `+0.10m`, start wrist at `-90°` if needed for `≤0.70m` stowed length, retune `br_node.cpp` lift/extend & Mustika height (`≥0.93m` jaw center within `1.18m` top), remove duplicate SDF plugins (`:751–762`). Gate: FK sweep over all joint limits `H ≤ 1.18m`, `L ≤ 1.38m`, `W ≤ 0.98m`, stowed `≤ 0.69m`; trace `H ≤ 1.18m` every tick.
- **C3 (BLOCKER, Spawn 4.1.2):** Shift TR origin `y = -5.205` and BR `y = -5.23` (or turn BR east at `x = ∓4.43`) mirrored for Blue (`generate_official_world.py:158–159`). Gate: all link bounding boxes ≥ `5 mm` inside `700×700` zones at `t=0`, zero judge events.
- **C4 (BLOCKER, FAQ 8b):** Target true Spot centers `(∓2.72, ±2.72)` (`br_node.cpp`) and align axis-aligned (`75 mm` edge margin!). Update `field_spec.cpp:262–275` / `judge_engine.cpp` to require rotated Earth outline `|Δx|+0.175(|c|+|s|) ≤ 0.251`, flatness `≤5°`. Gate: 10/10 runs/spot `≤ 0.24`, skewed synthetic rejected.
- **C5 (BLOCKER, V1.1 No L2 Stairs):** Remove L1→L2 step from `Robocon2027.stl` (`|x|∈[1.495,1.795]`), remove obsolete obstacle logic in `planner_nav.cpp:116–130` & `br_node.cpp:1137`, redesign climber for `300 mm` sheer wall. Gate (**A7-b**): 10/10 climb up empty + 10/10 climb up carrying 2-Earth + 10/10 climb down, `pitch < 0.30 rad`, `t ≤ 15 s`, height `≤ 1.18 m` above lowest contact, zero side-wall/L1 contact on placement.
- **C6 (HIGH, 4.1.4 Fig 4 Sky World):** Spawn 12 Sky Blocks in 5×5 checkerboard (`center (0,-4.25)` empty) matching Figure 4 mirror-symmetric colors, top/bottom half visual split, inertia `0.001467`.
- **C7 (HIGH, 3.5.6 Sky Flip Orientation):** Replace hardcoded `-90°` wrist roll (`br_node.cpp:963`) with RGB-D color-side perception at TR pick-up (Rule **I-SKY**: orient team color toward `+x_team` into Transfer within `±15°`) and BR verification before wrist roll. Gate: 12 cells × 2 teams × 3 seeds = 72/72 own color up.
- **C8 (MED, FAQ 3e/3f):** Fix `robocon_judge_node.cpp:147–155` `held_by` proxy using support exclusion or contact sensors so nearby towers aren't miscounted as carried (`6.4` false triggers).
- **C9 (MED, 4.3.3/6a/6b):** Include extended arm/jaw footprint in judge area projection, revoke Ground/ramp/stairs corridor after L1 entry, enforce L2→opponent L1 overhang ban (`6b`).
- **C10 (MED, FAQ 6e):** Implement Shared Area priority state per L1 Shared Area and per L2 Spot before M5 2v2 scrimmages.
- **C11 (LOW, 4.6.3/3r):** Only cancel object touched at buzzer if touched by scoring team's robot.
- **C12 (LOW, 13.2):** Add `±5%` block dimension & `±20%` mass randomization stress suite.

---

## 6. Ambiguities Requiring Official / Instructor Clarification (`Q1–Q7`)

1. **Rules 11.6 / 11.7:** Do carried blocks (e.g., 2- or 3-high Earth stack carried by TR) count toward the `1200 mm` extended height limit?
2. **Rules 11.6 / 11.7 ("when fully extended"):** Is compliance judged by physical mechanical hard-stops, or operational/software-interlocked envelope during match?
3. **Rule 4.1.4 Figure 4 (p.15):** Which orientation of Figure 4 corresponds to North (`Mustika` end) vs South (`Start` end)? Robots must detect Sky orientation visually regardless.
4. **Rule 11.7 during L2 climb:** While climbing the 300 mm vertical wall, is robot height measured above L1 floor or lowest ground/step contact?
5. **FAQ 8b ("entirely inside Spot"):** Is the `500 × 500 mm` boundary measured to the inner or outer edge of painted lines given `±5%` tolerance (`13.2`)?
6. **FAQ 6e (Shared Priority):** If Team A's *held block* enters L1 Shared airspace before Team B's BR chassis enters (or vice versa), who holds priority?
7. **FAQ 5c (Storage Restacking):** Confirm TR may stack 3 Earth Blocks inside Storage during the match and extract all 3 in one `≤3`-block lift.

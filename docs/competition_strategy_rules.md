# ABU Robocon 2027 — Legal Championship Competition Strategy & Roadmap

**Shared Mandatory Knowledge Base** (replaces all pre-audit `155/195/225-from-L1` plans in `docs/plans/opus_championship_plan.md`).

> **MANDATORY NOTICE:** **S-155, S-195, and any S-225 strategy placing Earth or Sky Blocks on Level 2 while BR stands on Level 1 are ILLEGAL** under Official **Rule 3.5.4 (p.12) + FAQ 3l, 3m, 3n, 3o** (Failure / Forced Retry). All work on L2-from-L1 is permanently cancelled.

---

## 1. Strategic Reassessment of All Legal Openings (`O1–O8`)

| ID | Legal Mechanism | Rule / FAQ Basis | Point / Time Impact | Risk & Constraints |
|---|---|---|---|---|
| **O1** | **Pre-arrange Storage during 1-min setup** | `4.1.3` (p.14), `FAQ 4a` | Isolating target 2-high stacks at SE corner (`-3.5, 2.7`) with `≥0.15 m` side clearance cuts grasp alignment latency & eliminates `6 cm` neighbor-knock risk | Zero robot complexity; human pit setup within 60 s. Must stay `≤2` high & inside `1000×2000 mm` |
| **O2** | **Start Zone Swap** | `4.1.2` (p.14), `FAQ 5d` | Current layout (`BR` inner closer to ramp, `TR` outer) already saves ramp contention latency | Re-verify `y` offsets inside `700×700` (`C3`) |
| **O3** | **BR Entry via L1 Stairs** | `4.3.2` (p.15), `FAQ 3a/3b` | `~9 m` shorter than ramp; avoids `20–45 s` TR–BR ramp conflict | Four `150 mm` steps; low priority unless BR arrival becomes bottleneck |
| **O4** | **TR 3-Block Carry (2 Earth + 1 Sky Tray)** | `3.4.3` (p.12), `6.3` | Eliminates dedicated `~60.7 s` Sky trip by piggybacking 1 Sky on T1/T2 | Passive Sky tray must respect `11.6` (`≤1400×1000×1200`), protect Sky from Ground touch (`6.3`), & preserve `I-SKY` orientation |
| **O5** | **Opponent Sky Flipping (L1 Shared / L2)** | `3.5.7, 3.5.8` (p.12), `9.3.2` (p.24), `FAQ 3s, 6e` | **`±40` (`80`-pt swing) on L1 Shared; `±80` (`160`-pt swing) on L2** + Tie-breaker `9.3.2` with **0 TR time** | Requires `FAQ 6e` Shared Priority clear, **no drop/collapse** (`6.3/6.6`), return to **same tower** (`3.5.8`). Huge ROI in idle windows (`74–84 s`, `117–144 s`) |
| **O6** | **Exclusive-Spot Protection** | `6.1.2, 3.5.7, 8.3` | Bare Earth stack (`10+20=30` L1 / `20+40=60` L2) on Exclusive spot cannot be entered or stolen by opponent | Never leave an un-crowned bare Earth stack on L1 Shared or L2 (`+40`/`+80` gift + Mandate tower for opponent!) |
| **O7** | **Full Physical L2 Climb (`300 mm` sheer wall)** | `§2 Level 2` (Redline p.2,33), `3.5.4`, `FAQ 3l` | Unlocks **L2 2× points** (`20/40/80` = `140`/tower) & Mustika (`+250`) | V1.1 has **no stairs**; requires `A7-b` sheer `300 mm` climb/descend proof + `1.18 m` height cap (`C2`) |
| **O8** | **Sanctuary Mandate + Mustika** | `3.6` (p.13), `8.5` (p.23), `9.3.1` | **`+250 pts`** + **Tie-breaker #1 (`9.3.1`)** | Requires ≥2 standing Complete Towers (≥1 Shared), TR wait outside Mustika Shared until Mandate (`FAQ 3t/6h`), direct mid-air TR→BR handover (`3.4.5`, `FAQ 3h`), and L2 climb to Central Pillar (`z_top=1.70 m`, receptacle `0.805 m` above L2 within `1.20 m` BR height `C2`!) |

---

## 2. Quantitative Re-Comparison of Competition Strategies (180s Budget)

| Strategy | Composition | Max Legal Score | Current 180s Feasibility | 2v2 Exposure / Vulnerability | Status |
|---|---|---|---|---|---|
| ~~`S-155 / S-195 / S-225 (L1→L2)`~~ | Placing on L2 from L1 | Invalid | — | Failure (`FAQ 3m–3o`) | **ILLEGAL — REJECTED** |
| **`G4-125+` (Compliant Fallback)** | `L1_S` Complete Tower (`5×3 + 10+20+40 = 85`) + `L1_N` 2-Earth (`5×2 + 10+20 = 40`) | **125 pts** | **YES** (Sky ~171.8 s in baseline; re-time after `C1–C9` fixes) | **Zero stealing risk** (100% Exclusive spots). Vulnerable to opponents completing `>125` | **Mandatory Certified Fallback (`M3-0`)** |
| **`G4-125` + Opportunistic Flip (`M3-1`)** | `G4-125` + flipping any opponent-completed Sky on L1 Shared (`+40`) | **125–165+ pts** | **YES** (uses BR idle `74–84 s` & `117–144 s`) | `80`-pt 2v2 swing on L1 Shared; must obey `FAQ 6e` priority | **High-ROI 2v2 Layer (`M3-1`)** |
| **`S-170` (Dual Exclusive L1 Towers)** | `L1_S` Complete + `L1_N` Complete (`2 × (15+70)`) | **170 pts** | **NO at current cycle times** (4 BR ops `28.6+33.4+25.1+25 ≈ 112 s` + first arrival `≥45 s`; 2nd Sky at `136–144 s` pushes last Sky to `194–203 s`) | **Zero stealing risk** (100% Exclusive spots!). Unlocked **if BR op ≤ `22 s` AND TR delivers 2 Sky by `110 s` (`O4` tray)** | **Primary Solo/Floor-Safe Championship Target (`M3-2`)** |
| **`S-155L` (Physical L2 Stack)** | `L1_S` Complete + L2 spot 2-Earth placed **on L2** | **155 pts** | **Borderline** (needs climb + place + climb-down inside `~55 s` BR window `84–144 s`) | **HIGH 2v2 RISK:** Bare L2 Earth stack lets opponent crown Sky (`+80` + Mandate)! Only use in solo or vs non-climbing opponents | **Disabled by default in 2v2 (`M3-3`)** |
| **`S-170M` (Mandate Dual)** | `L1_S` Complete (`70+15`) + `L1_SHR_S` Complete (`70+15`) | **170 pts + Mandate** | Requires `M3-2` speedups (`BR ≤22 s`, `O4` tray) | Shared tower can be flipped (`±40`), **but Mandate stays permanently unlocked (`3.6.2`)** | **Bridge to Mustika (`M3-3`)** |
| **`S-420+` (Mustika)** | `S-170M` + TR/BR Direct Mustika Handover + L2 Climb Enshrine (`+250`) | **420+ pts** | Needs `S-170M` fast (~`125–135 s`) + TR Mustika run + L2 sheer climb (`A7-b`) + `1.18 m` height reach to `0.93 m` jaw center | Ultimate championship ceiling; tie-breaker #1 (`9.3.1`). Fallback dynamically to `S-170M` + flips if time/opponent blocks Mustika | **Ultimate Ceiling (`M3-3`)** |

---

## 3. Why `S-170` Timing Bottleneck Happens & Exact Unlock Conditions

Current baseline bottleneck breakdown (`G4-125` telemetry):
1. TR dedicated Sky trip takes `~60.66 s` (`83–144 s`).
2. Even with `O4` 3-block tray on `T2`, 2nd Sky arrives at `~136 s`, plus `~25 s` BR Sky op + stacking delay → `194–203 s` (> `180 s`).
3. **Both unlocks are mandatory to fit `S-170` safely inside `≤176 s`:**
   - **BR cycle compression:** reduce average BR Transfer-pick → Build → Return op from `28–33 s` down to **≤ 22 s** (4 ops = `88 s`).
   - **TR `O4` Sky-tray delivery:** bring 1st Sky with `T1` (`~45–50 s`) and 2nd Sky with `T2` (**both Sky Blocks delivered by `≤110 s`**), enabling simultaneous/tightly pipelined `T1`/`T2`/`T3` execution (`130–160 s` completion, leaving `20+ s` margin for `M3-3` Mustika / flips!).

---

## 4. Phased Implementation Roadmap (`M3-0` → `M3-3` → `M5`)

### Phase `M3-0` — Blocking Compliance Hotfix (Prerequisite to ALL optimization)
1. Revert/remove illegal `S-155` L2-from-L1 edits in `br_node.cpp` (keep verified `-0.03 m` COM improvement if FK/start-zone checks pass).
2. Implement **`C1`–`C9` (+ `C12` validation)** from `docs/rulebook_compliance.md`:
   - `C1/C4/C8/C9` (Judge + `field_spec`): strict `3.5.4/FAQ 3m–3o`, `FAQ 8b` rotated containment inside `500×500`, clean `held_by`, full arm/jaw area projection & post-L1 corridor revocation.
   - `C2` (`generate_robots.py` + `br_node.cpp`): `M3-0` lowers `lift_joint` max `0.63`, `upper_jaw` `0.50`, `+0.10 m` lower jaw reach, cleans duplicate SDF plugins; `M3-1 C2b` adjusts `upper_jaw z=0.43`, `lift_joint` cap `0.70` (`0.695` clamp) while keeping `H ≤ 1.18 m` for Sky Flip.
   - `C3` (`generate_official_world.py`): compliant Start/Retry spawn positions (`≥5 mm` clearance).
   - `C4` (`br_node.cpp`): aim at true Spot centers `(∓2.720, ±2.720)`, `8° = 0.14 rad` away from barrier on Exclusive bottom Earth (`FAQ 8b` compliance inside `500×500`).
   - `C5` (`Robocon2027.stl` + `planner_nav.cpp` + `br_node.cpp`): delete non-existent V1.0 L1→L2 step cleanly.
   - `C6/C7` (`generate_official_world.py` + `tr_node.cpp` + `br_node.cpp`): 12-block Figure 4 split-color Sky world + RGB-D Sky orientation (`I-SKY`: face team color `+x_team` in Transfer within `±15°`).
3. **Gate `M3-0`:** `5 Red + 5 Blue` GUI runs on compliant V1.1 world (`12` yellow Sky, no L2 step, `±5%` geometry / `±20%` mass checks), **100% ≥ 125 pts**, `0` Failures/Forced Retries/Voluntary Retries/`needs_review`/`6.x`/`V11_NONEXISTENT_STEP`, max BR height `≤ 1.18 m`, every Sky `≤ 172.0 s` & median `≤ 168.0 s`, `[TR sky_ref] -> phase 0->1 ≤ 2.5 s` (no repivot) in `≥4/5` per team, first-try `[TR grasp] ok=1`, `0` `[BR backup drop]`, `<2` `[BR pick guard]`; plus `1× competition_ws Red` (`≥125, Sky ≤ 176 s`) and `1× G1 stack_mode=false Red`, and all C++ (`≥43/43`) & pytest (`4/4`) suites green.

### Phase `M3-1` — `C10` PriorityTracker, `I-SKY` Bicolor & `C2b` 180° Sky Flip
- Implement **`C10` (FAQ 6e priority tracker)** in Judge & BR `SharedAreaClear` sensor-based shared-entry gate (`7` unit tests + `5` `--robots both` scenarios).
- Complete `I-SKY` (`--sky-visual bicolor`, `LocateGroundSkyBicolor`, TR wrist roll `ψ_w`, BR Transfer color guard, `96/96` unit + `3+3` GUI + `6/6` `--sky-orient-perturb`).
- Implement `C2b` BR lift/upper-jaw geometry + `scripts/check_br_flip_fk.py` (`H ≤ 1.18 m`) + safe in-place `180°` Sky Flip (`10/10` blue-up pass + `3/3` red-up decline gate).

### Phase `M3-2` — Cycle Compression & `O4` Tray → Certified `S-170`
- Apply `O1` optimized setup layout, `O4` TR passive Sky tray (`T1 = 2 Earth + 1 Sky`, `T2 = 2 Earth + 1 Sky`), nav/lift/jaw overlap (`NavLimits` tuning), BR op `≤ 22 s`.
- **Gate `M3-2`:** `10 Red + 10 Blue` GUI runs **`≥ 170 pts`**, last Sky `≤ 176 s`, `0` violations, G1 regression pass.

### Phase `M3-3` — Sheer `300 mm` L2 Wall Climb & Mustika (`S-170M` / `S-420`)
- Design & pass **`A7-b` 300 mm sheer wall climb gate** (`10/10` empty up, `10/10` 2-Earth up, `10/10` climb down, `≤ 15 s`, `pitch < 0.30 rad`, `H ≤ 1.18 m`).
- Upgrade `S-170` → `S-170M` (one exclusive + one shared tower for permanent Mandate `3.6.1/3.6.2`) → **Mustika handover + L2 Enshrine (`S-420`)** with adaptive time/score fallback:
  - Always prioritize Certified Exclusive baseline + Shared Mandate/Flip or Mustika based on elapsed match time & RGB-D/LiDAR-observed opponent state (no forbidden ground truth / TR↔BR comms!).

### Phase `M5` — Competitive 2v2 Scrimmages & Final Independent Review
- `--robots both` 4-robot GUI scrimmages (`≥3` baseline vs mirror + aggressive opponent variants: early tower race, shared contest, Sky flip defense/counter-flip, blockage recovery).
- Independent final verification by **Claude Opus 5.5 High** → **FINAL PASS**.

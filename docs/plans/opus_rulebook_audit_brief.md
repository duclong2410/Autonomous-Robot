# MANDATORY COMPLETE RULEBOOK AUDIT BRIEF (for Claude Opus 5.5 High)

All official Robocon 2027 documents have been downloaded and extracted into `docs/official_rules/`:
- `docs/official_rules/extracted/ABU_Robocon_2027_Rulebook_V1.1-1.txt` (31 pages)
- `docs/official_rules/extracted/ABU_Robocon_2027_Appendix_V1.1-1.txt` (10 pages) + PNGs `docs/official_rules/appendix_pages/page-01.png`..`page-10.png`
- `docs/official_rules/extracted/ABU_Robocon_2027_Rulebook_V1.1_Redline-1.txt` (35 pages)
- `docs/official_rules/extracted/ABU-Robocon-2027-FAQ-Version-1.0.txt` (12 pages)
- `docs/official_rules/extracted/theme_page.txt`, `technical_page.txt`, `rulebook_page.txt`, `home.txt`

## Critical Initial Finding Already Observed
- **FAQ Version 1.0 Items 3m, 3n, 3o (Rule 3.5.4)** explicitly state:
  - *"3n: Does Rule 3.5.4 also apply when placing an Earth Block in L2? -> **Yes.**"*
  - *"3o: May BR place an Earth Block on a Building Spot in the L2 Shared Area while it is on Level 1? -> **No. BR must be physically present on Level 2 to place any block on a Building Spot in the L2 Shared Area.**"*
  - *"3m: If BR places an Earth Block under the same conditions, a Failure will be declared. Any invalid blocks will be removed."*
- Our simulator `src/robocon_judge/src/judge_engine.cpp:338-351` only checked L2 BR presence for Sky Block — **a real judge/rule discrepancy! Thus M3 S-155 (L2 Earth from L1) MUST be halted/flagged as ILLEGAL under official FAQ 3n/3o.**

## Required Complete Audit (Read Every Page, Drawing, Table, Redline & FAQ!)
You MUST study all 4 PDFs (including Appendix drawings `page-01.png..page-10.png`) and Theme/FAQ pages thoroughly, and compare against `config/field_v1_1.yaml`, `config/rules_v1_1.yaml`, `scripts/generate_robots.py`, `scripts/generate_official_world.py`, `src/robocon_core/src/field_spec.cpp`, `src/robocon_judge/src/judge_engine.cpp`, `src/robocon_judge/src/robocon_judge_node.cpp`, `src/robocon_mission/src/{tr_node,br_node,mission_base}.cpp`.

Deliver TWO detailed structured outputs (with **exact Rule numbers, Page numbers, FAQ item IDs, and Redline diffs**) so Antigravity can write `docs/rulebook_compliance.md` and `docs/competition_strategy_rules.md`:

### Part A -> For `docs/rulebook_compliance.md`
1. **Robot Design & Mechanical Constraints** (start/extended dims, weight, autonomy, Start/Retry Zones freedom — note Rule 4.1.2/4.1.3 Storage setup strategy & Start Zone swapping, sensors, actuators, communication bans).
2. **Operating Areas & Movement Restrictions** (TR/BR permitted zones, Ground/Ramp/Transfer/Stairs/L1/L2, vertical projection Rule 4.3.3, L2 stairs vs step dimensions from Appendix drawings!).
3. **Object Handling & Tower Construction** (carry limits, multi-block stacking/placing FAQ 3k, Earth vs Sky rules, L2 presence definition FAQ 3l, Transfer rules/handoff, pushing/dragging bans).
4. **Scoring, Retries, Violations & Disqualification** (Failure 5.1.4 vs Forced Retry 6.1-6.6 vs Voluntary Retry, tower protection radius, DQ 7, Tie-breakers 9.3).
5. **Shared-Area Competition & Sky Flipping** (3.5.5-3.5.8, stealing/flipping Sky, protection of opponent Earth blocks, interference 6.5/6.6).
6. **Sanctuary Mandate & Mustika** (3.6, 4.5, when Mustika may be touched/lifted, handoff, Central Pillar dimensions, 3.6.6 supply).
7. **Official Rules vs Simulator/Code Compliance Audit** (every discrepancy across `judge_engine.cpp`, `robocon_judge_node.cpp`, `field_spec.cpp`, `Robocon2027.stl`, `generate_robots.py`, `generate_official_world.py`, `tr_node.cpp`, `br_node.cpp`, flagging any compliance gaps in G4 125 baseline — e.g. check **TR Start `y`/height**, **BR dimensions `<=0.70` and extended `<=1.40x1.00x1.20` during carry/lift**, **`br_node.cpp` L2 stairs/step contact**, **Start/Storage configuration Rules 4.1.2-4.1.3**, **Carry limit 3-block vs 2-block**, **Tie-breakers**!).
8. **Ambiguous Rules Requiring Instructor Clarification**.

### Part B -> For `docs/competition_strategy_rules.md`
1. **All Legal Strategic Opportunities** found in Rulebook V1.1 + Appendix + Redline + FAQ (e.g., **Rule 4.1.2 swapping TR/BR Start Zones?**, **Rule 4.1.3 custom Storage block stacking/arrangement of 20 Earth Blocks?!**, **TR carrying 3 blocks legal bounds (`lift<=1.20m`)?**, **BR Stair vs Step climb to L2 (`L2_SW/SE/NW/NE` 2x points + `S-225` vs `L1_S + L1_SHR_S` 170+Mandate vs `125` B-S2)**, **Sky layout Figure 4 chessboard (`sky_01..12` in Appendix/Rulebook!)**, **Shared L1_SHR_S / L2 stealing/defending**, **Tie-breaker optimization**!).
2. **Reassessment of Baseline (`G4 B-S2 125 pts`) & Proposed Strategies (`S-155`, `S-195`, `S-225`, `170+`)**:
   - Explicitly flag S-155 (L2 Earth from L1) as **INVALID** per FAQ 3n/3o.
   - Verify whether `G4 125 pts` (`L1_S` 2E+Sky + `L1_N` 2E) is **100% legal & compliant** across every page/FAQ/Appendix dimension (or flag any minor compliance bug to fix!).
   - Recommend the **new legal Championship Strategy & M3 Roadmap** with First-Time-Right specs!

Be thorough and cite exact rule numbers, page numbers, FAQ items, and Appendix figures/dimensions. Do NOT modify files (read-only advisor).

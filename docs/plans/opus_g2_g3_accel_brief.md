# Opus Brief — G2 & G3 Specs + Short Targeted Tests (Accelerated Mode)

Mode: **ACCELERATED COMPETITION DEVELOPMENT MODE** (Caveman terse technical style: exact file:line, constants, code, metrics; zero filler). M4 (lecturer remote server) is PAUSED until further notice.

## Current State
- Applied all G1 fixes (`docs/plans/opus_g1_fix_directives.md`) to `tr_node.cpp` & `br_node.cpp`.
- Built Release cleanly; `43/43 C++ + 4/4 pytest PASS`.
- `g1_red99` (`180s` GUI) is currently running in background.

## Request (Prepare While G1 Runs)
Inspect real source (`tr_node.cpp`, `br_node.cpp`, `robot_controller.hpp`, `generate_robots.py`, `judge_engine.cpp`, `scripts/run_match.py`, `config/rules_v1_1.yaml`) and return exact, directly implementable specs:

1. **Targeted Short Test Protocol (< 50s/run for G2 & G3)**:
   - How to run fast ~35-55s targeted trials (`--seconds`, headless vs GUI, pose/event/trace checks) for G2 (TR 2-Earth stack carry + Transfer place) and G3 (BR 2-Earth stack pick from Transfer + Spot place) without wasting 180s per trial before G4.
   - Exact pass/fail parser assertions on `trace.jsonl`, `events.jsonl`, `tr_node.log`, `br_node.log` (`top_shift_mm <= 10`, zero Rule 5.1.4/6.4/6.6.1, tilt, slip).

2. **Exact Code Spec for G2 (`TR` 2-Earth Vertical Stack)**:
   - Verify physics/geometry of TR lifting `bottom_earth` WITH `top_earth` sitting on top (`0.60 m` tall stack): `q_open=-0.026`, `lj=0.045`, `lj_carry=0.20`, `PICK_LIFT_CHECK` (`RETRACT` before `RAISE`!), decel `<= 1.0 m/s²`, ramp entry `<= 0.35 m/s`, `ALIGN_RAMP`/`CLIMB_RAMP_TO_TRANSFER` (`pitch ~ -0.145 rad`), and `PLACE_RELEASE` release/raise/retract so `earth2` stays stacked cleanly on Transfer.
   - Exact files, line numbers, parameters, and state changes in `tr_node.cpp` / `robot_controller.hpp`.
   - Confirm exact trigger + geometry for fallback `0.60 m` tall TR jaw blades ONLY IF 10x G2 trials exceed `10 mm` top shift.

3. **Exact Code Spec for G3 (`BR` 2-Earth Vertical Stack)**:
   - Confirm legality (`Rule 3.4.4 / 3.5.2 / 3.5.3`) and `judge_engine.cpp` scoring when BR picks & places a 2-Earth stack at Spot `S` (`layer 0 -> 1` in one cycle).
   - Exact files, line numbers, parameters, and state changes in `br_node.cpp` / `robot_controller.hpp` (`OBSERVE_TRANSFER`, `PICK_TRANSFER_BLOCK` `lj=0.045->0.095`, `carry_ext=0.18`, decel `<= 1.0/1.5`, horizontal `RETRACT` in `PLACE_BLOCK` when placing 2-stack, updating `cur_layer_` straight to `2` for `SKY`).

4. **G4 Integration Notes & Early Tactic Check (>125-135 pts)**:
   - Critical deltas for G4 (`J1` Transfer exclusivity, `N-tower` cutoff & mirror `(TeamX(-2.72), +2.72)`, `J2` end-match clearance).
   - Quick table from `judge_engine.cpp`: what safe extensions above `B-S2` (125 pts: S(2E+Sky=85) + N(2E=40)) exist within 180s (e.g. 2nd Sky on N = +45 -> 170? or Zone points / L2 climb?) and whether any are worth pursuing in M3 after G4 passes.

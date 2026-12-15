# Check-in #5: TR/BR review, M2 freeze protocol, M3a plan

**Verdict:** I can't sign off on M2 yet. Of the post-fix runs, only `Red 77` is in progress, and nothing in the evidence shows a score. Every `total_score`, `transfer_deliveries`, `l1_blocks_placed` and `sky_blocks_on_top` is `None` (evidence.txt:1-14), so the extractor is reading the wrong JSON keys. `Red 76` scored 15 pts but shows `failure_count=0, needs_review=False` (evidence.txt:11). The flags alone therefore don't prove a clean run.

---

## Q1. Remaining failure modes (ranked)

### Fix before freezing (each one can stall the robot for the rest of the match)

**F1. BR pick-guard can loop forever (`br_node.cpp:382-389` ↔ `:263-345`)**
- When the guard trips, BR goes back to `OBSERVE_TRANSFER`. That phase accepts any block with y in `-1.78..-0.90` (`:317`), so it finds the same off-axis block, returns to `PICK`, and the guard trips again on the same tick.
- There is no counter, and `Transition()` resets `elapsed`, so the 18 s dock timeout (`:411`) never fires. BR stays parked at `look_tr` until 178 s.
- It gets worse: TR's next Earth goes to y≈-1.435, which overlaps a stranded block at -1.59 by about 17 cm (Earth is 0.35 m). TR then lowers onto that block and releases it in the air, which is the `Red 76` failure again.
- **Fix:** add `pick_guard_trips_`. On the second trip, dock at the clamp and run the existing south-jaw sweep (`:437-457`). On the third, go to `DONE`/skip and log it as a hard failure.

**F2. Gap between the guard band and the sweep band (`br_node.cpp:437-439` vs `:381-382`)**
- The guard lets detected y down to **-1.57** through (clamp -1.53 plus 0.04), but the sweep only covers `[-1.535, -1.475]`.
- For y in `[-1.57, -1.535)`, the jaws close symmetrically on a block up to 4 cm off-axis. `VerifyBrEarthCentered` (|l−r| ≤ 0.035, `robot_controller.hpp`, evidence.txt:98-101) then likely fails. That sends BR to re-observe, which repeats the same failed grasp at about 6 s per attempt, another livelock.
- **Fix:** change the sweep lower bound to `-1.575`.

**F3. TR fallback stop puts the block outside BR's band (`tr_node.cpp:586-591, 608`)**
- If the crest anchor never fires, TR stops through the `p.y <= -1.14` branch. Then `place_ext` clamps to 0.15, and block y ≈ stop_y − 0.45 ≈ **-1.59**, which triggers F1.
- The formula only produces -1.435 for stop_y between -0.985 and -0.945. For stop_y from -0.985 to -1.08 the block lands at -1.435 to -1.53, which is fine.
- **Fix:** if `!crest_anchored_` at the stop, reverse to y ≈ -0.98 before `PLACE_RELEASE`. At minimum, assert in the logs that `[TR slope_anchor] climb` appears before every `PLACE_RELEASE`.

**F4. TR climb timeout ends in `DONE` while still holding the block (`tr_node.cpp:592-596`)**
- TR stops at the Transfer mouth with the block raised. BR's `robot_in_transfer` checks (`br_node.cpp:300-310`) then hold BR in place permanently, and the held block scores 0 at 180 s.
- **Fix:** go to `PLACE_RELEASE` anyway, or descend and retry. Never end in `DONE` holding a load.

### Should fix (cheap; confirm with logs first)

**F5. TR can detect contact falsely while still lowering fast (`tr_node.cpp:636-639`)**
- `armed` turns on at `lj ≤ 0.18`, but the rate only drops to 0.10 below `lj 0.14`. That leaves a 4 cm band where it is armed at **0.30 m/s**. A 0.040 lag threshold equals only about 0.13 s of servo lag at that speed.
- A false `lag_contact` would hold at about 0.15 and open with the block roughly 12 cm in the air.
- From the `Red 76` numbers (lj 0.096 → 6.2 cm above), contact happens at **lj ≈ 0.034**. Expected sequence: fast phase ~1.27 s, slow ~1.06 s, stall 0.15 s, total ≈ 2.5 s against a 3.4 s timeout. That margin is fine.
- **Fix:** select the rate from `last_cmd_.lift_z` instead of `lj`, arm only at `lj ≤ slow_thresh`, and refuse to `OPEN` if an Earth stop reports `lj > 0.07` (keep lowering instead).
- **Check:** every `[TR lower_stop]` line in `Red 77` should show `reason=stall|lag_contact` with `lj ∈ [0.02, 0.06]`.

**F6. BR's "resting" height windows include a block still in TR's jaws (`br_node.cpp:288, 319-323`)**
- Earth is accepted up to 0.845 (rests at 0.775) and Sky up to 0.785 (rests at 0.70).
- The 4-frame streak only checks XY (`head<2>()`), so a block that is still descending vertically keeps the streak alive.
- **Fix:** tighten to about 0.805 (Earth) and 0.73 (Sky), after confirming the `[BR vision] raw z` bias in past logs.
- **Check:** time from `[TR lower_stop]` to `[BR vision] Transfer target` should be at least 1.5 s in every run.

### Low risk / OK as-is
- BR's `LOWER` timing is fine for every layer: about 1.0–1.4 s against a 2.5 s timeout (`:668-679`).
- `armed` and the slow rate switch at the same threshold (`:671-672`).
- The layer-1 `ready_gate=0.52` leaves at least 11.5 cm above the e1 contact point (0.405), even though `EXTEND` doesn't continue raising toward 0.60.

---

## Q2. Evidence bundle for M1+M2 PASS

1. **Freeze by commit, not by a diff hash.** 14 tracked files are uncommitted (evidence.txt:15-29), including `run_match.py`, which now starts paused and unpauses through the service (`:40-62`), plus the SDFs and vision changes. On a dirty tree, `git rev-parse HEAD` (`e106550…`) doesn't describe the code under test. Commit the fixes, then record:
   - `git rev-parse HEAD`
   - `git status --porcelain --untracked-files=no` (must be empty)
   - `sha256sum` of the installed `br_node`, `tr_node` and judge binaries
   - re-run `generate_robots.py` and show `git diff --exit-code sim/models` (proves the SDFs are regenerated, not hand-edited)
2. **Builds and tests:** Release `colcon build` log, `ctest` 43/43, pytest 4/4, all at that SHA.
3. **Runs:** declare the run IDs in advance (for example Red 78-80 and Blue 23-25), run them back to back, and count every run, with no cherry-picking. Each run directory needs a `manifest.txt` with the SHA, command line, `DISPLAY=:0`, GUI mode, and the measured RTF (≈1.0 from `gz stats`), plus `gz.log`, the node logs, and a screenshot of the final frame.
4. **Per-run pass criteria:**
   - Repair the extractor so `total_score == 85` plus the expected breakdown are actually shown (transfer 5/ea `judge_engine.cpp:589`; L1 earth1 10, earth2 20 `:595-603`).
   - `failure_count == forced_retry_count == voluntary_retry_count == 0` and `needs_review == false`.
   - No object has `held_by` set at t=180 (`:583-586`).
5. **Log greps, all zero per run:** `[BR pick guard]`, `[BR grip lost]`, `[BR backup drop]`, `[BR dock timeout]`, `reloc fallback`, `Transfer approach timed out`, `l1_reloc_skip`, `reason=timeout`, and the judge's `FAILURE`/`FORCED_RETRY`. Also include the unpause success line, which proves the clocks were synchronized.

---

## Q3. M3a plan (Path C)

**Score math:** 85 + 2 transfers (10) + earth1 (10) + earth2 (20) = **125**. Earth1 only gives 105; reaching 110 that way would need a third extra transfer.

**TR task order and t=0..20 s yield**
- Order: `SKY1(-0.40,-4.25), E0top, E0bot, E1top, E1bot, SKY2, E2top, E2bot` (`tr_node.cpp:16-23` plus a new `e2_x` column).
- Why Sky first: the Skies sit near the south start, and Earth storage (y=4.675) is next to the north ramp bottom. Picking SKY1 first fills TR's otherwise empty first trip and naturally delays TR's arrival at the ramp.
- Both robots climb the **same ramp** (BR `ramp_top (ramp_x,3.05)` `br_node.cpp:169`; TR `ramp_x` `tr_node.cpp:576`). Add a hard gate: TR may not enter `CLIMB_RAMP_TO_TRANSFER` until t ≥ (worst-case BR `ENTER_L1→OBSERVE_TRANSFER` time from the M2 logs + 2 s), or until BR is seen with x > TeamX(-2.6).
- I couldn't find the spawn poses. Verify that TR's path to SKY1 doesn't cross BR's northbound ground run (`br_node.cpp:160-162`).
- BR currently keys its target class on `cur_layer_` (`:285-287`). It needs a new `STAGE_SKY` step first and `RETRIEVE_STAGED_SKY` before the T1 Sky.
- Keep SKY2 coming straight from Transfer to the shared tower, so `L1_SHR_S` is always completed before any `L1_RED_N` work starts.

**Staging pose**
- **Hard constraint:** the judge counts any released object within **±0.41 m** of a spot center (z ≥ 0.58) as being on that spot (`field_spec.cpp:262-270`, `tol_xy=0.16`). A Sky released there before e1/e2 exist gets a **FORCED_RETRY "out of sequence"** (`judge_engine.cpp:366-371`). The Sky center must be at least 0.55 m off-axis.
- **Recommendation:** Sky center at **(TeamX(-2.72), -1.95)**.
  - It is 0.77 m north of `L1_RED_S`.
  - It is about 0.25 m clear of BR's Transfer-exit corridor (y −1.0…−1.6, `br_node.cpp:256,268`).
  - It is about 0.5 m lateral to the T1 dock pose (-2.106,-2.106).
  - BR picks it from (TeamX(-2.04), -1.95) at `TeamYaw(π)`, the same yaw and dock_dist (0.68) as the Transfer pick, at the same floor height (l1_z). That lets `PICK_TRANSFER_BLOCK` (`:378-530`) be reused unchanged.
  - Mirror for Blue. Use the costmap to confirm the actual BR footprint clearance.
- **Placing and retrieving the staged Sky:**
  - Place with `wrist_roll=0` and re-pick with `wrist_roll=0`. This keeps the orientation TR delivered, so the −90° final pitch (`:630`) still gives your colour on top (`ClassifySkyTopFace`).
  - Lower with the stall tracker, then open at 0.12/s (as in `:695`). A cube resting flat on the floor won't roll.
  - Sky on the L1 floor is safe in the judge, since Rule 6.3 only checks z ≤ 0.13 (`:285-296`). Still confirm this in the rulebook.

**Time cutoffs**
- Correction to the brief: an object held at 180 s zeros **only that object's** points (`judge_engine.cpp:582-586, 595-605`), not the whole score.
- The real gap: BR (`:147`, 178 s) and TR (`tr_node.cpp:141`, 177.5 s) freeze without opening the jaws, so a placement in progress loses that block.
- **Rule:** start an action only if `t + p95(action duration from the M2 logs) + 3 s ≤ 176`. Measure separately: pick→grasp OK, Transfer→`L1_RED_N` transit (about 4 m along the x≈-2.3 corridor), and `PLACE_BLOCK` `EXTEND→RETRACT`.
- Add a release deadline at 176 s: if BR is in `LOWER`/`OPEN_WAIT`, finish opening. If it is carrying an Earth elsewhere on L1, lower and open on the L1 floor (Rule 5.1.4 only applies to the ground floor, `:265-280`).
- An Earth1-only `L1_RED_N` is acceptable because the spot is exclusive. Never start a shared-spot layer after the cutoff.

**Go/no-go:** if the M2 logs show T2 finishing at about 155–162 s, then 125 needs about 40 s saved elsewhere (Sky-first saves roughly one empty TR transit). Measure T2 completion and the BR cycle in the certification runs before committing to the 125 target over 105–110.
# Opus 5.5 High Report — G2/G3/G4 Verdict & M3/M5 Championship Spec

Session: `term_ffdc6118-5b28-4873-b3c6-1a346465a8b2` (`7739aba0-d6cc-423b-a70c-1c01e11a4a75.jsonl`)
Date: 2026-12-15

**Verdicts:**
- **Q1 (G2/G3/G4):** Approved. Every miss is a 0.03–0.38 mm overrun of our own `check_stack_trial.py` bands; none is a judge failure. Two small conditions below.
- **Q2 (M3, 155 pts):** Approved with changes. As written the plan won't work: the dock pose, the approach direction and the lowering heights are all wrong for L2. The spec and edge-case checks are below.
- **Q3 (M5 duel):** Yes, after M3 passes 3+3. Run 3 GUI duels, not 2, against the criteria below.

## Q1: G2 / G3 / G4

**G4: PASS.**
- 6/6 runs at 125 pts, with `fail=fr=vr=0`. Sky was placed at 171.26–173.11 s, so the worst margin is 6.89 s.
- The points add up in the judge (`judge_engine.cpp:597-635`): Transfer 25 + L1_S 70 + L1_N 30 = 125.

**G2: PASS, with one check.**
- The `z_min` of 0.33962 means the stack was tilted about 14° (0.35·cos θ). The ramp alone is `atan2(0.6, 3.5)` = 9.7° (`field_spec.cpp:80`), which gives 0.345.
- **Condition:** print the TR y for the `z_min` frame.
  - If it is on the ramp (y between −0.95 and 2.75), it's the transition pitch spike. Then lower the ramp-frame band to `>= 0.330`.
  - If it is on flat floor, the top block is really tilting in the jaws. Investigate before M3.

**G3: PASS.**
- `z_max` 0.360 means the upper jaw lifts the top block about 1 cm. During carry the top block moves 10.03–10.20 mm. Final offsets are ≤ 4.6 mm.
- The judge's own tolerances are ±0.06 m in z for a layer (`judge_engine.cpp:315,321`) and 0.25 m in xy for displacement (`:207`).
- **Recommended checker change:** G3 carry shift ≤ 15 mm, final ≤ 10 mm, z band [0.335, 0.365]. Write the reason in the script. If the maximums keep rising from batch to batch, treat that as a real regression.

**Open item:** the brief files Blue's `lidar_ref` 0.008 vs `lidar_ref2` 0.004 extra re-dock under "resolved", but no fix is described. Confirm whether it was fixed or accepted.

## Q2: M3 shared L2 Earth stack

**Scoring checks out in code.**
- Earth points belong to the block's color (`judge_engine.cpp:313,603-611`), so a red block counts for Red on any spot.
- L2 doubles points (`:602`), giving 20 + 40 = 60. Total: 25 + 70 + 60 = **155** ✓.
- Rule 3.5.4 (BR must be on L2) is only checked for Sky (`:338-351`).

**Blocker before coding: confirm the rule.** The judge is our own implementation, and the official rulebook is not in the repo. Check the official text of 3.5.4 / 3.5.x: is the BR allowed to place an *Earth* block on L2 while standing on L1? If not, this +30 pts is not real.

### What the brief gets wrong

1. **The west dock at x = TeamX(−1.84) will collide.**
   - The BR chassis is 0.56 m long, centered at +0.02, so its nose is at +0.30 (`generate_robots.py:381-384`). That puts the nose at −1.54, only 4 cm from the L2 wall at x = −1.5.
   - −1.84 is also exactly on the edge of the inflated L1 costmap (`planner_nav.cpp:118`).
2. **Reusing the current dock math sends the BR to the wrong place.** For x = −1.25, `is_excl` is false and `sy = +1` (`br_node.cpp:816-819`). The dock lands at (−1.759, **−0.741**), inside the inflated L1→L2 step zone (`planner_nav.cpp:119`).
3. **Approach from the SW diagonal instead.** L2_SW sits in L2's SW corner (the spot spans −1.5..−1.0 in both x and y).
   - Dock at standoff 0.74 → (−1.773, −1.773), facing NE. The L2 corner is then 0.74 − 0.354 = 0.386 m from BR center, leaving **8.6 cm** of nose clearance.
   - Pre-dock at 1.08/√2 → (−2.014, −2.014). That is outside the L2 inflation ✓ and 0.91 m from the L1_S tower ✓.
4. **Raise the lift before the final glide.** With `carry_ext` 0.14, the block's front face is 0.635 m ahead of BR center. It crosses the L2 corner once the BR is within 0.99 m of the spot. The block bottom (relative to the L1 floor) is lj − 0.055. To be 4 cm above L2 (+0.30), lj must be **≥ 0.40** before the glide starts.
5. **Lowering is hard-coded for the L1 floor** (`br_node.cpp:978-979`). On L2 every height needs +0.30.

### Code changes (`br_node.cpp`, stack mode only)

```cpp
// :26
spot_targets_[1] = {TeamX(-1.250), -1.250, 0.90};   // L2_SW / L2_SE (field_spec.cpp:33,35)

// helpers near :115
bool L2Spot() const { return spot_targets_[static_cast<size_t>(ActiveSpot())].z() > 0.75; }
double SpotDz() const { return spot_targets_[static_cast<size_t>(ActiveSpot())].z() - 0.60; }  // +0.30 on L2

// :813-822
const bool l2 = L2Spot();
const double dock_standoff = l2 ? 0.74 : ((cur_layer_ == 2) ? 0.68 : 0.72);  // L2: corner gap 8.6 cm
...
double sx = ..., sy = ...;            // keep existing
double yaw_dock = ...;                // keep existing
if (l2) { sx = (team_ == Team::RED) ? -1.0 : 1.0; sy = -1.0; yaw_dock = TeamYaw(0.25 * M_PI); }  // SW/SE diagonal

// :852 top of final-glide branch
if (l2 && JointPos("lift_joint", 0.0) < 0.40) {   // block bottom >= L2 top + 4 cm before crossing corner
  last_cmd_.linear_v = 0.0; last_cmd_.angular_w = 0.0;
  last_cmd_.lift_z = std::min(0.46, last_cmd_.lift_z + 0.20 * dt);
  break;
}

// :888
active_place_ext_ = L2Spot() ? (0.74 - 0.32) : ((cur_layer_ == 2) ? 0.42 : 0.40);  // lower jaw at 0.32+ext

// :978-979
const double dz = SpotDz();
const double target_actual = ((cur_layer_ == 0) ? 0.055 : ((cur_layer_ == 1) ? 0.405 : 0.690)) + dz;
const double floor_cmd = ((cur_layer_ == 0) ? 0.02 : ((cur_layer_ == 1) ? 0.34 : 0.675)) + dz;
```
- Check that `TeamYaw` mirrors as π − yaw. Blue's dock is (+1.773, −1.773), which must face NW (0.75π).
- At layer 0 the lift is left alone, so the 0.46 from the gate carries through EXTEND.
- During RETRACT_BACKUP the lower jaws stay at about lj + 0.06 = 0.415, above L2's 0.30 ✓.
- G1 (`stack_mode=false`) is unaffected: the spot change is only in the `stack_mode_` branch, and `dz = 0` on L1.

Also update `check_stack_trial.py` with an L2 G3 mode: spot (TeamX(−1.25), −1.25), bottom block at z 1.075, top block at 1.425.

### M3 edge-case checks (each run, from the trace and logs)

1. **Judge events:** `TOWER_LAYER earth1/earth2` on `L2_SW` (Blue: `L2_SE`). `score.json` shows `l2_block_points=60`. No `5.1.4` or `6.6.1` events.
2. **Corner clearance:** at dock, the BR pose's distance to (TeamX(−1.5), −1.5), minus 0.30, is ≥ 0.06 m.
3. **Edge clearance:** in every frame where a held block's xy is over L2 (|x|, |y| ≤ 1.5), its bottom z (z − 0.175) is ≥ 0.92.
4. **Final position:** the bottom block's xy is within ≤ 0.05 m of the spot center. The spot is flush with the L2 edges, so the margin is only 0.075.
5. **No regression from the shared diagonal.** The L2 dock and the L1_S Sky dock sit on the same diagonal.
   - After the L2 backup (≤ 0.45 m), the BR's rear must stay ≥ 0.25 m from L1_S's corner block, which is about 0.32 m away.
   - No `6.6.1` on either tower during the Sky job.
6. **Timing:** Sky placed ≤ 174 s. The ~12 s saving claimed in the brief must actually show up in the logs.
7. **Regression runs:** 1× G1 per team, plus a 3+3 GUI M3 gate at 155 pts with `fail=fr=vr=0` and `needs_review=false`.
8. **Unit test:** add a judge test in `test_judge_engine.cpp` for a red stack on `L2_SW` scoring 60 with the BR on L1.

## Q3: M5 2v2 duel

Run **3 GUI duels**: `--robots both --disable-mustika --stack-mode`, 180 s. Two is too few to catch a 1-in-6 failure. Start only after M3 passes.

**Pass criteria, per duel:**
1. **Scores:** each team scores its solo baseline (155, or 125 if M3 is not merged), with `fail=fr=vr=0` and `needs_review=false`. No `6.5`, `6.6.1` or `4.4.1/6.3` events. Red and Blue totals are equal.
2. **Robot separation:** the closest distance between a Red and a Blue robot over all frames (`poses`) is ≥ 0.70 m.
   - The risky spot is the Sky area. Red uses `sky_04` (−0.40, −4.25) and Blue `sky_06` (+0.40, −4.25): exactly 0.80 m apart.
   - Each TR is about 0.30 m half-width, plus jaws opening up to ±0.24 m. The two TRs pick Sky at the same task index, so at nearly the same time.
   - **If below 0.70 m:** delay Blue's TR Sky pick by about 2 s, or have each team pick from its outer side.
3. **Timing symmetry:** Red and Blue Sky placement times differ by ≤ 2 s. Each Sky placement is ≤ 174 s.
4. **SLAM:** no pose jump > 0.10 m in either team's SLAM, because each robot sees the other in its lidar. Log the opponent's points in the scan when robots are within 1.5 m.
5. **Real-time factor:** RTF ≥ 0.9 for the whole match. Four robots with lidar and RGBD run in GUI. If RTF drops, re-run headless and compare scores.
6. **L1:** the BRs stay on their own side of x = 0. L2_SW and L2_SE are 2.5 m apart with the central pillar between them; still confirm no opponent comes within 1.05 m of a tower, since that radius sets who gets blamed in `6.6.1` (`judge_engine.cpp:221`).

Any single cross-team event fails the duel. Fix it before Final Review.

I answered all three. Short version: the Defect #1 and #2 fixes as proposed shouldn't be merged, and Blue 25 and Blue 26 have two separate causes in `PLACE_BLOCK`, not one.

**Frame note that affects Q1 and Q2:** the models are SDF 1.9 and no link uses `relative_to`, so link poses are measured from the model origin, which sits at floor level (wheels at z=0.08 with r=0.08). The jaw height is therefore `floor + 0.13 + lift`. Base_link's 0.12 should not be added. The pick values confirm this: Earth pick at lift 0.050 puts the jaw centre at floor+0.18, against an Earth centre of +0.175.

---

## Q1 — What moved the towers

### Blue 25: `eb01` dragged `eb11` during EXTEND (the BR chassis never touched it)

- **How `eb11` moved:** 9.5 cm straight along BR's heading and 2.6 cm sideways, at the same speed as `eb01` (0.478 → 0.706 m forward of BR). It stopped as soon as the extend stopped (~106.0). Its z rose 4–5 mm, so the push came from the top.
- **Nothing else could reach it:** lift, extend and wrist links have no collision geometry. The chassis nose is at +0.30 and `eb11`'s near face is at +0.597. Measured lift was ≥0.50 (`br_node.cpp:611-612`), so the jaw bottoms were at ≥1.16, well above `eb11`'s top at 0.950. Only `eb01` was in range.
- **Why `eb01` was low:** it was 6.7 cm below the jaw centre (1.163 vs ≥1.23), so it had slipped in the jaws on the way over. Its bottom was only 3.8 cm above `eb11`. A nose-down tilt of about 13° closes that gap.
- **What happened next:** `eb01` (z rising 1.163 → 1.193) rode across `eb11`'s top. Block-to-block friction is about μ=10, so it pulled `eb11` along. Red 78 shows the same pattern, so this is systematic.
- **Root cause:** at layer 1, EXTEND starts as soon as measured lift reaches 0.50. That height has no margin for a block that has slipped in the jaws.

**Fix (`br_node.cpp:645`, add before the extend ramp):**
```cpp
if (cur_layer_ == 1) {
  last_cmd_.lift_z = std::min(0.70, last_cmd_.lift_z + 0.30 * dt);   // ~0.064 sag under Earth -> ~0.64 actual
  if (JointPos("lift_joint", 0.0) < 0.62) { last_cmd_.extend_x = std::min(last_cmd_.extend_x, 0.16); break; }
}
```
- This gives ≥15.8 cm of clearance even with the observed 6.7 cm slip.
- LOWER then needs ~1.0 s to get from cmd 0.70 down to ~0.465 (Red 81's stop was cmd 0.465 / lj 0.402), which fits inside the 2.5 s timeout.

### Blue 26: the Sky LOWER target pushes the jaws into `eb01`'s top

- **How the tower moved:** it tilted as one piece about its bottom edge on BR's right side.
  - A ~7° tilt predicts 9.7 cm sideways at Sky height (observed 9.7), 6.4 cm at `eb01` (observed 7.3) and about +2 cm rise for `eb01` (observed 2.5).
  - The tilt lasts exactly as long as the RAISE_CLEAR stroke (0.58 → 0.87 m at 0.40 m/s ≈ 0.7 s), then the tower falls back.
- **The target can't be reached:** `target_actual 0.575` (`:685`) puts the jaw bottom at 0.73 + 0.575 − 0.04 = 1.265 m once the wrist is pitched. That is 3.5 cm below `eb01`'s top (1.30).
  - While the jaws grip the Sky, they sit at ±0.100–0.114 m from centre, which is inside `eb01`'s footprint.
  - So layer 2 always ends by stall or lag_contact, with the 300 N lift pressing the soft jaws (kp=1e4) into `eb01`'s top.
  - The stop hold of `lj+0.003` (`:698`) barely relieves that pressure.
- **Why it tips to the right:** OPEN_WAIT drags the loaded jaw bottoms across `eb01`'s top.
  - `eb01` is 2.75 cm to BR's right, so the left jaw slides off after 4.75 cm.
  - The right jaw stays on top until its stroke reaches −0.0175, so the net pull is to the right.
  - When RAISE unloads it, that stored load flicks the tower's top to the right, which matches the tilt.
- **How to confirm:** in the blue_26 `br_node.log`, the `[BR lower_stop] layer=2` line should show `reason=stall|lag_contact` with `lj≈0.60–0.61`. If it shows `reason=target`, this explanation is wrong.

**Fix:**
1. `:686` layer-2 `floor_cmd`: 0.520 → **0.585**, so the lift can't command the jaws into `eb01`.
2. `:698` for layer 2: `hold = lj + 0.012` on a stall or lag stop. This takes the load off the jaws before they open; the Sky drops ≤1.2 cm.
3. `:715-716` for layer 2: the open check becomes ≤ **−0.040**. That gives 2.25 cm clearance on the right side instead of 1.25 cm.
4. `:732`: raise the first 0.05 m at 0.12 m/s, then 0.40 m/s. That's ~1.0 s total, inside the 1.6 s timeout.

I agree with not touching `wrist_roll`.

## Q2 — Checking the proposed fixes for Defects #1 and #2

**Defect #1 (`y<−0.76 && (dim>0.42 || z>0.855)`): don't merge it as written.**
- **The "artifact" looks like a real block.** It is cls=EARTH_RED at z=0.771 (a resting Earth block sits at 0.775) with block-sized dimensions. A 0.35 m block centred at y=−0.676 spans −0.85 to −0.50, straddling the Transfer edge. To confirm, check the judge pose of `earth_red_*` at t≈47.
- **It wouldn't fix Red 80.** At t=174 the wait is triggered by rule 1 (`:293-300`), not rule 2.
  - The detection `(0.37, 0.73, 0.29)` at (−3.085, −1.608) is two adjacent Earth blocks merged into one 0.73 m cluster.
  - That cluster also fails the candidate filter `maxdim ≤ 0.52` (`:320`).
  - The block at the mouth fails the candidate window y∈(−1.78, −0.90) (`:319`). Red 80 would still score 15.
- **It creates a new risk.** `y<−0.76` removes protection for exactly the mouth band that rule 2 exists for, where the TR chassis backs out.
- **Use instead:**
  - At `:304`, replace `dims.maxCoeff()>0.25` with `(z > max_resting_z || dims.maxCoeff() > 0.44)`. Resting blocks stop blocking BR; blocks held up in TR's jaws and the TR chassis still do.
  - Add a time limit on the wait: a blocking detection that stays still (<3 cm) for more than 8 s is ignored.
  - For a merged cluster, set the pick point to the centre shifted toward BR along its long side by `(L/2 − 0.175)`.
- **Other regressions:** none to the costmap, the Transfer logic or the height oracle. These are vision-gating changes only.

**Defect #2 (`lift_joint` lower −0.085, Sky pick −0.070): reject it.**
- **It hits the floor.** With the correct frame, those values put the jaw bottom 2.5 cm and 1.0 cm below the floor (`generate_robots.py:517/575`). The jaws would scrape the Transfer floor (μ=8) while closing, and the lift would stall on the floor.
- **The grip height is already right.** At −0.045 the jaw covers floor+0.015 to +0.155, so 14 cm of the 20 cm Sky is held. That's the most a 0.14 m jaw can hold.
- **The height oracle isn't affected**, since only the lower limit changes. The floor collision is the real problem.
- **The slip comes from elsewhere:**
  - Sky should have been at 1.007 when the grip was confirmed (lift 0.262) but was at 0.963. It had already slipped 4.4 cm during the lift, before any retract.
  - The clamp is ~54 N/side (stroke 0.130 vs contact at 0.085). Friction capacity is ~860 N against a 2.2 N load, so friction isn't the limit.
  - That points to the light 0.22 kg block being squeezed out between soft kp=1e4 jaws.
  - Red 81 lost its Sky 15 s after the grip and Blue 24 after 3.3 s, in different phases. That also suggests the clamp itself is unstable rather than one bad motion.
- **Next step:** one headless instrumented run that logs `sky_z − (0.73 + lift)` every 0.1 s, as an A/B of Sky stroke 0.130 vs ~0.105 and closing speed `jaw_rate` 0.25 vs 0.12. Lowering the retract rate from 0.16 to 0.12 is harmless but unproven.

## Q3 — Other things to include before certification

1. **Dock distance errors become stacking offsets.** BR stopped 0.772 m from the tower in Blue 25 and 0.669 m in Blue 26; the design is 0.72. With a fixed `ext_target=0.40`, Blue 25's `eb01` would have landed 6.6 cm short even without the push. Set `ext_target = clamp(d_meas − 0.32, 0.34, 0.46)` from a vision measurement of `earth1` taken just before EXTEND.
2. **Judge bug:** the Rule 6.6.1 events for `L1_BLU_S` in the Blue runs are tagged `team:"red", robot:"unknown"`. Fix the attribution before certifying.
3. **Earth blocks also slip in the jaws.** `eb01` hung 6.7 cm low, the same pattern as the Sky. Instrument it in the same diagnostic run as Defect #2.
4. **OBSERVE_TRANSFER can wait forever.** Red 80 waited 133 s. The 8 s limit from Q2 bounds it; also log the reason whenever the wait is overridden.

After this patch, run the fresh 3 Red + 3 Blue matrix with pre-declared seeds. Do the one instrumented diagnostic run first, because the Defect #2 cause isn't confirmed yet.
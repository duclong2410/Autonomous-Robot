# Check-in #2: M2 close-out and M3 launch

**Model and effort:** Claude Opus 5.5 (`claude-opus-5-5`), reasoning effort **15 (low)**. That is not the "High" setting the brief asks for, so weigh this review with that in mind.

**What I did:** I read the brief and the four cited files in full, plus `field_spec.cpp`. I parsed `Robocon2027.stl` directly; its raw frame matches world coordinates, with the ramp crest at y=−0.795. I also read the true-pose traces and logs for red 58 and blue 15. I changed no files and did not rebuild or rerun any tests.

**Bottom line:**
- **Q1 doesn't work as proposed.** TR can't stop at y=−0.96 with the current trigger. Even if it did, the Earth block would land at −1.466, not −1.40. The brief's timing also has a bug that would open the jaws in mid-air.
- **Q2 has a clearance problem.** At `lift=−0.060` the bottoms of the Sky jaw blades sit exactly at the deck surface (z=0.600), with no clearance.
- **Q3:** the current climb layout and `ClimbSequencer` can't climb the real stair, and Mustika enshrinement doesn't fit in 180 s at today's cycle times.

---

## Trace facts the brief got wrong (red 58 / blue 15)

| | red 58, first Earth | blue 15, first Earth |
|---|---|---|
| True TR y when the slope anchor fired (SLAM was set to −0.990) | **−0.966** (anchor 2.4 cm too far south) | **≈−0.978** (1.2 cm too far south) |
| TR speed at that moment | 0.375 m/s | 0.375 m/s |
| True TR stop | −1.012 | −1.022 |
| Earth y after the extend to 0.14 (offset from TR) | −1.517 (**0.505**) | −1.530 (**0.508**) |
| Earth z after lowering (resting is 0.775) | **0.807**: 3.2 cm in the air, never set down | 0.780: set down |
| Final Earth y | −1.564 (dropped 3.2 cm, slid 4.7 cm south) | −1.529 (no slide) |
| BR dock / result | clamped to −1.483, 3.1 cm off the block → edge grasp, dropped while backing up | −1.482, 5.8 cm off → empty jaws |

Two of the brief's explanations don't hold up:
- **The `tr.z=0.609` bump is not from the lift.** `PLACE_RELEASE` had already ended (43.90 s). The bump at 44.03 s comes from `DESCEND_RAMP` commanding about −0.95 m/s from a standstill across the crest: y goes −1.012 → −0.757 in 0.4 s. Blue shows the same thing at 43.30 s (z=0.615).
- **The lift doesn't "slam" instantly.** The block came down 1.216 → 0.807 at about 0.5 m/s, which is the joint's 0.6 m/s velocity limit. Slewing at −0.35 m/s is only a small change, not the fix.

## Q1: Stop at y=−0.96 plus a smooth lowering ramp

**Verdict: no. Four problems.**

1. **TR can't stop at −0.96.** The anchor only fires at true y≈−0.97, while TR is still doing 0.375 m/s. At the 2.0 m/s² acceleration limit, braking adds 3.5 cm plus one control tick, so the earliest possible stop is −1.01 to −1.02. That is exactly where it stops today. Making −0.955 the stop target changes nothing, because that condition is already true when the anchor fires.
2. **The landing point is wrong.** The measured offset from TR to block is 0.506 m at `place_ext=0.14`, so stopping at −0.96 puts the block at **−1.466**, not −1.40. That leaves **2.4 cm** of margin to the BR's −1.49 clamp, not 9 cm. Red 51 (TR at −0.935, block at −1.43) gives the same offset of about 0.495.
3. **Slide risk remains.** At −0.96 the rear caster sits at −0.74: 5.5 cm down the slope and 9 mm below the deck. Roughly 70 N on that caster gives about 12 N pushing downhill, and only the wheel velocity hold resists it. That's fine as long as nothing presses the block into the deck, but it isn't zero risk.
4. **Timing bug (the corner case you asked about).** At −0.35 m/s, lowering Earth from 0.52 → ~0.03 takes 1.4 s. Added to `stage1_end=0.65`, that's 2.05 s, which is later than `open_t=1.75`, so **the jaws open with the block about 10 cm in the air**. For Sky it's 0.85 + 1.09 = 1.94 s against `open_t=1.95`: a 10 ms margin, and the lift lags its command. The time-based stages have to be replaced with a state machine.

**Geometry limit:** with the rear caster fully on the deck (TR at y≤−1.015) and at least 2 cm between the block and the chassis nose (block offset ≥0.466), the block can't land north of about −1.48. So the TR has to stop with the caster slightly down the slope **and** shorten the extend.

**Recommended fix (`tr_node.cpp`):**
1. Recalibrate the anchor: `CorrectPoseXY(p.x, -0.990)` → **`-0.972`** (line 527).
2. Approach the crest slowly. For `p.y < -0.60`, use 0.18 m/s instead of 0.38 (costs about 0.9 s per trip). Make `deck_ready = crest_anchored_` and drop the 0.06 m deck-distance requirement. Expected stop: true y −0.975 ± 0.01 (braking distance at 0.18 m/s is 8 mm).
3. Set the extend in closed loop from the stop pose: `place_ext = clamp(p.y + 1.445 - 0.366, 0.10, 0.17)`, where 0.366 is the measured 0.506 minus 0.14.
   - Block lands at −1.445 to −1.456 for stops between −0.96 and −0.99.
   - At `ext=0.10` the block's rear face is 2.1 cm from the chassis nose (x=0.27).
4. Turn `PLACE_RELEASE` into sub-states, reusing the BR's `LOWER` code as a shared helper:
   - **EXTEND:** until the measured extend is within 1 cm of the command.
   - **LOWER fast:** 0.40 m/s down to a pre-contact height (Earth 0.10, Sky 0.03).
   - **LOWER slow:** 0.08 m/s until the lift stalls (moves less than 2 mm in 0.15 s) or reaches its floor (Earth 0.0, Sky −0.03). Then hold at the measured position + 0.003.
   - **OPEN:** until the jaws are actually open.
   - **RAISE**, then **RETRACT**.
   - Expected Earth contact is around lift 0.018–0.025. Grip height varies by about 3 cm between runs, so the fixed 0.055 can't work.
5. Limit the `DESCEND_RAMP` launch: change velocity by at most 0.8 m/s² and cap |v| at 0.30 until `|pitch| ≥ 0.10`.
6. **BR backstop:** if the detected block y is beyond −1.475, dock at −1.49 and sweep the block north before closing.
   - Red faces π, so the left jaw is on the south side. Close it to 0.010 while holding the right jaw at −0.042, then close both to 0.070.
   - Blue mirrors this with the right jaw.
   - Only do this when the offset is 6 cm or less.

## Q2: BR Sky pick (`lift=−0.060`, `<lower>−0.10`, stroke 0.130)

The SDF puts the jaw centre at floor + 0.13 + lift. I checked this convention on the TR trace: the predicted 2.2 cm grip offset matches.

- **Against the deck:** jaw centre is at 0.670, and the blades span **[0.600, 0.740]**. The blade bottoms are flush with the deck, with no clearance, so any arm sag drags them and can jack the chassis. The brief's [0.68, 0.82] doesn't match the SDF. The extend link (lowest point 0.645) and wrist (0.630) do clear the deck.
- **Against the chassis:** at `carry_ext=0.14` the back of the jaws is at x=0.36, 6 cm clear of the 0.30 nose. At ext <0.08 the blades overlap the chassis volume. That only works in sim because self-collision is off; real hardware couldn't do it.
- **Stroke 0.130 is correct.** The jaw inner face is at 0.185 − s, so contact on the 0.20 block happens at s=0.085. That's a 45 mm squeeze, about 54 N per jaw, and 0.085 falls inside the [0.040, 0.112] check.
- **Also hold the blades at floor level while driving.** Line 362 already commands −0.060 while BR is still crossing L1 with the arm retracted. Hold 0.0 until `pick_docked_`, then lower.

**Changes:**
- Use `lift = -0.045`. The blades then span [0.615, 0.755], 1.5 cm above the deck, with the Sky CoM at 0.70 inside the grip.
- Change `<lower>` to `-0.05` so it acts as a hard stop.
- **Separate issue:** the BR Earth pick at lift 0.110 puts the jaw centre at 0.84, which grips above the Earth CoM (0.775). Try about 0.045. This may also explain the drops while backing up; check it with one logged run.

## Q3: M3 pre-check

### The real stair geometry (from the STL)

- **Step:** x∈[−1.795, −1.495], y∈[−0.5, 0.5], z=0.75. That's two 0.15 m risers with a 0.30 m tread between them, then L2 at z=0.90 from x=−1.495.
- **The approach pose is wrong.** `GOTO_L2_STEP` stops at x=−1.92, which puts the nose (+0.30) at −1.62, inside the step. It needs to be at x≤−2.105.
- **The current layout can't climb it.**
  - The front leg (+0.10) sits 2 cm behind the wheels (+0.12), so it reaches riser 1 before the wheels are anywhere near L2.
  - No pair of supports straddles the CoM (about +0.04) while the rear leg is lifted.
  - `ClimbSequencer`'s 0.34/0.24 travel distances assume a single 0.30 riser.
  - It measures progress with SLAM x, which is useless while the drive wheels are off the ground.

### Recommended layout (body x, forward positive)

| Part | Position | Stroke |
|---|---|---|
| Driven wheels (r=0.08) | **+0.28** | n/a |
| Front leg, wheeled foot | **+0.10** | ≥0.34 |
| Mid leg / roller | **−0.06** | ≥0.20 |
| Rear leg with driven climb wheel | **−0.24** | ≥0.36 |

- Overall length is 0.62 m, so it still fits the 0.70 stowed box.
- Keep lift ≤0.15 during the climb. Peak height is then about 0.97–1.17 m, under 1.20.

### Climb sequence

s=0 at riser 1. b is the body origin, so a part's position is b + its body x (wheels W, front leg F, mid leg M, rear leg R). Rest the robot on the 0.30 tread only on supports that straddle the CoM.

| Phase | Action | Supports at the end (position s) | CoM (s) | OK? |
|---|---|---|---|---|
| A | Drive until W is at s=−0.03 (b=−0.31) | normal driving | n/a | ✓ |
| B | Extend F and R by 0.32 (wheels 2 cm above L2 height) | R −0.55, F −0.21 | −0.27 | ✓ (6 cm margin) |
| C | Advance until F is at −0.04. Lower 0.17 so W rests on the tread, then retract F | R −0.38, W +0.14 | −0.10 | ✓ |
| D | Advance until W is at +0.26. Extend F onto the tread and R onto L1 (R stroke 0.35) | R −0.26, F +0.08 | +0.02 | ✓ |
| E | Advance until F is at +0.26 (W at +0.44, over L2). Drop W onto L2, retract F | R −0.08, W +0.44 | +0.20 | ✓ |
| F | Advance to b=0.20. Extend M onto the tread (stroke 0.18), retract R | M +0.14, W +0.48 | +0.24 | ✓ |
| G | Advance to b=0.28. Extend R onto the tread, retract M | R +0.04, W +0.56 | +0.32 | ✓ |
| H | Advance to b≥0.40 (M on L2), retract R | M +0.34, W +0.68 | +0.44 | ✓ |

- Measure travel with the rear climb-wheel encoder, not diff-drive odometry.
- Estimated climb time is 13–15 s (about 8 leg moves at 0.4 m/s, plus ~0.9 m of travel at 0.15 m/s).
- The arm and lift move about 5 kg; shifting it changes the CoM by roughly ±3–6 cm. Use that as extra margin in phases B and D.

### Scheduling

- **Today:** TR delivers at 43.5, 77.2 and 140 s; each BR place cycle takes about 25–30 s; the tower finishes around 165–170 s. Enshrining Mustika needs about 35 s of BR time after it receives Mustika, so it would have to be on the Transfer by about 140 s. A second tower would need four Earth trips and two Sky trips (250 s or more). **Neither fits.**
- **Recommended M3a: Sky first with two Transfer lanes.**
  - **Sky trip from the start zone:** TR picks the Sky on its way out of the start zone. That puts it on the Transfer at about 46 s, in the far lane at x=−3.70.
  - **Earth deliveries:** they go in the near lane at x=−3.30 (5 cm gaps to the Sky and to the ramp edge), arriving at about 79 and 112 s.
  - **BR order:** it picks the near-lane Earths first, then the Sky. The tower is done at about 150–160 s.
  - **TR after the Earths:** TR is free at about 116 s. It can deliver one low-risk extra object for +5 Transfer points.
- **When to attempt Mustika and L2:** only once the BR place cycle is 18 s or less and the climb is 15 s or less. The rule: attempt it only if P(success) × Mustika points exceeds P(disrupting the tower) × 85.
- **Not verified:** I didn't check the Mustika or Mandate point values in the judge code. Plug those in before committing to a plan.

**Re-qualifying M2:** apply Q1 fixes 1–6 and the Q2 lift change, then run 3/3 Red + 3/3 Blue. Add one trace field for the block's orientation and the lift height at contact.
# M1+M2 independent review: Defects A/B/C

**Model:** Claude Opus 5.5 (`claude-opus-5-5`). **Reasoning effort:** low (15). That is not the "High" setting the brief asks for, so weigh this review with that in mind.

**Scope:** I read the brief in full, plus `br_node.cpp`, `tr_node.cpp`, `robot_controller.hpp`, `field_spec.cpp`, `slam_engine.hpp` and the working diff. I also compared the brief's claims against the run artifacts: true-pose traces, node logs and events for runs red 50–53 and blue 08–09. I did not modify any files, and I did not rebuild or rerun the tests.

**Bottom line:** the brief has the symptoms right, but its root causes for A and B are wrong, and it understates C by about 4×.

---

## 1. Are the three root causes right?

### Defect A: wrong root cause; the fix is half right

The brief says e2 "landed nicely on e1" at `z=1.189`, and that the longer arm (0.72/0.40) caused it through extra sag. The traces don't support either claim.

- **e2 never sat on e1.** The gap between e2's bottom and e1's top (`e2.z − e1.z − 0.349`) was +0.042 at 102.01 s. During `LOWER` it *grew* to +0.055 while the BR chassis was pushed up 19 mm. In run 52 the same gap closes smoothly to −0.001.
- **The longer arm isn't the cause.** Runs 51 and 52 ran the same `d_off=0.72/√2`, `ext_target=0.40` code and placed e2 cleanly, with the BR chassis never rising above z=0.603.
- **What differs is e1 itself.** In the runs where it went wrong, e1 is propped about 24 mm higher than in the clean runs:

| Run | e1 resting position | e2 outcome |
|---|---|---|
| 51 | (−2.662, −2.696, **0.775**) | seated |
| 52 | (−2.651, −2.668, **0.775**) | seated |
| 50 | (−2.654, −2.722, **0.800**) | survived, barely |
| 53 | (−2.655, −2.704, **0.799**) | flung off |

  When e1 lands about 3–5 cm further south-west, it ends up tilted or propped on something. In run 53 it briefly overshot to (−2.677, −2.731) while being lowered. My leading guess is a feature in the official collision mesh (`sim/models/robocon2027_field/model.sdf:19-23` loads `Robocon2027.stl`), such as a pad or kerb near y≈−2.72. `field_spec.cpp` uses simplified box shapes, so it can't show this. I could not confirm a tilt because the trace records positions only, not orientations.
- **How it fails:** e2 meets the high edge of the tilted e1. `LOWER` (`br_node.cpp:621-634`) only watches the lift joint position, so it keeps pushing down toward `floor_cmd=0.34`, which lifts the chassis. `OPEN_WAIT` (`:638`) then keeps holding that same downward command, and when the jaws open, the chassis drops and throws e2 off.

**What to do instead:**
- **Fix A.1 (revert to 0.68/0.36): reject.** There's no evidence for it, and it gives back the chassis clearance that stopped the Rule 6.6.1 bumps.
- **Fix A.2 (stop pushing once blocked): keep, but make it detect contact rather than use a hard-coded height.** Treat the lift as blocked when the command is more than 0.02 below the measured position, or when the lift joint moves less than 2 mm in 0.15 s. Then set the hold to measured position + 0.003, so the jaws carry no downward load, *before* opening.
- **Don't step-raise by +0.015 while the jaws are still closed.** It lifts e2 again and then drops it unevenly.
- **Fix the upstream cause:** move the BR spot target from (−2.650, −2.650) (`br_node.cpp:16`) about 3–4 cm north-east, and probe the mesh around (−2.72, −2.72).
- **Optional:** use the camera to check e1's top height. If it's above 0.99, treat the tower as suspect.

### Defect B: wrong root cause; the error comes from the top of the ramp, not the descent

The brief blames wheel slip during `DESCEND_RAMP`. In blue_08 the 0.56 m SLAM Y error **already existed before the descent started**:

| t (s) | SLAM y | True y | What happened |
|---|---|---|---|
| ~40.2 | −0.887 (`l1_reloc`) | ≈ −0.90 | Relocalization was correct |
| 41.17 | −1.16 | −0.908 | 0.25 m error, though the robot moved only ~2 cm |
| 42.5–43.5 | −1.16 | −0.93 → −0.598 | **Unseen 0.31 m slide back down the ramp** during `PLACE_RELEASE`; chassis z spiked to 0.646, wheel velocity read 0 |
| 44.53 → 49.27 (descent) | −1.16 → 3.25 | −0.598 → ~3.78 | Error stays about 0.56; **the descent added ~0** |

- **First part (0.25 m):** `tr_node.cpp:513-521` calls `CorrectPoseXY` every tick with no limit on jump size (`slam_engine.hpp:61`). Its Y estimate (`:93-94`) takes the southernmost point it sees on the face at x=±1.5 as the corner. The BR, parked at its `OBSERVE_TRANSFER` pose (±2.15, −1.32), sits right in the line of sight to that corner. The other possibility is wheel spin at the ramp lip while crawling at 0.16 m/s. The logs can't tell these apart, so log every correction delta.
- **Second part (0.31 m):** because SLAM was 0.25 m off, the TR stopped short (SLAM y ≤ −0.92 at `:533`) with its rear wheels still on the slope. `PLACE_RELEASE` then pressed the Earth block into the deck (`lift_z=0.02`, `:570`), lifting the chassis, and it slid back. This is the same lift-the-chassis mechanism as Defect A.
- **Fix B.1 (widen the gate to 0.95): reject.** Storage rows are 0.50 m apart (4.675 vs 5.175), so any gate above 0.25 can accept the back row if a front block is ever missing. Fix the SLAM error instead and keep the gate at 0.25–0.30.

### Defect C: the margin is about 4× tighter than stated

- The Sky `PLACE_BLOCK` takes about 3.5 s (red_51: 172.94 → 176.4). To finish before the 178.0 s guard (`br_node.cpp:144`), it has to start by about 174.5 s. In blue_09 it started at 177.26, so it was **about 2.8 s short, not 0.7 s**.
- The bottleneck is the TR, not the BR. The BR sat idle in `OBSERVE_TRANSFER` for about 43 s twice (106.7 → 150.0 in blue_09).
- The TR's Sky trip alone took **64.1 s**: approach 23.0, pick 4.5, return to ramp 21.6, align 2.9, climb 8.7, place 3.5. Earth trips take 31–39 s.

### Other hidden risks I found
1. `field_spec.cpp` is no longer the collision ground truth; the sim uses the official STL. Any rule or geometry check built on `V1_1()` boxes can disagree with the physics.
2. TR `GOTO_PICK_APPROACH` rotates in place for up to 26 s when the reference check fails (`tr_node.cpp:253`), and nothing tries to recover.
3. TR `DESCEND_RAMP` cuts from −0.95 m/s to 0 in one tick (`:621`). Blue_08 task 1 shows about 0.1 m of unseen slide at the bottom. That's minor, but cheap to fix.
4. The BR's `OBSERVE_TRANSFER` pose blocks the TR's relocalization landmark. If you keep the landmark, move the BR about 0.2 m.

---

## 2. Q2: cleanest Fix B without ground truth

Use the ramp's slope change as a Y anchor. The ramp edges are at y=−0.80 and 2.70 (`field_spec.cpp:187-189`), and the slope is atan(0.6/3.5)=0.170 rad.

- **Climbing:** pitch first goes above 0.12 for at least 0.5 s, then drops below 0.03. That moment is when the rear axle crosses y=−0.80, so `CorrectPoseXY(x, −0.80 − L_rear)`.
- **Descending (reversing):** pitch returns below 0.03 when the front axle reaches y=2.70, so `CorrectPoseXY(x, 2.70 + L_front)`.
- At 50 Hz IMU this is accurate to about 0.3 cm per sample at 0.16 m/s and about 2 cm at 0.95 m/s, against today's 0.56 m. The BR can't block it.
- **Stop on the Transfer by distance, not SLAM y:** after the crest event, drive a fixed wheel-odometry distance so the rear axle is at least 0.12 m onto the deck. That removes the lip slide.
- **Limit the LiDAR correction:** accept a Transfer fix only if it is within 0.10 of the slope-anchor fix, and apply it once.
- **At storage:** when the face cluster is valid and |bx − obj_x| < 0.22, correct y from the measured front distance (`y = obj_y − 0.175 − front_dist`) before checking the 0.25 gate.
- **Ramp bottom:** decelerate as `v = −clamp(√(2·1.0·d_remaining), 0.15, 0.95)`.

## 3. Q3: speedups ranked by leverage and risk

Savings are estimates from the blue_09 timeline.

| # | Change | Est. saving | Risk |
|---|---|---|---|
| 1 | TR `GOTO_RAMP_BOTTOM` goal yaw −π/2 directly instead of `TeamYaw(0)` then a 90° `ALIGN_RAMP` (`tr_node.cpp:477`, `:487-501`) | ~2 s × 3 = 6 s | Low |
| 2 | TR crest-triggered stop (Q2) instead of crawling the last 0.2–0.4 m at 0.16 m/s | ~1 s × 3 | Low (also fixes B) |
| 3 | BR Sky: start raising the lift 0.32 → 0.86 on the final straight to `pre_dock` (`br_node.cpp:538-549`; currently a 1.8 s dead stop), `dock_v` 0.12 → 0.16, pre-roll the wrist while creeping in | ~3.5 s | Low–moderate |
| 4 | TR start yield 6.0 → ~3.5 s, gated on the BR's ramp phase | ~2.5 s | Moderate |
| 5 | BR Sky pick: overlap the arm retract (0.16 m/s) with the start of the back-out | ~1 s | Moderate |
| 6 | TR Sky return cruise 0.80 → 0.90 m/s | ~1.5 s | Moderate (history of Sky drops) |

- **Realistic total:** about 17–18 s, so the Sky tower would finish around **158–165 s**. That leaves at least 13 s of margin, which is what M2 actually needs.
- **Under 155 s at ≥95% isn't reachable with tuning alone.** It needs a structural change: the TR picks the Sky block first, on its way from the start zone, and the Transfer gets a second drop slot. That removes the ~19 m Sky round trip and saves about 20 s. Because it involves sharing the Transfer between two blocks, it belongs in M3 design, not an M2 hotfix.
- **M3 warning:** at 31 s per Earth trip and 64 s per Sky trip, a second tower (4 Earth + 2 Sky trips ≈ 250+ s) can't fit in 180 s with this architecture. Re-scope M3 around L2 and Mustika, using the BR's two ~43 s idle windows, or redesign the transport.

## 4. Verdict

**M1+M2: NOT PASS.**

- The frozen set passed 3/6: Red 2/3 (51, 52), Blue 1/3 (10).
- The brief's root causes for A and B are not supported by the traces. The corrected causes are a propped/tilted e1 combined with `LOWER` pushing blind (A), and relocalization at the top of the ramp plus a slide back during placement (B). C's margin is about 2.8 s short, not 0.7 s.
- To re-qualify: fix A by detecting contact and moving the spot target, fix B with the slope anchor and distance-based stop, apply speedups #1–3, then pass **3/3 Red + 3/3 Blue** with no failures, the Sky done by ≤170 s, and both the tilt/lift check and the per-correction SLAM logging enabled for that run.
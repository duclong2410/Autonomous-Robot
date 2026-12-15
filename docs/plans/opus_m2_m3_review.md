# M1/M2 review and M3 plan: not yet sent to Orca

The review is finished, but I couldn't send it to the coordinator. The `orca-ide orchestration send` (worker_done) call was denied by the session's permission mode, and so was writing a report file. To deliver it, either allow `orca-ide` commands and ask me to resend, or paste this to the coordinator. I didn't modify any files.

## 1. Verdicts
- **M1: NEEDS_FIX (minor).**
  - No ground-truth leaks: none of the control packages reference `/pose/info` or `robocon_sim_sensors`.
  - Height limits pass in code: TR is at most about 1.175 m and BR about 1.18 m.
  - Red/Blue mirroring is correct.
  - The 60 s GUI check is still pending.
  - The physics engine is probably not ODE. `run_match.py` passes no `--physics-engine` in official mode, so Gazebo most likely uses its default, DART. If so, the jaw contact settings (`kp`/`kd`/`min_depth`) are probably ignored, and the M1 "contact softening" did nothing. Check this with `gz sim -v4` before keeping that claim.
- **M2: NEEDS_FIX.**
  - The build isn't frozen: `br_node.cpp` and `tr_node.cpp` changed after runs 46 and 47, and the Blue runs 05 and 07 predate the last edits.
  - Red runs 37–48 scored 85 in only 4 of 12.
  - Run 48 scored 85 but placed Sky at 176.88 s, only 3.1 s before the buzzer.
- **M3 readiness: FAIL.** The L2 climb can't work with the current BR design (section 4).

## 2. Run 46 Sky loss: `max_w` was not the cause
The judge's ground-truth trace (used offline for diagnosis only) shows the block slid out during the straight backup, before any turn:
- **169.2–170.0 s:** BR stood still and the Sky was held steady at z=0.991.
- **170.0 s:** BR started backing out at -0.25 m/s. Within 0.1 s the block began sliding down the jaws: z=0.966 at 170.3 s, 0.901 at 171.0 s, 0.833 at 171.3 s.
- **About 171.4 s:** it fell out and landed at the Transfer door.
- **172.68 s:** BR started the drive to the build spot.
- **173.16 s:** "grip lost" fired, about 1.8 s after the jaws were already empty.

The current source already has Sky `max_w=0.45`, so run 48 passing doesn't show the fix worked.

By the numbers it shouldn't slip: each jaw pushes about 70 N, giving roughly 119 N of holding force against a 2.2 N block. So this is a simulator contact problem at dt=0.01. Likely contributors are the softened jaw contacts, the Sky jaw target being the fully closed position (58 mm of over-squeeze), and backing out while the lift is still rising (0.262 actual vs 0.32 commanded).

Fixes, in order, each worth testing on its own:
1. **Monitor the grip every tick**, including during the backup. On a loss, stop and re-pick the block instead of ending. Accept a Sky grasp only when each jaw reads 0.075–0.100.
2. **Start the backup only once the lift has settled.** Ramp speed up and down over at least 0.5 s, and keep turning acceleration at or below 1 rad/s² while carrying.
3. **Reduce the Sky squeeze** to contact plus 12–15 mm (about 0.100), like the Earth fix. Compare against jaw contacts reverted to defaults.
4. **Fallback:** add an 8–10 mm retention lip to the jaws.

To accept the fix, run an isolated shake test of 20 reverse start/stops and 20 turns; the block should slip less than 5 mm. Then run 3/3 Red and 3/3 Blue.

## 3. Other M2 blockers
- **Run 47 (15 pts, not in the checkpoint):**
  - **What happened:** BR's first Earth grasp closed on a corner (0.039 per jaw) and spun the block. On the next five attempts the jaws stayed fully open because the rotated block was wider than the opening, and BR looped for about 50 s.
  - **Causes:**
    - BR clamps the *detected block's* Y position into [-1.50, -1.12], not just its own docking pose.
    - Only about 5 cm of clearance per side.
    - No estimate of block rotation.
    - Identical retries.
    - TR's release position varies by 19 cm between runs because it stops on SLAM Y.
  - **Fix:**
    - Clamp only the docking pose.
    - Skip the grasp if the block is more than 2 cm off.
    - Reject blocks rotated more than 4°.
    - After two failures, re-observe from farther back.
    - Make TR place Earth blocks within a fixed window, using a LiDAR reference rather than SLAM.
- **Run 45:** after 20 s TR docked on the nominal Sky position without the wall correction, about 0.11 m off, and the retry repeated the same pose. TR should never close on a Sky without a confirmed reference and wall correction, and retries must re-observe.
- **`LocateGroundSky` widening:** once drift exceeds about 0.10 m, part of a neighbouring Sky row can be accepted. Add a unit test for 0.15 m drift with a neighbour row.
- **Code quality:**
  - A `static` debug timestamp inside a member function.
  - Duplicated magic constants.
  - BR wrist damping near its stability limit.
  - `ClimbSequencer` advances on timeouts without checks.
  - `RECEIVE_MUSTIKA` has no grip verification.

## 4. M3 physics pitfalls
- **Stair model is wrong:** the real STL has a 0.75 m step (0.30 m deep, two 150 mm risers) only for |y| ≤ 0.5. `FieldSpec` models L2 as a single 300 mm box with no step (`field_spec.cpp:76`).
- **Climb start pose is unreachable:** the front caster hits the first riser before BR reaches `TeamX(-1.92)`, so it would push forever.
- **The climb can't succeed as built:**
  - The front leg sits at x=+0.10, 2 cm *behind* the drive wheels, so retracting it can never put the wheels on a step.
  - The extended front foot hits the first riser partway through the 0.34 m advance.
  - The 3 s timeout then moves on anyway, pitch exceeds the limit, and the climb aborts.
  - During the advance the drive wheels are in the air.
  - **Recommended redesign:** three independently liftable support groups (front, middle, rear), each with at least 0.17 m of stroke. Before integrating, prove it in an isolated climb test world: at least 9/10 climbs with height checked against 1.20 m.
- **Mustika rules:**
  - Touching the Mustika before the "mandate" (two complete towers, at least one on a shared spot) forces a retry.
  - Dropping it on the Transfer floor also forces a retry, so the TR-to-BR handover must be hand-to-hand with a grip check.
- **Pillar height:** to clear the 1.70 m pillar rim, the lift's actual height must be at least 0.785. With about 60 mm of sag that means commanding about 0.85 against a 0.87 limit. The code uses 0.80, so the Mustika would hit the rim.

## 5. Speeding up and M3 scope
In run 48:

| Robot | Item | Time |
|---|---|---|
| TR | Each Earth trip | ~33 s |
| TR | Sky trip (incl. a 22 s detour back to the ramp) | ~59 s |
| BR | Per Earth block | ~23 s |
| BR | Sky | ~33 s |

Because Mustika can't be touched until both towers are complete, and the Mustika steps afterwards take about 50–60 s, both towers must be finished by about 120 s. That means about 55–60 s per tower, so the 75–85 s target is necessary but not enough.

Speedups, roughly by payoff:
1. **TR carries a two-Earth stack** from storage (the judge allows TR to carry 3 blocks): about 33 s saved per tower. Check the rulebook first.
2. **Fetch Sky first**, since the start zone is about 4 m from the Sky field. Sky would reach the Transfer by about 40 s and the 59 s trip disappears.
3. **Shorten BR's cycle** from about 23 s to 14–20 s: raise the lift while driving, skip the pre-stage when already aligned, and carry Sky faster once the grip is fixed.
4. **Shorten TR's loop** from about 33 s to 24 s.
5. **In head-to-head matches**, build the shared tower first.

Even with all of these, the first tower takes about 100–110 s, and TR's Sky trips remain the bottleneck. Recommended scope: M3a is two reliable towers (170 points plus the mandate). M3b, the Mustika, should be a go/no-go decided on the measured time to the mandate.

## 6. Top actions
1. Freeze the build and record the git hash in every run's artifacts. Fix the run 47 grasp, the run 45 Sky fallback and the Sky grip. Then pass 3/3 Red and 3/3 Blue on that one build, plus the 60 s GUI check.
2. Confirm which physics engine runs and A/B the jaw contact settings. Correct the M1 claim and the `run_match.py` comment.
3. Run a climb spike: redesign BR's base, add the step to `FieldSpec`, fix the Mustika height, and get at least 9/10 in an isolated climb world.
4. Run a throughput spike: stacked Earth carry, Sky first, and BR cycle cuts. Measure the first tower's time.
5. Add a practice-only height check to the judge, and extend the ground-truth leak test to every control package and launch file.

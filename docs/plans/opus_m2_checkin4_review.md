I'm **Claude Opus 5.5** (`claude-opus-5-5`). I only read files, nothing was modified, and nothing was built or run. The traces don't log `lift_joint` (`lj`) values, so any `lj` figure below is calculated from model geometry, not measured.

**M2 verdict: FAIL.** Red is 2/3 clean (66, 67) and Blue is 1/3 clean (20). Blue 20 also passed with little margin: its Sky slid 8–17 cm after release and settled tilted at z=1.429.

## One cause behind most of this: the lift can jack its own robot off the floor

- **Lift force vs. weight:** the BR lift effort is 300 N against a 294 N robot weight (`generate_robots.py:517`, 30.0 kg at `:323`). The TR lift is 250 N against 235 N (`:172`, 24.0 kg at `:34`).
- **Fixed contact window:** both LOWER routines only arm the stall check when `lj` is below a fixed height (`br_node.cpp:650` `lj <= target_actual+0.075`; `tr_node.cpp:637` `lj <= 0.14`).
- **What happens when contact comes early:** if the load touches down above that window, the command keeps ramping toward the floor and the lift lifts the chassis instead. `lj` is measured relative to the chassis, so it keeps changing. The tracker's "moved < 2 mm for 0.15 s" check (`robot_controller.hpp:145-147`) never trips, and no `[BR lower_stop]` is logged.
- **Timeouts make it worse:** on timeout the BR holds the floor command (`br_node.cpp:659`), and the TR does the same (`tr_node.cpp:640`).

## Blue 22 (sky_06)
- **Sky tilted in the jaws:** the Sky stopped at z=1.4386 (172.08–173.28), which is 3.9 cm above flat. The judge tagged the placement `"neutral"`, meaning the top face was more than 25.8° off vertical (`field_spec.hpp:76`, cos 0.90). Both fit a Sky rotated about 33° about the jaw clamp axis: 1.30 + 0.1·(cos33°+sin33°) ≈ 1.439.
- **Contact came just above the window:** the tilted corner reaches e2 about 3.9 cm early, at `lj` ≈ 0.61+0.039 ≈ 0.65, right at the 0.65 arming limit. Blue 20 armed and stopped normally at `lj=0.634`; Red 67 at 0.609.
- **The BR jacked itself:** BR body z went 0.5985 → 0.6219 between 172.38 and 172.98. It dropped back at 173.38, and the BR slid 1.3 cm backward.
- **The drag happened before RAISE_CLEAR:** the Sky was pulled 5.5 cm toward the BR. By 173.72 its y was −2.47, more than 0.25 from the spot centre −2.72 (`judge_engine.cpp:207`), which triggered 6.6.1.
- **RAISE_CLEAR and RETRACT were not the cause:** RETRACT only started around 176.3. `clear_actual=0.81` (`br_node.cpp:688`) leaves the jaw roots at 1.4985 against the Sky top at 1.500, but the jaws are open 12.7 cm to each side of the Sky. Also, a 0.86 command with roughly 6 cm of sag never reaches 0.81, so that step always ends on its 1.6 s timeout. That's wasted time, not the fault.

## Blue 21 (earth_blue_01)
**The TR caused this, not the BR clamp.**
- **Stop point and extension were normal:** the TR stopped at y=−0.968, same as every run, and `place_ext` = clamp(0.111) was normal.
- **The block tipped forward:** while lowering, e2 moved forward in the jaws (y −1.295 → −1.471, z 1.094 → 0.861, with the TR stationary). Its leading corner hit the deck above the TR's 0.14 arming window.
- **The TR jacked itself and rolled:** TR z went 0.5964 → 0.6248 at about 77.1. Its rear caster sits at y≈−0.75, which is on the ramp slope (crest at −0.795), so the lifted TR rolled 45 cm north (to −0.519 by 78.5) still holding e2. It dragged e2 to y=−0.980 on the north lip. TR SLAM still read −0.97 at 78.90 and never saw the move.
- **The BR then pushed it off:** BR vision read `raw.y=−0.908`, and the dock y was clamped to −1.12 (`br_node.cpp:364`). That left the jaws 13 cm off the block centre, with only 5.2 cm of clearance per side. On extend, the jaw hit the block and pushed it east twice (x 3.485 → 3.756, then 3.746 → 4.515). It fell at 108.0–108.7, triggering 5.1.4.

## Red 68
1. **e1 landed 8.5 cm south because SLAM was off by about 7 cm north.**
   - At the e1 dock the true BR pose was (−2.093, −2.149); SLAM said (−2.09, −2.08). Red 67 matched to 1 mm.
   - The bias was visible at ENTER_L1: `slam_y=−1.193` vs lidar `−1.248`. That reading is only logged (`br_node.cpp:219-224`).
   - The single correction is taken mid-climb at 0.28 m/s (`:185`, `:194-199`) with no lidar-latency compensation. That would leave a north bias of the observed size.
2. **e2 slipped 8.4 cm down in the jaws (z 0.9337 → 0.852) right after pickup.** This was during the GOTO_SPOT turn at `max_w=0.90` (`:555`).
   - As a result, e2 hovered at z=1.152 (Blue 22 hovered at 1.276), leaving only 2.7 cm above e1's top (0.95).
   - During the final dock rotation (yaw −2.16 → −2.33) and EXTEND, e2 scraped e1 9.7 cm west. It ended up resting tilted on e1's east edge at z=1.166.
3. **The first 6.6.1 (102.39) is a judge false positive:** e2 was still in the jaws.
   - The judge's "held" radius is 0.52 m (`robocon_judge_node.cpp:149`), but e2 was 0.554 m from the BR.
   - At the lowered hover height, z_rel was 0.552, inside the "earth2 placed" window of 0.525 ± 0.06. The judge registered it at 102.37, then flagged it displaced (dx 0.316).
4. **No `lower_stop` on layer 1:** e2 was already resting on e1, and BR z stayed at 0.5985, so there was no jacking. The likeliest explanation is that the jaws slid down the block until `lj` ≤ 0.405 and LOWER exited as "target reached", which is not logged (`:654`). This is inferred.
5. **The second 6.6.1 (106.93):** during the backup, e2 was dragged to x −2.465 (dx 0.255) and the BR body rose 1.1 cm. e2 fell to the deck at 108.5.

## Minimal fix set (not implemented)
1. **BR LOWER** (`br_node.cpp:649-661`): add a check that the lift has stopped following its command, and always hold at the measured position when LOWER didn't reach its target:
   ```cpp
   const bool armed = sub_t >= 0.25 && lj <= target_actual + 0.12;
   const bool lag_contact = sub_t >= 0.25 && (lj - last_cmd_.lift_z) > 0.03;
   const bool stalled = lower_tracker_.Update(state_.sim_time, lj, armed) || lag_contact;
   ...
   lower_hold_lift_z_ = reached_target ? last_cmd_.lift_z : lj + 0.003;
   ```
   - **No false triggers in free air:** during free descent the actual height sits at or below the command (Blue 20: `lj` 0.634 vs command 0.649).
   - **No jacking:** at the 0.03 trigger point the push is about 27 N, far below the 294 N body weight.
2. **TR LOWER** (`tr_node.cpp:633-641`): change Earth `slow_thresh` 0.10 → 0.26 and arming 0.14 → 0.26, add the same `lag_contact` check, and hold at `lj+0.003` on timeout. Deck contact is calculated at about 0.19–0.22, so confirm it with one log line.
3. **BR relocalisation:** only correct when `|v_wheel| < 0.03` (`:194`), and apply the ENTER_L1 estimate once the robot has stopped (`:219-224`).
4. **BR layer-1 clearance:** change `target_lift` 0.56 → 0.66 (`:562`), `ready_gate` 0.48 → 0.58 (`:569`), and Earth `max_w` 0.90 → 0.60 (`:555`). This also moves the hover out of the judge's false-positive window.
5. **BR pick guard** (`:362-364`): if `|detected.y − clamped.y| > 0.04`, don't extend; log it and go back to OBSERVE. This avoids a 5.1.4.
6. **Logging:** log every LOWER exit with its reason, `lj`, command, and body z. The silent exits are why Blue 22 and Red 68 left no evidence.

**Decision for you:** the judge's 0.52 m held radius is shorter than the BR's carry reach (up to about 0.77 m). Fix 4 avoids the false positive, but the radius is still a risk. I haven't proposed changing it because the judge is the referee, so that's your call.

Ship 1–2 first, since they address Blue 21, Blue 22 and part of Red 68. Then 3–5, then re-run the full 3+3 suite.
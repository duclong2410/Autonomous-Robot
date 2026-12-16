Command exited with code 0.

Command output:
last_user_idx: 2602 total: 3013
Log read. Main loss is a 12.3 s TR realign loop at the Sky (111.8 → 124.05). Checking trace ground truth for the 4 cm x bias next.
========================================
Diagnosis is done. Before writing the M3-1 flip spec, checking the TR wrist axis: the TR roll math changes if the axis is Z rather than Y.
========================================
# M3-0 resume: Sky timing fix (Q1), M3-0 exit gate and M3-1 spec (Q2)

**Answer first:**
- About 10.5 s of the missing time is one TR realign loop at the Sky, caused by SLAM x drift.
- Placing the Sky by 168 s needs about 16 s saved, not 10 s. The fixes below give about 13.5 s (Sky around 170 s) or about 16.5 s with the extra items (Sky around 167.5 s).
- The in-place 180° flip planned for M3-1 cannot be done with the current BR arm. It needs a small geometry change first.

## Corrections before you code

1. **The run was further from 168 s than "4–5 s short".**
   - In `step3_red_05`, the BR needed 6.0 s from (−2.09, −2.01) to the Sky placement event (168.08 → 174.07).
   - In `red_09` the BR reached that point at about 178.0 s and was stopped by the match−2 s cutoff. Projected Sky placement: **about 184 s**.
   - So reaching 168 s needs about **16 s** saved. Saving 10 s only gets about 174 s.
2. **My earlier Q1 answer was wrong about the "SPLIT" risk.** The TR wrist turns about the vertical axis (`generate_robots.py:224-226`, `axis 0 0 1`, ±3.2 rad).
   - Any horizontal red-face direction can be fixed with a TR wrist yaw of 0, ±π/2 or π.
   - A red face along the jaw axis does **not** force a SPLIT.
3. **`docs/competition_strategy_rules.md` §4 is out of date:**
   - It says C2 lift 0.65 / upper jaw 0.45; the built values are 0.63 / 0.50.
   - It still says C4 is "axis-aligned 75 mm".
   - It still lists the old M3-0 gate (10+10 runs, ≤176 s). The new gate is below.

## Q1: why 14.6 s from sky_ref to grasp, why x = −0.359, and the fix

**Where the time goes (TR log):**

| Interval | Time | Cause |
|---|---|---|
| 111.79 → 124.05 | **12.26 s** | Realign loop, `tr_node.cpp:609-617` |
| 124.05 → 126.41 | 2.36 s | Normal pick-close and lift |

**Why the loop happens:**
- At `sky_ref`, the sideways error to the block was about 0.081 m in SLAM (0.084 m true). The allowed error is 0.05 (`:571`).
- From the pre-dock spot (y −5.14) to the dock (y −5.038) there is only 0.10 m of forward travel. The steering limit is ±0.32 rad (`:568`).
- So each forward pass corrects only about 0.02 m of sideways error. Each back-up pass at −0.22 m/s costs about 3 s, and it took about 4 passes.

**Why x = −0.359: SLAM x drift, not a vision error.** Judge trace, used for diagnosis only:

| t (s) | True TR x | SLAM x | Drift |
|---|---|---|---|
| 100.5 | −4.565 | −4.54 | +0.025 |
| 108.1 | −0.658 | −0.62 | +0.038 |
| 111.13 | −0.484 | −0.44 | +0.044 |

- The true block x is −0.400. Vision measured it correctly relative to the robot. In the drifted SLAM frame that reads −0.400 + 0.041 = −0.359.
- The real bug: the pivot point uses the nominal `job.obj_world.x()` (−0.40) in the drifted SLAM frame (`:395`).
- On top of that, the arrival tolerance of 0.035 (`:397`) let the TR stop about 0.02 short.
- Rotating about the axle 0.12 m ahead of the robot origin is pure geometry. It moved the robot +0.10 m as expected, so that part is not the cause.

### Tier A: required, about −13.5 s, Sky around 170 s

**A1. TR Sky dock: about −10.5 s.** This is the main fix.

**a) New `l1_x_anchor`** in the v11 `!pre_docked_` block, before the `cur_p.y < -4.20` branch.
- It mirrors `l1_y_anchor` (`:362-387`), using the L1 west face.
- Run it when: y ∈ (−4.90, −3.60), |x| ∈ (3.20, 4.90) on our own side, and |w_wheel| < 0.25.
- Use lidar points with |wx − TeamX(−2.999)| < 0.25 and wy ∈ (−2.90, −2.10). That y range avoids the ramp and Transfer structure.
- For each point, sample `x_true = TeamX(-2.999) - dx_world`.
- If there are at least 8 samples, take the median. Apply it only when 0.010 < |Δ| < 0.20, with `CorrectPoseXY(x_true, cur_p.y)`.
- Lidar is 360 samples at 1° (`:108`), so it gets about 12–20 face hits on the pass from x −4.0 to −3.1.

**b) Precise pivot stop.**
- After `NavigateTo` reports arrived at `:396-398`, creep along x: v = clamp(1.5·ex, ±0.06), with |v| ≥ 0.025 and a heading hold.
- Set `v11_stage_ = 1` only when |ex| ≤ 0.010 and |v_wheel| < 0.03.
- Also tighten the stage-1 yaw tolerance at `:406` from 0.05 to 0.03.

**c) One-shot "re-pivot" in place of the v11 realign loop.**
- After the first `sky_ref`, compute `ey`. If |ey| ≤ 0.040, approach as now.
- Otherwise, starting from x0:
  1. Rotate to `TeamYaw(0)`.
  2. Drive Δ = (dock.x − x0)·(+1 for red, −1 for blue), measured with the SLAM delta. Stop at |remaining| ≤ 0.006.
  3. Rotate back to π/2.
  4. Wait for `sky_cam_still`, then update `sky_ref` with the existing smoothing.
- Two rotations about the same axle cancel exactly, so the result does not depend on the 0.12 axle-offset model.
- This adds about 5.7 s, and only when needed. Do it once per task.
- Allow `tr_realign_back_` for v11 only as a fallback after the re-pivot, by adding `repivot_done_` to the condition at `:609`.
- Add `ex` and `ey` to the `[TR sky_ref]` log line.

**A2–A6: smaller fixes**

| Item | Edit | Saving | Why it is safe |
|---|---|---|---|
| A2 | `br_node.cpp:803` Sky `backup_x_thresh` 1.75 → **2.24** (same as Earth); `:804` timeout 4.2 → 3.0 | ≈ −0.8 s net | Backing up stops 0.49 m sooner. A tighter turn later costs part of that back. Swing radius from the axle is 0.45 m: at base x −2.24 the axle is at −2.36, the swing reaches −2.81, and the barrier is at −2.97, so 0.16 m clearance. |
| A3 | `br_node.cpp:756` Sky retract rate 0.14 → **0.22** | −0.45 s | Single-Earth picks already use 0.22. The Sky is lighter (0.22 kg). |
| A4 | `br_node.cpp:704` Sky `v_cap` far 0.35 → **0.50** (keep 0.15 when ex < 0.20) | −0.7 s | Dock path is 0.95 m. The slow final 0.20 m is unchanged. |
| A5 | `tr_node.cpp:826` Sky `w_cap` 0.65 → **0.90** | −0.5 s | `GOTO_RAMP_BOTTOM` already allows 1.25 rad/s with the Sky held. |
| A6 | `tr_node.cpp:887` crest speed Sky 0.18 → **0.28** | −0.6 s | Anchor error ≤ 0.004 at 40 ms detection delay. `deck_ready` (y −1.040 creep at 0.12) is unchanged. |

### Tier B: needed for ≤168 s, about −3 s

| Item | Edit | Saving |
|---|---|---|
| B1 | Last 0.6 m of the stage-0 approach: replace `NavigateTo` with a 1-D profile v = clamp(√(2·0.45·\|ex\|), 0.025, 0.65), merged with A1b | ≈ −1.2 s |
| B2 | Earth dock `tr_node.cpp:619`: upper clamp 0.28 → 0.40 when ex > 0.20 | ≈ −0.8 s (2 Earth trips) |
| B3 | Sky ramp-bottom arc in place of `ALIGN_RAMP` (see below) | about −1.0 s net over A5 |

- **B2 touches the validated G4 Earth path.** The G4 regression runs below must pass.
- **B3 detail:**
  - Waypoint (TeamX(−4.30), 3.15, π/2).
  - Then a constant-curvature half circle of radius 0.40 around (TeamX(−3.90), 3.55), at v 0.40, ω ∓1.0, ending at the ramp entry heading south.
  - At the top of the arc, the body edge is at 4.20 vs the Storage block edge at 4.50, so 0.30 m clearance.

**Projection:** about 184 s → **about 170.5 s** with Tier A → **about 167.5 s** with Tier A + B.

## Q2a: M3-0 exit gate (replaces 10+10)

1. **Build and tests:**
   - `colcon test` at least 43/43, `pytest` 4/4.
   - The `competition_ws` world matches the legacy SDF byte for byte (`diff` empty).
2. **v11 runs:** `--stack-mode --sky-layout v11 --sky-visual yellow`, GUI 180 s, **5 Red + 5 Blue**. Every run must meet all of these:
   - Score ≥ 125. Failures, Forced Retries and Voluntary Retries all 0. `needs_review = false`. No 6.x calls. No `V11_NONEXISTENT_STEP` warnings.
   - Sky placement event **≤ 172.0 s**.
   - `[TR sky_ref]` → `phase 0 -> 1` ≤ 8.0 s, and ≤ 2.5 s (no re-pivot) in at least 4/5 runs per team.
   - `[TR grasp] ok=1` on the first try. No `[BR backup drop]`. Fewer than 2 `[BR pick guard]` trips.
   - BR height ≤ 1.18 m. If the trace has no link poses, use an FK sweep unit test instead.
3. **Combined across runs:** median Sky event **≤ 168.0 s** for each team.
4. **Regression runs:**
   - `competition_ws` Red ×1: score ≥ 125, Sky ≤ 176 s. Its baseline was 174.07 s.
   - G1 (`stack_mode=false`) Red ×1: score ≥ its G1 baseline, 0 violations.
5. **Stop rule:** any failing run stops that team's count. Find the root cause from the logs, fix it, and restart that team at 0/5.
6. **Where 10+10 still applies:** the M3-2 and M5 gates. Update §4 of the strategy doc to match.

## Q2b: M3-1 spec, in build order

### 1. C10: FAQ 6e priority tracker (judge only; do this first)

**Judge, in `judge_engine.hpp/.cpp`:** add `PriorityTracker`. It covers one area for the whole L1 Shared Area, plus one per L2 Building Spot.
- A team "occupies" an area when any point of its BR outline (C9, including jaw tips) or the bounding box of a block it holds is inside the area's vertical column.
- The first team to occupy it becomes the owner.
- The other team occupying while an owner exists → **FORCED_RETRY** for that team's BR.
- Both teams first occupying in the same tick → **FORCED_RETRY for both**.
- Ownership is released when the owner's occupancy is false (BR and held blocks fully out).
- The Central Pillar has no priority.

**7 unit tests:**
1. Single entry.
2. Entering one after the other once the first has fully left.
3. Intrusion while the other team owns the area.
4. Same-tick entry.
5. A held block entering alone.
6. Release and then re-entry.
7. Central Pillar excluded.

**BR side (sensor-only, no team communication):** add `SharedAreaClear(area)`.
- Look for lidar points above the L1 floor inside the area outline + 0.10, excluding the known tower squares (spot ± 0.05).
- Enter only if the area has been clear for ≥ 0.5 s, and no moving cluster within 0.8 m of the area is approaching faster than 0.1 m/s.

**Gate:** all judge unit tests pass. A scripted `--robots both` intrusion scenario (5 variants) produces 0 Forced Retries for us.

### 2. I-SKY: two-colour Sky orientation

**Vision (`vision_pipeline.cpp`): new `LocateGroundSkyBicolor`.**
1. Height mask: keep points with z ∈ [0.16, 0.24] inside `ground_sky_zone`, then group them into connected components. Separate by height first because colour dilation can merge neighbours: the corner gap between diagonal Sky neighbours is only about 0.08 m.
2. Snap each component to the 5×5 lattice (0.2 m spacing, centre (0, −4.25)).
3. Inside the target component: find the red and blue pixel centroids in world coordinates. Compute v = c_own − c_opp. Require |v| ∈ [0.06, 0.14] and each colour's share ∈ [0.3, 0.7].
4. Round the direction of v to the nearest 90°. Reject if it is more than 20° off.
5. Vote: at least 3 of 4 still frames must agree.

**TR wrist command:**
- ψ_w = s·π/2 − φ_own, wrapped to (−π, π]. Here s = −1 for red, +1 for blue. φ_own is the own-colour face direction in the TR tool frame, measured at `sky_ref`.
- If the result is ±π, use −π for red and +π for blue.
- Replace the fixed `sky_yaw` at `tr_node.cpp:788`, `:819` and `:840` with this command.
- If no confident reading: fall back to the Figure-4 value and log a WARN.
- Check: (−0.4, −4.65) has red facing +y under both Figure-4 orientations, so it is robust to which way the figure is read.

**BR check on the Transfer area (must-have):**
- The own-colour half must face away from the BR (−x for red).
- Do not change the BR wrist sign. With C2, only the fingers-up pose (−π/2) can reach tower height.
- If the colour is wrong in at least 3 frames, **do not place** the Sky. Log `[BR sky_orient_reject]`.
- Reason: an opponent-colour Sky on our tower gives that tower to the opponent (Rule 3.5.7).

**Generator, `--sky-visual bicolor`:** two half-boxes of 0.2×0.2×0.1, red on the local +X half. This matches `ClassifySkyTopFace`.

**Gates:**
- Synthetic vision test: 12 cells × 4 orientations × 2 teams = 96/96 correct, and 0 confident results on yellow blocks.
- GUI, bicolor: 3 Red + 3 Blue runs with own colour up in 6/6.
- `--sky-orient-perturb` with the target cell rotated 90/180/270°: 6/6 runs end with own colour up or a logged reject. **0 wrong-colour placements.**

### 3. In-place flip: blocked with the current BR geometry

**Proof:**
- Measured from the logs: finger-centre height = L + 0.12 with the wrist at 0. Pitching moves the fingers by ±0.21·sin θ.
- A 180° turn about the jaw axis flips the sign of sin θ. So both the grip and the release need L + 0.12 − 0.21·|sin θ| ≥ 0.80 − 0.02 (the Sky centre on the tower, with a small grip offset).
- That means L ≥ 0.66–0.68, but the lift cap is **0.63**. No single-grip flip works.

**Fix (C2b), keeping height at 1.18 m:**
- Upper jaw z 0.50 → **0.43**, size_z stays 0.10 (`generate_robots.py:674-710`).
- Lift cap 0.63 → **0.70** (`:570`).
- Global lift clamp in `mission_base` → **0.695**.
- Height: 0.48 + 0.70 = 1.18 ✓.
- Two-Earth carry still works: the upper jaw spans 0.38–0.48 inside Earth2's 0.305–0.655, with 7.5 cm to the seam. Run the G4 regression after this change.

**Flip sequence: over the top, BR does not move.**

1. **Checks before lifting:** the top colour is the opponent's, read from the upper half of a side face over ≥3 frames. FAQ 3s says we may never lift our own colour. 6e priority is clear.
2. **Grip:** dock square to the Sky at standoff d = 0.52, which leaves a 4.5 cm gap to the tower face. Set L = 0.68 (plates span 0.73–0.87, above the Earth top at 0.70). Extend to 0.20 and close (Sky stroke 0.134).
3. **Lift:** L = 0.695, giving 1.5 cm clearance. Extend to 0.30: the Sky slides over the tower, bottom at 0.715.
4. **Swing:** pitch +180° over the top. Clearances:

   | Check | Value | Result |
   |---|---|---|
   | Highest block corner | 0.815 + 0.326 = 1.141 | ≤ 1.18 ✓ |
   | Upper jaw top | 1.175 | ≤ 1.18 ✓ |
   | Lowest point in swing | 0.715 | > 0.70 ✓ |
   | Block between upper jaws (y) | ±0.10 vs inner faces at ±0.185 | clear ✓ |
   | Block centre after swing | base x 0.20 | ≈ 0.09 m from mast |

5. **Return:** extend to 0.62 so the block centre is back at d. Lower 1.5 cm, open, back away.
6. **Duration:** about 12 s, with ≤ 1.5 cm lift.
7. **Legality:** Rule 3.5.8, FAQ 3q (rotation is allowed) and FAQ 3s(1) (moving the block into the body is part of the flip).

**Judge rules for flips (3.5.8):**
- Sky lifted: tower score unchanged.
- Placed back on the same tower: re-score the top colour.
- Placed on another tower: Forced Retry and the Sky is returned.
- Dropped: Forced Retry and the tower is restored.
- Own-colour-up Sky lifted: `FAQ3s_OWN_LIFT` counts as a violation.

**Gates:**
- `scripts/check_br_flip_fk.py`: sweep 2° steps over the whole path. Max height of any link or the block ≤ 1.18. Block to BR collision boxes ≥ 0.02. Block to tower ≥ 0.01, except when resting.
- Then a preset world with a blue complete tower on `L1_SHR_S`. All of these:
  - 10/10 flips end with the owner changed to us.
  - 0 drops, 0 Forced Retries.
  - Earth shift < 0.01 m and < 2°.
  - Each flip ≤ 15 s.
- Red-up preset: the BR declines in 3/3 runs.

Everything above is read-only analysis; no files were changed.
========================================
  ├──────────────────────────────┼────────────────────────────────┼────────────────────┤
  │ Highest block corner         │ 0.815 + 0.326 = 1.141          │ ≤ 1.18 ✓           │
  ├──────────────────────────────┼────────────────────────────────┼────────────────────┤
  │ Upper jaw top                │ 1.175                          │ ≤ 1.18 ✓           │
  ├──────────────────────────────┼────────────────────────────────┼────────────────────┤
  │ Lowest point in swing        │ 0.715                          │ > 0.70 ✓           │
  ├──────────────────────────────┼────────────────────────────────┼────────────────────┤
  │ Block between upper jaws (y) │ ±0.10 vs inner faces at ±0.185 │ clear ✓            │
  ├──────────────────────────────┼────────────────────────────────┼────────────────────┤
  │ Block centre after swing     │ base x 0.20                    │ ≈ 0.09 m from mast │
  └──────────────────────────────┴────────────────────────────────┴────────────────────┘
  5. Return: extend to 0.62 so the block centre is back at d. Lower 1.5 cm, open, back away.
  6. Duration: about 12 s, with ≤ 1.5 cm lift.
  7. Legality: Rule 3.5.8, FAQ 3q (rotation is allowed) and FAQ 3s(1) (moving the block into the body is part of the flip).
  Judge rules for flips (3.5.8):
  - Sky lifted: tower score unchanged.
  - Placed back on the same tower: re-score the top colour.
  - Placed on another tower: Forced Retry and the Sky is returned.
  - Dropped: Forced Retry and the tower is restored.
  - Own-colour-up Sky lifted: FAQ3s_OWN_LIFT counts as a violation.
  Gates:
  - scripts/check_br_flip_fk.py: sweep 2° steps over the whole path. Max height of any link or the block ≤ 1.18. Block to BR collision boxes ≥ 0.02. Block to
    tower ≥ 0.01, except when resting.
  - Then a preset world with a blue complete tower on L1_SHR_S. All of these:
    - 10/10 flips end with the owner changed to us.
    - 0 drops, 0 Forced Retries.
    - Earth shift < 0.01 m and < 2°.
    - Each flip ≤ 15 s.
  - Red-up preset: the BR declines in 3/3 runs.
  Everything above is read-only analysis; no files were changed.
✻ Brewed for 18m 32s · done 2:19 PM
─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
❯
─────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────────
  ⏵⏵ don't ask on (shift+tab to cycle)

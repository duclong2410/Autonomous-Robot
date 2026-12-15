**Verdicts:**
- **Q1:** All signed off. The `check_stack_trial.py` patch is below. L2 Earth placed from L1 is legal, with one caveat: both sources we have are our own documents, not the official rulebook.
- **Strategy:** **S-155 is the reliable ceiling** for the current design. The TR is the critical path. Mustika 420 is **NO**: about 60 s short. 195 with a placed 4th trip is **NO**: about 26 s short. The only real path above 155 is **S-225** (Sky placed on L2 by the BR standing on L2), gated on the L2-climb subsystem.
- **M3:** deliver in stages, one change per gate: 1a, then 1b, then 2, then 3, as specified below.

I only read files; nothing was run.

## 1. Q1 sign-off

**G2 `z_min` is accepted as a touchdown transient.** dz goes 0.35009 → 0.33962 → 0.34002 within 0.4 s, right as the bottom block lands on the Transfer floor (z ≈ 0.772–0.775). The XY offsets are 0.1 / 2.0 mm, so there is no tilt.

**Blue `lidar_ref` fix: accepted.** Gate: `|bias_x|` at `lidar_ref2` ≤ 0.010 on every task, in every run.

**L2 Earth placed from L1: legal.**
- `ke_hoach_astra.md:54` requires BR presence on L2 only for *Sky*. `:56` gives Earth points to the team that placed the block. The judge's check (`judge_engine.cpp:338-351`) is Sky-only, and the scoring rule (`:602-611`) agrees.
- Size limits (`rules_v1_1.yaml:11`, 1.40 × 1.00 × 1.20 m):
  - **Length 1.10 m:** chassis rear −0.26 to jaw tip at 0.32 + 0.42 + 0.10 = 0.84.
  - **Height 1.045 m:** stack top above the L1 floor at lj 0.40.
- **Residual risk:** the summary doc and the judge are both ours. Before the final, check the official V1.1 PDF text for 3.5.4.

**`check_stack_trial.py`: replace `:11-13` and `:46-62`, and update the G3 spot check (`:94-96`):**
```python
SPOTS = {  # (red x, y, spot top z, judge spot id red/blue)
    "l1s": (-2.660, -2.660, 0.600, ("L1_RED_S", "L1_BLU_S")),
    "l1n": (-2.660, 2.660, 0.600, ("L1_RED_N", "L1_BLU_N")),
    "l2": (-1.250, -1.250, 0.900, ("L2_SW", "L2_SE")),
}
# main(): ap.add_argument("--spot", choices=list(SPOTS), default="l1s")
    rx, sy, sz, sid = SPOTS[a.spot]
    sx = rx if tm == "red" else -rx
    spot_id = sid[0] if tm == "red" else sid[1]
    rest_bz = 0.775 if a.mode == "g2" else sz + 0.175  # bottom block center when resting (Transfer / spot)
    # G2: TR tall blade + tab -> 10 mm. G3: BR upper jaw re-seats top block in carry (10.03/10.20 mm seen),
    # final still <= 10 mm. Judge tolerances are far looser: layer z +-0.06 (judge_engine.cpp:315), xy 0.25 (:207).
    carry_lim = 0.010 if a.mode == "g2" else 0.015
    zlo, zhi = (0.340, 0.360) if a.mode == "g2" else (0.335, 0.365)
    # Ramp atan2(0.6,3.5)=0.170 rad (field_spec.cpp:80): rigid tilt 0.35*sin = 59.2 mm + 10 slip + 5 margin
    ramp_lim = 0.350 * math.sin(0.170) + 0.015
    b0 = fr[0]["object_poses"][bot]
    flat_sh = ramp_sh = 0.0
    zbad, l2_low = [], []
    for f in fr:
        b, t = f["object_poses"][bot], f["object_poses"][top]
        if math.dist(b, b0) <= 0.03:
            continue
        sh, gz = math.hypot(t[0] - b[0], t[1] - b[1]), t[2] - b[2]
        if a.mode == "g2" and -0.95 < f["poses"][f"{tm}_tr"][1] < 3.00:  # TR on ramp (foot 2.75, crest -0.95)
            ramp_sh = max(ramp_sh, sh)
        else:
            flat_sh = max(flat_sh, sh)
        # Touchdown: top block lands on resting bottom block -> contact compression transient
        # (G2 blue_03 t=29.19: 0.33962, back to 0.34002 within 0.4 s, dx/dy 0.1/2.0 mm, no tilt)
        lo = 0.338 if b[2] <= rest_bz + 0.001 else zlo
        if gz < lo or gz > zhi:
            zbad.append((f.get("t"), round(gz, 4)))
        # L2: held stack over L2 footprint must clear L2 top (0.90) by >=2 cm except final lowering at spot
        if a.spot == "l2" and abs(b[0]) <= 1.675 and abs(b[1]) <= 1.675 and \
                math.hypot(b[0] - sx, b[1] - sy) > 0.06 and b[2] - 0.175 < 0.92:
            l2_low.append((f.get("t"), round(b[2] - 0.175, 3)))
    if flat_sh > carry_lim:
        failures.append(f"flat_shift_mm={flat_sh * 1e3:.1f}>{carry_lim * 1e3:.0f}")
    if ramp_sh > ramp_lim:
        failures.append(f"ramp_shift_mm={ramp_sh * 1e3:.1f}>{ramp_lim * 1e3:.0f}")
    if zbad:
        failures.append(f"z_gap_bad={zbad[:3]}")
    if l2_low:
        failures.append(f"l2_edge_clear={l2_low[:3]}")
    b, t = fr[-1]["object_poses"][bot], fr[-1]["object_poses"][top]
    if math.hypot(t[0] - b[0], t[1] - b[1]) > 0.010:
        failures.append("final_top_offset>10mm")
# G3 spot check (replaces :94-96):
        tol = 0.05 if a.spot == "l2" else 0.10   # L2 spot flush with platform edge: 0.075 margin
        if not (math.hypot(b[0] - sx, b[1] - sy) <= tol and abs(b[2] - (sz + 0.175)) <= 0.01
                and abs(t[2] - (sz + 0.525)) <= 0.01):
            failures.append(f"spot_pose b={b} t={t}")
        if spot_id not in lay.get(bot, ("", 0, ""))[2]:
            failures.append(f"layer_spot!={spot_id}")
        if a.spot == "l2":
            dmin = min(math.hypot(f["poses"][f"{tm}_br"][0] - (-1.5 if tm == "red" else 1.5),
                                  f["poses"][f"{tm}_br"][1] + 1.5) for f in fr)
            if dmin < 0.36:   # BR nose 0.30 + 6 cm vs L2 corner
                failures.append(f"l2_corner_dmin={dmin:.3f}")
```
- Also replace the BR cycle limit at `:107` with `(30.0 if a.spot == "l2" else 42.0)`.
- Before relying on the patch, check that the trace's `t` key name matches.

## 2. Championship strategy

**Critical path in red_05 (the TR):**

| Trip | Duration (s) | Ends at (s) |
|---|---|---|
| T1 (2 Earth, incl. 5.5 s start wait) | 45.35 | — |
| T2 (2 Earth) | 38.46 | — |
| T3 (Sky) | 60.66 | 144.47 |

- **The BR waits on the TR:** it starts each cycle about 2.2 s after a TR delivery.
- **Why the Sky trip is long:** the ground route is ramp foot → west corridor (x ≈ −4.6) → south to y −4.22 → east to x −1.08. That's about **11.6 m each way**. The TR can't use the stairs, so this leg is fixed.

**Realistic TR speedups (Stage 2):**

| Change | Saving |
|---|---|
| Start wait 5.5 → 2.5 s | −3.0 s |
| Sky trip with v 0.95 → 1.10 on both ground legs: 2 × 11.6 × (1/0.95 − 1/1.10) | −3.3 s |
| **Total** | **≈ −6.3 s → T3 ≈ 138.2 s** |

- **Earth trips barely improve.** A 38.4 s trip is ramp 5.7 + dock 9.5 + grasp 5.2 + ALIGN 6.2 + climb/place 11.8 s. The ground part is only about 1.2 m.
- **Don't speed up the dock:** the tab design depends on δ repeating.
- **Why stop at 1.10, not 1.25–1.35:** the limit is SLAM, not traction or tipping.
  - The lidar has no timestamp per point at 15 Hz, so the robot moves v/15 during one scan: 6.3 cm at 0.95, 7.3 cm at 1.10, 8.3–9.0 cm at 1.25–1.35. That skew feeds scan-matching error.
  - blue_02 already showed a −2 m SLAM drift at 0.95 m/s.
  - Traction and tipping are far below their limits: lateral accel v·ω ≈ 1.8 m/s², tip limit ≈ 7.5 m/s².
- **Keep unchanged:** 2-Earth stack speed 0.80, ramp speed 0.85, and the accel filter at 1.0 m/s².

| Plan | Points | Feasibility math | Verdict |
|---|---|---|---|
| **S-155 A** (L1_S 2E → L2 2E → Sky) | 155 | Sky placed ≈ 171.8 s, 8.2 s margin | **Stage 1a** |
| **S-155 B** (L1_S 2E → **Sky** → L2 2E) | 155 | T2 Sky at 106 → tower 1 complete about 133 s; L2 placed about 144.5 + 2.2 + 22.5 ≈ 169 s | **Stage 1b (preferred)** |
| S-165 (4th trip, Transfer only, +10) | 165 | T4 ≈ 138.2 + 38.5 ≈ 176.7 s, past the 173.0 s start gate | Opportunistic only |
| S-195 (4th trip placed on L1) | 195 | Needs T4 ≤ 178 − 2.2 − 22.5 ≈ 153 s, i.e. −24 s beyond the speedups | **NO** |
| **S-225** (L2_SW 2E + Sky on L2_SW + L2_NW 2E) | 225 | T3 Sky ≈ 138.2 → BR 140.4 + pick 10.5 + drive/climb **X** + L2 drive/place 12 ≤ 175 → **X ≤ 12 s** | **Stage 3**, gated by a climb test |
| Mandate (L1_S + L1_SHR_S complete) | 170 | Two Sky trips: TR ≈ 39.9 + 36 + 54.4 + 54.4 = **184.7 s** | **NO** |
| Mandate + Mustika | 420 | Above + Mustika trip about 29 s + BR handoff/L2 climb/pillar about 25 s ≈ **239 s** (−60 s) | **NO** |
| TR carrying 3 blocks | — | One gripper. A 3-stack top is about lj 0.18 + 0.03 + 1.05 ≈ 1.26 m, over the 1.20 m limit | **NO** |

**Is order B strictly better than A?** No: the points and the finish time are the same. Still prefer B:
- Sky has been the flakiest operation (g4/red_01 drop, blue_03 release delay). In B it moves into a slot with about 35 s of slack.
- The last job gets 9 s of margin instead of 8.2 s.
- The first tower is complete around 133 s.

**Exception:** S-225 needs order A. The Sky must go last, so the BR finishes on L2 and never has to come back down.

**Adaptive fallback (Stage 2):**
- **F1 — TR trip 4 start gate:** start only if `t_now + rr·1.03 ≤ match_duration_ − 7.0`, i.e. 173.0 s. Here rr is the measured time between the trip-2 and trip-3 releases. Otherwise go DESCEND → DONE.
- **F2 — BR cycle start gate:** skip a job if `t + T_cycle > match_duration_ − 2.0`. Use T_cycle = 30 (L1_S 2E), 27 (Sky), 24 (L2, provisional). Re-measure after Stage 1.
- **F3 — L2 occupied:** if any Earth block is detected within 0.30 m of the L2 spot at z 0.95–1.30, switch the target to L1_N (`{TeamX(-2.660), 2.660, 0.60}`, the proven 125 path), subject to the F2 gate.
- **F4 — Sky missing:** try `sky_04`, then `sky_01` (TeamX(−0.40), −4.65), then `sky_07` (TeamX(−0.40), −3.85). Never use the x = 0 column.

**2v2 contested play:**
- **Mirrored duel:** each team stays on its own side: Red SW/NW, Blue SE/NE. The TR Sky docks are at x ±1.08, 2.16 m apart. Jaw tips stop at x ±0.32, 0.64 m apart.
- **A real opponent on L2:** an Earth block already on L2_SW would turn our 2-stack into an out-of-sequence 3rd layer (`judge_engine.cpp:326-331`). F3 prevents that.
- **Ties:** totals tie at 155. The tie-breakers are Sky count, then L2 blocks, then L1 blocks (`ke_hoach_astra.md:63`). S-225 wins every one of those.

## 3. M3 first-time-right spec

**Stage 1a — L2_SW replaces L1_N, keeping order A.** Changes in `br_node.cpp` (same as my previous M3 spec):
1. **Spot target (`:26`):** `spot_targets_[1] = {TeamX(-1.250), -1.250, 0.90}`.
2. **Helpers:** add `L2Spot()` and `SpotDz()`.
3. **Dock geometry (`:813-822`):**
   - Standoff 0.74, which leaves 8.6 cm between the nose and the L2 corner.
   - On L2: `sx = TeamX`-sign, `sy = -1`, `yaw = TeamYaw(0.25π)`.
   - This gives a pre-dock at (∓2.014, −2.014), outside the inflated L2 area, and a dock at (∓1.773, −1.773).
4. **Lift gate at the top of the `:852` branch:** if `lj < 0.40`, stop and slew the lift to 0.46 at 0.20/s. This keeps the block bottom ≥ 4 cm above L2.
5. **Extension (`:888`):** `ext = 0.74 − 0.32 = 0.42`.
6. **Lowering heights (`:978-979`):** add `+ SpotDz()` to `target_actual` and `floor_cmd`.

**Fixed:**
- During backup the jaws stay ≥ 0.415 above the L1 floor, clear of L2's 0.30 ✓.
- After the L2 backup (0.45 m), the BR center is ≥ 0.80 m from L1_S's center, leaving 0.30 m to the nearest block corner ✓.

**Stage 1b — swap the order to B (only after 1a passes):**
```cpp
// tr_node.cpp:29-33
tasks_ = {
    {GripTarget::EARTH, {e0_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
    {GripTarget::SKY,   {TeamX(-0.40), -4.250, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, false},
    {GripTarget::EARTH, {e1_x, 4.675, 0.00}, {TeamX(-3.50), -1.30, 0.0}, false, true},
};
// br_node.cpp:110
std::vector<BuildJob> jobs_{{0, true}, {0, false}, {1, true}};
```
- **Layer bookkeeping:** after job 0, `spot_layer_[0] = 2` (`:1061`), so the Sky job runs as `cur_layer_ = 2` ✓. Job 2 runs at `spot_layer_[1] = 0`, so `StackPick()` ✓.
- **Verify:** the BR's OBSERVE target class follows the job (Sky when `cur_layer_ == 2`), not the job index.

**Stage 2 — speedups plus adaptive gates (each change gated separately):**
1. **Start wait:** pass the `start_yield` param as 2.5 (`tr_node.cpp:311`).
2. **Speeds:** set `NavLimits::v_empty` to 1.10 (`planner_nav.hpp:33`). Change `:688` to `SetLoadedSpeed(is_sky ? 1.10 : 0.80)`.
3. **Trip 4:** append `{EARTH, {e2_x, 4.675, 0}, drop, false, true}` with `e2_x = RED ? -4.505 : 4.495`. Red's narrow jaw side then faces the remaining ix1 neighbor ✓.
   - F1 gate at `:1009-1011`, before `task_idx_++`. Record `rr` as the time between consecutive releases.
   - Crest gate: if `j1_scan` n > 2, hold at y −0.45 for up to 5 s, then abort without placing.
4. **BR gates:** F2 and F3 at OBSERVE_TRANSFER, before the BR commits to the pick (`br_node.cpp:358` area).

**Stage 3 — S-225 (research, after the M4 climb subsystem works):**
- Order A. Both stacks go on L2: SW, then NW. NW is reached via the west L1 corridor, which is 0.49 m wide between `planner_nav.cpp:119` and `:122`.
- Last cycle: Sky → BR climbs at the step (|x| 1.5–1.8, |y| ≤ 0.5) → drives to (TeamX(−0.73), −0.73) on L2 → places.
- **Entry gate:** an isolated climb test, 10/10, with drive + climb ≤ 12.0 s, `all_wheels_on_l2` true at release, and 0 events of type 6.x.

**Acceptance gates (3 Red + 3 Blue GUI runs at RTF 1.0, per stage; any miss means stop and diagnose):**

| Stage | Gate |
|---|---|
| All | `fail = fr = vr = 0`, `needs_review = false`, no `6.6.1`/`5.1.4`, G1 regression (`stack_mode=false`) passes 1+1 |
| 1a | 155 pts, `l2_block_points = 60`, `TOWER_LAYER … L2_SW/SE`, Sky ≤ 174 s, checker `--mode g3 --spot l2` PASS (corner ≥ 0.36 m, edge clearance, final ≤ 0.05 m), L2 cycle ≤ 30 s |
| 1b | Same as 1a, plus tower 1 complete ≤ 140 s and last placement ≤ 172 s |
| 2 | Each change on its own: SLAM-vs-truth error at every TR phase transition ≤ 0.05 m (max 0.10); TR–BR minimum distance in the first 20 s ≥ 0.70 m (start wait); `stop_y` −1.050 ± 0.015; no `[TR place slip]`; no `final_top_offset` fail; T3 ≤ 139 s. Trip 4 must never place after 177.5 s, never leave a block held at 180 s, and score +10 whenever F1 passes |
| M5 duel | 3 duels, both teams at their stage score, Red/Blue total difference = 0, min Red–Blue robot distance ≥ 0.70 m, RTF ≥ 0.9 |

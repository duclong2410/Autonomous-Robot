# G1 Failure Evidence (`Red 96, 97, 98` after Check-in #10 TR patch)

## Results on Check-in #10 `tr_node.cpp` Patch
- `Red 96`: **85 pts CLEAN** (`stop_y=-1.043`, `pitch in [-0.0099, 0.0007]`, `max|dyaw|=0.0026`, 0 slip retries).
- `Red 97`: **45 pts** (`l1=2, sky=0, fail=0, fr=0`) — **2 issues:**
  1. `TR task=0` triggered `[TR place slip] sub=1 dpitch=-0.0133 dyaw=0.0340 -> re-approaching Transfer` (just after `stop_y=-1.043`). Retried to `stop_y=-1.063`, `lower_stop` `stall lj=0.026`. Cost ~3s.
  2. `BR layer=2` dropped `sky_04` during `GOTO_SPOT_BUILD` at `t=177.8s`: `[BR grip lost] layer=2 jaws=(0.123,0.125)`.
     Trace of `sky_04` in `Red 97`:
     - `t=164.00` (end of backup, `ext=0.217`): `dxy=0.464, sky_z=1.010`
     - `t=166.00` (spinning `yaw=-2.97 -> -2.00`): `dxy=0.494, sky_z=0.979` (`sky_04` slipped down `3.1 cm` in jaws!)
     - `t=174.03`: `dxy=0.506, sky_z=0.965` (`spot_pre_staged_` finished)
     - `t=176.03` (`lift` rising + `wrist_roll` pitching): `dxy=0.478, sky_z=1.502`
     - `t=177.03`: `dxy=0.429, sky_z=1.430` -> `t=177.8s` dropped (`jaws=(0.123,0.125)`).
- `Red 98`: **45 pts** (`l1=2, sky=0, fail=0, fr=0`) — **`TR` slip detector false-fired on ALL 3 blocks**:
  - `task=0 sub=1`: `dpitch=-0.0151, dyaw=0.0009` -> retry `0.2s` (`p.y=-1.063`) -> `dpitch=-0.0153 -> retry exhausted` -> `pitch=-0.044`.
  - `task=1 sub=1`: `dpitch=-0.0175, dyaw=-0.0013` -> retry `0.2s` -> `dpitch=-0.0151 -> retry exhausted` -> `pitch=-0.2051` (`TR` front jacked up because `retry` drove `0.2s` to `-1.063` with `extend_x` partly out / settling!).
  - `task=2 sub=1`: `dpitch=-0.0163, dyaw=-0.0050` -> retry `0.2s` -> `pitch=-0.1577`.
  - These 3 false retries + `-1.043` crawl pushed `sky_04` arrival to `t=148.2s`, so `BR` was at `(-2.08, -1.98)` at `t=180.0s` (1.4s short of placing Sky!).

## Questions for Claude Opus 5.5 High (CLAUDE-LED Directives)
1. **`tr_node.cpp` `place_slip` threshold & retry logic:**
   - Real ramp slide (`Red 95`) gave `pitch = -0.17..-0.20` and `0.87m` travel, whereas normal `LOWER` contact compression on Transfer gives `dpitch ≈ -0.015..-0.018` (`dyaw ~ 0.001`)! And resetting `crest_anchored_=false` on retry caused `p.y <= -1.060` to re-trigger `PLACE_RELEASE` in 0.2s without backing/re-settling!
   - Give exact `dpitch` / `dyaw` thresholds (and whether to disable `slip` or raise `dpitch > 0.045, dyaw > 0.06`, plus what `retry` should actually do if real slip happens).
2. **`BR layer=2` `Sky` slip/drop in `Red 97` (`sky_z: 1.010 -> 0.979` during spin, then `grip lost` at `t=177.8s`):**
   - Look at `br_node.cpp` (`L595-645` `PICK` & `L745-775` `GOTO_SPOT_BUILD`): why did `sky_04` slip down `3.1 cm` at `t=165` (`ext=0.217`, `lift=0.262`, `BrSkyJawStroke=0.134`), and then fall out at `t=177.8` when `wrist_roll` pitched `-90°`? Give exact fix (e.g., `BrSkyJawStroke`, `retract` order, `lift_z` at pick `-0.055` so jaws clamp lower/centered on `0.20m` cube instead of upper edge, or `carry` acceleration/roll timing) before we re-run `G1`.

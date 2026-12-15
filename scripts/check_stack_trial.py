#!/usr/bin/env python3
"""Targeted G2/G3 stack trial verifier (exit 0 = PASS)."""

import argparse
import json
import math
import re
import sys
from pathlib import Path

BAD = {"5.1.4", "6.1", "6.3", "6.4", "6.6.1"}
IDS = {"red": ("earth_red_05", "earth_red_15"), "blue": ("earth_blue_01", "earth_blue_11")}
SPOTS = {  # (red x, y, spot top z, judge spot id red/blue)
    "l1s": (-2.660, -2.660, 0.600, ("L1_RED_S", "L1_BLU_S")),
    "l1n": (-2.660, 2.660, 0.600, ("L1_RED_N", "L1_BLU_N")),
    "l2": (-1.250, -1.250, 0.900, ("L2_SW", "L2_SE")),
}
SPOT_ALIASES = {"S": "l1s", "N": "l1n", "l1s": "l1s", "l1n": "l1n", "l2": "l2"}
TX = {"red": -3.50, "blue": 3.50}
PH = re.compile(r"\[(TR|BR) t=([\d.]+)\] phase (\d+) -> (\d+)")


def jl(p: Path) -> list[dict]:
    return [json.loads(line) for line in p.read_text(encoding="utf-8").splitlines() if line.strip()]


def ph(log: str, a: int, b: int) -> float | None:
    for m in PH.finditer(log):
        if int(m[3]) == a and int(m[4]) == b:
            return float(m[2])
    return None


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("dir", type=Path)
    ap.add_argument("--mode", choices=["g2", "g3"], required=True)
    ap.add_argument("--team", choices=["red", "blue"], default="red")
    ap.add_argument("--spot", choices=["S", "N", "l1s", "l1n", "l2"], default="l1s")
    a = ap.parse_args()

    d, tm = a.dir, a.team
    spot_key = SPOT_ALIASES[a.spot]
    bot, top = IDS[tm]
    rx, sy, sz, sid = SPOTS[spot_key]
    sx = rx if tm == "red" else -rx
    spot_id = sid[0] if tm == "red" else sid[1]
    rest_bz = 0.775 if a.mode == "g2" else sz + 0.175  # bottom block center when resting (Transfer / spot)
    failures: list[str] = []

    ev = jl(d / "events.jsonl")
    fr = jl(d / "trace.jsonl")
    bad = [(e["rule"], e["time"], e["object_id"]) for e in ev if e["rule"] in BAD]
    if bad:
        failures.append(f"bad_rules={bad}")

    b0 = fr[0]["object_poses"][bot]
    flat_sh = ramp_sh = 0.0
    zbad, l2_low = [], []
    # G2: TR tall blade + tab -> 10 mm. G3: BR upper jaw re-seats top block in carry (10.03/10.20 mm seen),
    # final still <= 10 mm. Judge tolerances are looser: layer z +-0.06 (judge_engine.cpp:315), xy 0.25 (:207).
    carry_lim = 0.010 if a.mode == "g2" else 0.015
    zlo, zhi = (0.340, 0.360) if a.mode == "g2" else (0.335, 0.365)
    # Ramp atan2(0.6,3.5)=0.170 rad (field_spec.cpp:80): rigid tilt 0.35*sin = 59.2 mm + 10 slip + 5 margin
    ramp_lim = 0.350 * math.sin(0.170) + 0.015
    for f in fr:
        b, t = f["object_poses"][bot], f["object_poses"][top]
        if math.dist(b, b0) <= 0.03:
            continue
        sh, gz = math.hypot(t[0] - b[0], t[1] - b[1]), t[2] - b[2]
        if a.mode == "g2" and -0.98 < f["poses"][f"{tm}_tr"][1] < 3.00:  # TR on ramp (foot 2.75, crest -0.972)
            ramp_sh = max(ramp_sh, sh)
        else:
            flat_sh = max(flat_sh, sh)
        # Touchdown: top block lands on resting bottom block -> ODE contact compression transient
        # (G2 blue_03 t=29.19: 0.33962, recovers to 0.34002 within 0.4 s, dx/dy 0.1/2.0 mm, no tilt)
        lo = 0.338 if b[2] <= rest_bz + 0.001 else zlo
        if gz < lo or gz > zhi:
            zbad.append((f.get("t"), round(gz, 4)))
        # L2: held stack over L2 footprint must clear L2 top (0.90) by >=2 cm except final lowering at spot
        if spot_key == "l2" and abs(b[0]) <= 1.675 and abs(b[1]) <= 1.675 and \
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

    if a.mode == "g2":
        log = (d / "tr_node.log").read_text(encoding="utf-8")
        if not (abs(b[0] - TX[tm]) <= 0.05 and -1.60 <= b[1] <= -1.45 and
                abs(b[2] - 0.775) <= 0.005 and abs(t[2] - 1.125) <= 0.005):
            failures.append(f"transfer_pose b={b} t={t}")
        tr_ids = {e["object_id"] for e in ev if e["kind"] == "TRANSFER"}
        if not {bot, top} <= tr_ids:
            failures.append(f"transfer_events={tr_ids}")
        if "[TR place slip]" in log:
            failures.append("tr_slip")
        if not re.search(r"\[TR stack grasp\] task=0 ok=1", log):
            failures.append("grasp")
        m = re.search(r"\[TR place\] task=0 sky=0 stop_y=(-?[\d.]+)", log)
        if not m or not (-1.065 <= float(m[1]) <= -1.035):
            failures.append(f"stop_y={m and m[1]}")
        if re.search(r"\[TR lower_stop\] task=0 sky=0 reason=timeout", log):
            failures.append("lower_timeout")
        j1 = [int(x) for x in re.findall(r"\[TR j1_scan\] n=(\d+)", log)]
        if j1 and max(j1) > 2:
            failures.append(f"j1_empty_n={max(j1)}")
        t_pick, t_done = ph(log, 0, 1), ph(log, 6, 8)
        print(f"leg_pick_to_release={None if not (t_pick and t_done) else round(t_done - t_pick, 2)}")
    else:
        log = (d / "br_node.log").read_text(encoding="utf-8")
        lay = {e["object_id"]: (e["after"], e["time"], e["detail"]) for e in ev if e["kind"] == "TOWER_LAYER"}
        if lay.get(bot, ("",))[0] != "earth1" or lay.get(top, ("",))[0] != "earth2":
            failures.append(f"layers={lay}")
        elif abs(lay[bot][1] - lay[top][1]) > 2.0:
            failures.append("layers_dt>2s")
        tol = 0.05 if spot_key == "l2" else 0.10  # L2 spot flush with platform edge: 0.075 margin
        if not (math.hypot(b[0] - sx, b[1] - sy) <= tol and
                abs(b[2] - (sz + 0.175)) <= 0.01 and abs(t[2] - (sz + 0.525)) <= 0.01):
            failures.append(f"spot_pose b={b} t={t}")
        if spot_id not in lay.get(bot, ("", 0, ""))[2]:
            failures.append(f"layer_spot!={spot_id}")
        if spot_key == "l2":
            dmin = min(math.hypot(f["poses"][f"{tm}_br"][0] - (-1.5 if tm == "red" else 1.5),
                                  f["poses"][f"{tm}_br"][1] + 1.5) for f in fr)
            if dmin < 0.36:  # BR nose 0.30 + 6 cm vs L2 corner
                failures.append(f"l2_corner_dmin={dmin:.3f}")
        for k in ("[BR grip lost]", "[BR backup drop]", "[BR observe override]", "[BR dock timeout]"):
            if k in log:
                failures.append(k)
        if re.search(r"\[BR lower_stop\] layer=0 reason=timeout", log):
            failures.append("lower_timeout")
        brp = fr[-1]["poses"][f"{tm}_br"]
        if math.hypot(brp[0] - sx, brp[1] - sy) < 0.55:
            failures.append("J2_br_too_close")
        t_a, t_b = ph(log, 3, 4), ph(log, 6, 3)
        cyc = None if not (t_a and t_b) else t_b - t_a
        cyc_lim = 30.0 if spot_key == "l2" else 42.0
        if cyc is None or cyc > cyc_lim:
            failures.append(f"cycle={cyc}")

    print("PASS" if not failures else "FAIL " + "; ".join(failures))
    return 0 if not failures else 1


if __name__ == "__main__":
    raise SystemExit(main())

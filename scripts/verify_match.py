#!/usr/bin/env python3
"""Check the judge's result against the M4 or full-match acceptance criteria."""

import argparse
import json
import math
import sys
from pathlib import Path


def violations(score, team, duration, full):
    result = score[team]
    minimum_points = 420 if full else 85
    minimum_deliveries = 6 if full else 3
    minimum_towers = 2 if full else 1
    errors = []

    sim_time = score["sim_time"]
    # The observer can receive the first frame within one 50 Hz control tick
    # after the deadline. A later frame cannot verify the final scoring state.
    if not math.isfinite(sim_time) or not duration <= sim_time <= duration + 0.020001:
        errors.append(f"expected score at {duration:.3f} s, got {sim_time:.3f} s")
    for key in ("failure_count", "forced_retry_count", "voluntary_retry_count"):
        if score[key] != 0:
            errors.append(f"{key}={score[key]}")
    if score["needs_review"]:
        errors.append("judge flagged the result for review")
    if result["disqualified"]:
        errors.append(f"{team} was disqualified")
    for key, minimum in (
        ("total_points", minimum_points),
        ("transfer_deliveries", minimum_deliveries),
        ("sky_blocks_on_top", minimum_towers),
    ):
        if result[key] < minimum:
            errors.append(f"{team} {key}={result[key]}, expected at least {minimum}")
    if full and not (
        result["sanctuary_mandate"]
        and result["mustika_enshrined"]
        and result["mustika_points"] == 250
    ):
        errors.append(f"{team} did not fulfill Sanctuary Mandate and score Mustika")
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("score", type=Path, help="Path to score.json")
    parser.add_argument("--team", choices=("red", "blue"), default="red")
    parser.add_argument("--seconds", type=float, default=180)
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    if args.full and args.seconds != 180:
        parser.error("--full requires a 180-second match")

    try:
        score = json.loads(args.score.read_text(encoding="utf-8"))
        errors = violations(score, args.team, args.seconds, args.full)
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        return 1
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    print(f"PASS: {args.team} scored {score[args.team]['total_points']} points")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

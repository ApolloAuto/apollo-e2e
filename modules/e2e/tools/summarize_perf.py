#!/usr/bin/env python3
"""Text-only latency summary. Run with python3 -I; no external dependencies.

infer + postprocess allows comparisons across asynchronous-enqueue timing and
blocking-event timing (where GPU completion is included in infer). Neither
split on its own measures pure CPU compute. Sensor timestamps cannot establish
wall-time end-to-end latency on replay.
"""
import argparse
import math
import re
import statistics
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--skip", type=int, default=20,
                        help="discard warm-up frames (default 20)")
    args = parser.parse_args()
    keys = ("total_ms", "fill_ms", "plan_ms", "infer", "postprocess", "others_ms")
    rows = []
    for line in args.log.read_text().splitlines():
        values = {key: float(value) for key, value in re.findall(
            r"([a-zA-Z_]+)=([-+0-9.eE]+)", line)}
        if all(key in values and math.isfinite(values[key]) for key in keys):
            values["model_infer_plus_post_ms"] = values["infer"] + values["postprocess"]
            rows.append(values)
    rows = rows[max(args.skip, 0):]
    if not rows:
        parser.error("no valid frames after warm-up exclusion")
    print(f"frames={len(rows)} skip={max(args.skip, 0)}")
    for key in (*keys, "model_infer_plus_post_ms"):
        values = sorted(row[key] for row in rows)
        print(f"{key:26s} mean={statistics.mean(values):7.3f} "
              f"p50={statistics.median(values):7.3f} "
              f"p95={values[min(len(values)-1, int(len(values)*.95))]:7.3f} "
              f"max={max(values):7.3f}")
    print(f"processing_over_100ms={sum(row['total_ms'] > 100 for row in rows)}")
    print("These are processing durations, not sensor-to-actuator latency.")


if __name__ == "__main__":
    main()

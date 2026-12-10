#!/usr/bin/env python3
"""Measure track continuity/flicker from the env-gated track dump.

Input is the JSONL written by APOLLO_E2E_TRACK_DUMP, whose `objs` entries are
the published detections after ID assignment (id/type/sub/x/y/z/conf, world
frame). This is still not a labelled ID-switch ground truth; it measures what
the downstream consumer sees:

  - how long each ID lives and how often it drops out for 1..N frames;
  - how many IDs are born right next to (or on top of) a same-type ID that
    already existed, i.e. births that are likely association splits;
  - whether a single ID changes class.

Distances are computed inside one frame only, so ego motion cancels.

Usage:
  python3 -I analyze_track_dump.py track.jsonl
"""

import argparse
import json
import statistics
from collections import Counter, defaultdict


def load(path):
    frames = []
    with open(path, "r", encoding="utf-8") as handle:
        for lineno, line in enumerate(handle, 1):
            line = line.strip()
            if not line:
                continue
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                print(f"  {path}:{lineno}: unparsable line skipped")
                continue
            if row.get("tag", "track") != "track":
                continue
            frames.append(row)
    return frames


def pct(values, q):
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = min(len(ordered) - 1, max(0, int(round(q * (len(ordered) - 1)))))
    return ordered[idx]


def describe(name, values, unit=""):
    if not values:
        print(f"  {name}: no data")
        return
    print(
        f"  {name}: mean {statistics.fmean(values):.2f}{unit}"
        f"  p50 {pct(values, 0.5):.2f}{unit}"
        f"  p95 {pct(values, 0.95):.2f}{unit}"
        f"  max {max(values):.2f}{unit}"
    )


def type_family(t):
    # Type ids come from base::ObjectType: keep exact ids here; the caller
    # interprets them with the e2e class table when needed.
    return int(t)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("track", help="track dump jsonl")
    parser.add_argument("--dup_radius_m", type=float, default=1.5,
                        help="same-type neighbor radius for birth-split count")
    args = parser.parse_args()

    frames = load(args.track)
    if not frames:
        print("no track frames")
        return

    presence = defaultdict(list)      # id -> frame indices
    first_pos = {}                    # id -> (type, x, y)
    types = defaultdict(set)          # id -> type ids
    obs_counts = []
    per_frame = []                    # per frame: list of (id, type, x, y)
    for fi, row in enumerate(frames):
        objs = row.get("objs") or []
        obs_counts.append(len(objs))
        current = []
        for ob in objs:
            if not ob or ob.get("id") is None:
                continue
            tid = int(ob["id"])
            t = type_family(ob.get("type", -1))
            x = float(ob.get("x", 0.0))
            y = float(ob.get("y", 0.0))
            presence[tid].append(fi)
            if tid not in first_pos:
                first_pos[tid] = (t, x, y)
            types[tid].add(t)
            current.append((tid, t, x, y))
        per_frame.append(current)

    n_frames = len(frames)
    print(f"track frames: {n_frames}")
    describe("published objects/frame", obs_counts)
    print(f"  unique IDs: {len(presence)}")

    lifetimes = [len(v) for v in presence.values()]
    describe("ID lifetime (frames present)", lifetimes)
    single = sum(1 for v in lifetimes if v == 1)
    short = sum(1 for v in lifetimes if v <= 2)
    persistent = sum(1 for v in lifetimes if v >= 5)
    print(
        f"  IDs present 1 frame: {single} ({100.0 * single / len(lifetimes):.1f}%)"
        f"  <=2 frames: {short} ({100.0 * short / len(lifetimes):.1f}%)"
        f"  >=5 frames: {persistent} ({100.0 * persistent / len(lifetimes):.1f}%)"
    )

    # Gaps inside an ID's presence span: a gap of 1 means the ID vanished for
    # exactly one frame and came back, the most visible form of flicker.
    gap_hist = Counter()
    total_gaps = 0
    missing_frames = 0
    for tid, idxs in presence.items():
        for a, b in zip(idxs, idxs[1:]):
            gap = b - a - 1
            if gap > 0:
                total_gaps += 1
                missing_frames += gap
                gap_hist[gap if gap < 5 else 5] += 1
    if total_gaps:
        one = gap_hist.get(1, 0)
        print(
            f"  dropouts inside an ID's span: {total_gaps}"
            f" ({missing_frames} missing object-frames)"
            f"  one-frame dropouts: {one} ({100.0 * one / total_gaps:.1f}%)"
        )
        print(
            "  gap length -> count: "
            + ", ".join(
                f"{'>=5' if k == 5 else k}: {gap_hist[k]}"
                for k in sorted(gap_hist)
            )
        )
    else:
        print("  dropouts inside an ID's span: 0")

    # Births next to a same-type object already present in the same frame are
    # candidate association splits (or two genuinely adjacent objects).
    split_births = 0
    split_examples = []
    r2 = args.dup_radius_m * args.dup_radius_m
    for fi, current in enumerate(per_frame):
        for tid, t, x, y in current:
            if presence[tid][0] != fi:
                continue
            for other, ot, ox, oy in current:
                if other == tid or ot != t:
                    continue
                if (x - ox) ** 2 + (y - oy) ** 2 <= r2:
                    split_births += 1
                    if len(split_examples) < 8:
                        split_examples.append(
                            (fi, tid, t, x, y, other,
                             ((x - ox) ** 2 + (y - oy) ** 2) ** 0.5))
                    break
    print(
        f"  births with a same-type neighbour <= {args.dup_radius_m:.1f} m: "
        f"{split_births} of {len(presence)} IDs"
        f" ({100.0 * split_births / len(presence):.1f}%)"
    )
    for fi, tid, t, x, y, other, d in split_examples:
        print(
            f"    frame {fi}: id {tid} type {t} born {d:.2f} m from id {other}"
        )

    unstable = {tid: ts for tid, ts in types.items() if len(ts) > 1}
    print(f"  IDs whose class changed: {len(unstable)}")
    for tid, ts in list(unstable.items())[:8]:
        print(f"    id {tid}: types {sorted(ts)}")


if __name__ == "__main__":
    main()

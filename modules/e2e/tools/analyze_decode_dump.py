#!/usr/bin/env python3
"""Summarize the env-gated decode/track dumps from a replay.

The e2e process writes these only when asked:

  APOLLO_E2E_DECODE_DUMP=/path/decode.jsonl \
  APOLLO_E2E_TRACK_DUMP=/path/track.jsonl \
  /tmp/e2e_kjy7/run_e2e.sh ...

decode.jsonl answers "was the object missed by the model or dropped by us?":
per frame it records the query/class grid, the confidence histogram over
queries, how many queries pass the score threshold, how many of those the
nuScenes x/y/z decode gate rejects, and the final published count.

track.jsonl records the tracker's per-frame counters, so ID churn can be
separated from missing detections.

Usage:
  python3 -I analyze_decode_dump.py decode.jsonl [track.jsonl]

This is diagnostic output, not a labeled recall/precision evaluation.
FlowAD uses APOLLO_FLOWAD_DECODE_DUMP and records class/quality/fused scores;
this script auto-detects that format. Kept thresholds are not changed by dumps.
"""

import argparse
import json
import statistics
from collections import Counter


def load(path):
    rows = []
    with open(path, "r", encoding="utf-8") as handle:
        for lineno, line in enumerate(handle, 1):
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                print(f"  {path}:{lineno}: unparsable line skipped")
    return rows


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


def flowad_summary(frames):
    """FlowAD proposals have separate class and centerness-fused scores."""
    print(f"FlowAD decode frames: {len(frames)}")
    print("  Diagnostic counts are not labelled recall/precision.")
    for key in ("finite", "class_pass", "fused_pass"):
        describe(key + "/frame", [r[key] for r in frames])
    labels = ["<0.05", "0.05-0.1", "0.1-0.2", "0.2-0.3", "0.3-0.5", ">=0.5"]
    for key in ("class_bins", "fused_bins"):
        total = [sum(r[key][i] for r in frames) for i in range(len(labels))]
        print(f"  {key}: " + ", ".join(
            f"{label}={n}" for label, n in zip(labels, total)))
    lost = []
    for frame in frames:
        threshold = frame["threshold"]
        lost.extend(q for q in frame["queries"]
                    if q["cls"] >= threshold and q["score"] < threshold)
    print("  class-qualified queries below the fused-score threshold: "
          f"{len(lost)} (not necessarily real objects)")
    print("  their class counts: " + str(dict(Counter(q["label"] for q in lost))))
    if lost:
        describe("their fused score", [q["score"] for q in lost])


def decode_summary(rows):
    if rows and "fused_pass" in rows[0]:
        flowad_summary(rows)
        return
    frames = [r for r in rows if r.get("tag", "decode") == "decode"]
    if not frames:
        print("decode: no frames")
        return
    print(f"decode frames: {len(frames)}")
    nq = Counter(r["nq"] for r in frames)
    nc = Counter(r["nc"] for r in frames)
    thr = Counter(r.get("thr") for r in frames)
    print(f"  queries per frame: {dict(nq)}  classes: {dict(nc)}  threshold: {dict(thr)}")

    describe("kept objects/frame", [r["kept"] for r in frames])
    describe("passed threshold/frame", [r["pass_thr"] for r in frames])
    describe("range-rejected/frame", [r.get("range_rejected", 0) for r in frames])
    describe("top-k truncated/frame", [r.get("truncated", 0) for r in frames])
    describe("best confidence/frame", [r["best_conf"] for r in frames])

    total_pass = sum(r["pass_thr"] for r in frames)
    total_rej = sum(r.get("range_rejected", 0) for r in frames)
    total_kept = sum(r["kept"] for r in frames)
    print(
        f"  totals: pass_thr={total_pass} range_rejected={total_rej}"
        f" kept={total_kept}"
        f"  range share of threshold passes="
        f"{(100.0 * total_rej / total_pass) if total_pass else 0.0:.1f}%"
    )

    # Frames where the model produced nothing above threshold at all: these are
    # model misses, not filter rejections (unless the model is being fed the
    # wrong images or calibration, which the image check covers).
    dead = sum(1 for r in frames if r["pass_thr"] == 0)
    weak = sum(1 for r in frames if r["best_conf"] < 0.3)
    print(
        f"  frames with zero queries above threshold: {dead}"
        f" ({100.0 * dead / len(frames):.1f}%)"
        f"  frames whose best confidence < 0.3: {weak}"
    )

    hist = [0] * 5
    for r in frames:
        for i, v in enumerate(r.get("conf_hist", [])[:5]):
            hist[i] += v
    total_q = sum(hist)
    if total_q:
        labels = ["<0.1", "0.1-0.3", "0.3-0.5", "0.5-0.7", ">=0.7"]
        parts = [f"{lab}: {100.0 * v / total_q:.1f}%" for lab, v in zip(labels, hist)]
        print("  per-query best-confidence: " + ", ".join(parts))

    class_pass = Counter()
    class_kept = Counter()
    for r in frames:
        for i, v in enumerate(r.get("class_pass", [])):
            class_pass[i] += v
        for i, v in enumerate(r.get("class_kept", [])):
            class_kept[i] += v
    if class_pass:
        print("  class: threshold-pass -> published")
        for idx in sorted(class_pass):
            print(f"    [{idx}] {class_pass[idx]:6d} -> {class_kept[idx]:6d}")

    # Why candidates were rejected: which axis violated the decode gate.
    axis_counts = Counter()
    forward_max = 0.0
    lateral_max = 0.0
    samples = []
    for r in frames:
        for cx, cy, cz, conf, cls in r.get("rejected", []):
            if abs(cy) > 35.0:
                axis_counts["|forward| > 35 m"] += 1
                forward_max = max(forward_max, abs(cy))
            if abs(cx) > 20.0:
                axis_counts["|lateral| > 20 m"] += 1
                lateral_max = max(lateral_max, abs(cx))
            if not -10.0 <= cz <= 10.0:
                axis_counts["z outside [-10, 10] m"] += 1
            samples.append((cy, cx, cz, conf, cls))
    if axis_counts:
        print(f"  rejection causes (sampled, <=8/frame): {dict(axis_counts)}")
        print(
            f"  sampled beyond-forward max |y| {forward_max:.1f} m,"
            f" beyond-lateral max |x| {lateral_max:.1f} m"
        )
    if samples:
        samples.sort(key=lambda s: -s[3])
        print("  top rejected samples (forward, lateral, z, conf, class):")
        for cy, cx, cz, conf, cls in samples[:8]:
            print(f"    y={cy:7.2f} x={cx:7.2f} z={cz:6.2f} conf={conf:.3f} cls={cls}")

    # Published objects in the model frame (y forward, x lateral). Class
    # semantics can only be judged against the images; the distance spread
    # shows whether a class is used for near or far objects.
    per_class = {}
    for r in frames:
        for cls, cx, cy, conf in r.get("objs", []):
            per_class.setdefault(int(cls), []).append((cy, cx, conf))
    if per_class:
        print("  published objects by class (count, forward p50/p95 m, |lateral| p50 m):")
        for cls in sorted(per_class):
            vals = per_class[cls]
            fwd = [v[0] for v in vals]
            lat = [abs(v[1]) for v in vals]
            print(
                f"    [{cls}] n={len(vals):5d}"
                f"  forward p50 {pct(fwd, 0.5):6.2f} p95 {pct(fwd, 0.95):6.2f}"
                f"  |lat| p50 {pct(lat, 0.5):5.2f}"
            )


def track_summary(rows):
    frames = [r for r in rows if r.get("tag") == "track"]
    if not frames:
        print("track: no frames")
        return
    print(f"track frames: {len(frames)}")
    total_det = sum(r["det"] for r in frames)
    total_matched = sum(r["matched"] for r in frames)
    total_births = sum(r["births"] for r in frames)
    total_expired = sum(r["expired"] for r in frames)
    total_coasting = sum(r["coasting"] for r in frames)
    print(
        f"  detections={total_det} matched={total_matched}"
        f" ({100.0 * total_matched / total_det if total_det else 0.0:.1f}%)"
        f" births={total_births} expired={total_expired}"
    )
    describe("matched/frame", [r["matched"] for r in frames])
    describe("births/frame", [r["births"] for r in frames])
    describe("coasting tracks/frame", [r["coasting"] for r in frames])
    describe("live tracks/frame", [r["tracks"] for r in frames])
    describe("velocity overrides/frame", [r.get("vel_override", 0) for r in frames])
    resets = sum(r.get("reset", 0) for r in frames)
    dups = sum(r.get("dup_ts", 0) for r in frames)
    if resets or dups:
        print(f"  tracker resets={resets} duplicate timestamps={dups}")

    # A detection that starts a fresh track means association gave up on it;
    # compare that with how many detections exist, per frame.
    bad = [r for r in frames if r["det"] > 0 and r["births"] > r["matched"]]
    print(
        f"  frames where new tracks outnumber matches: {len(bad)}"
        f" ({100.0 * len(bad) / len(frames):.1f}%)"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("decode", help="decode dump jsonl")
    parser.add_argument("track", nargs="?", help="track dump jsonl")
    args = parser.parse_args()
    print("=== decode ===")
    decode_summary(load(args.decode))
    if args.track:
        print("=== track ===")
        track_summary(load(args.track))


if __name__ == "__main__":
    main()

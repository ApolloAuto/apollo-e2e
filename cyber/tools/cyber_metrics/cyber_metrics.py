#!/usr/bin/env python3
"""Print the runtime metrics snapshots that Cyber processes export.

Enable export with CYBER_METRICS_MODE=basic (or detailed) before starting a
process. Each process rewrites <dir>/<dag or binary>.<pid>.json every second;
the default dir is ${APOLLO_ENV_WORKROOT:-/apollo}/dumps/metrics.

Latency percentiles use each histogram's window_seconds (60 s tumbling
window). Rates divide by rate_elapsed_seconds, the seconds that actually
hold samples, capped by rate_window_seconds. Read the files while the
system runs or right after it stops.
"""

import argparse
import glob
import json
import os
import sys


def ms(dist, key):
    if not isinstance(dist, dict):
        return "-"
    value = dist.get(key)
    return "-" if value is None else "%.2f" % (value / 1e6)


def drops(e):
    d = e.get("drop_count", {})
    total = sum(v for v in d.values() if isinstance(v, int))
    return str(total) if total else "0"


ROWS = {
    "writer": ("publish_latency", lambda e: "%.1f" % (e.get("publish_rate") or 0)),
    "receiver": ("transport_latency", lambda e: "%.1f" % (e.get("receive_rate") or 0)),
    "consumer": ("callback_latency", lambda e: str(e.get("callback_count", 0))),
    "task": ("scheduling_latency", lambda e: str(e.get("scheduling_count", 0))),
}

HEADER = ("kind", "channel / name", "rate|count", "lat p50", "p99", "max",
          "drops", "errors")


def endpoint_rows(snapshot, channel_filter):
    rows = []
    for e in snapshot.get("endpoints", []):
        kind = e.get("kind", "?")
        name = e.get("channel") or e.get("task") or ""
        if kind == "consumer" and e.get("consumer"):
            name = "%s <- %s" % (name, e["consumer"])
        if channel_filter and channel_filter not in name:
            continue
        field, rate = ROWS.get(kind, ("", lambda _: "-"))
        dist = e.get(field)
        errors = e.get("publish_error_count", 0) + e.get(
            "callback_error_count", 0)
        rows.append((kind, name, rate(e), ms(dist, "p50_ns"),
                     ms(dist, "p99_ns"), ms(dist, "max_ns"), drops(e),
                     str(errors)))
    order = {"writer": 0, "receiver": 1, "consumer": 2, "task": 3}
    rows.sort(key=lambda r: (order.get(r[0], 9), r[1]))
    return rows


def window_summary(snapshot):
    caps = set()
    elapsed = set()
    histograms = set()
    for endpoint in snapshot.get("endpoints", []):
        cap = endpoint.get("rate_window_seconds")
        if isinstance(cap, (int, float)):
            caps.add(cap)
        span = endpoint.get("rate_elapsed_seconds")
        if isinstance(span, (int, float)):
            elapsed.add(span)
        for key in ("publish_latency", "transport_latency", "callback_latency",
                    "scheduling_latency"):
            dist = endpoint.get(key)
            if (isinstance(dist, dict) and "reason" not in dist and
                    isinstance(dist.get("window_seconds"), (int, float))):
                histograms.add(dist["window_seconds"])

    def shown(values):
        return ",".join(str(v) for v in sorted(values))

    parts = []
    if caps:
        parts.append("rate cap %s s" % shown(caps))
    if elapsed:
        parts.append("rate elapsed %s s" % shown(elapsed))
    if histograms:
        parts.append("latency window %s s" % shown(histograms))
    return "; ".join(parts)


def print_table(rows):
    widths = [max(len(str(r[i])) for r in rows + [HEADER])
              for i in range(len(HEADER))]
    for r in [HEADER] + rows:
        print("  ".join(str(c).ljust(widths[i]) if i < 2 else
                        str(c).rjust(widths[i]) for i, c in enumerate(r)))


def main():
    default_dir = os.path.join(os.environ.get("APOLLO_ENV_WORKROOT", "/apollo"),
                               "dumps", "metrics")
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("paths", nargs="*",
                   help="snapshot files or directories (default %s)" %
                   default_dir)
    p.add_argument("-c", "--channel", default="",
                   help="only rows whose channel or name contains this text")
    p.add_argument("--json", action="store_true",
                   help="print the merged raw snapshots as JSON")
    a = p.parse_args()

    files = []
    for path in a.paths or [default_dir]:
        if os.path.isdir(path):
            files.extend(sorted(glob.glob(os.path.join(path, "*.json"))))
        else:
            files.append(path)
    if not files:
        print("no metrics snapshots found; start processes with "
              "CYBER_METRICS_MODE=basic", file=sys.stderr)
        return 1

    snapshots = []
    for f in files:
        try:
            with open(f) as fh:
                snapshots.append((f, json.load(fh)))
        except (OSError, ValueError) as err:
            print("skip %s: %s" % (f, err), file=sys.stderr)
    if a.json:
        json.dump({f: s for f, s in snapshots}, sys.stdout, indent=1)
        print()
        return 0
    for f, s in snapshots:
        print("== %s  mode=%s  series=%s" %
              (os.path.basename(f), s.get("mode"), s.get("live_series")))
        summary = window_summary(s)
        if summary:
            print(summary)
        rows = endpoint_rows(s, a.channel)
        if rows:
            print_table(rows)
        print()
    print("latency columns are ms over each histogram window_seconds: "
          "writer=publish, receiver=send->dispatch, consumer=callback, "
          "task=scheduling. rates use rate_elapsed_seconds, capped by "
          "rate_window_seconds")
    return 0


if __name__ == "__main__":
    sys.exit(main())

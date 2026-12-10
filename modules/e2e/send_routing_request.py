#!/usr/bin/env python3
"""
Publish a minimal Apollo RoutingRequest to routing module.

Usage examples:
  python3 routing_tool/send_routing_request.py --start "586420.1,4141220.8" --end "586650.2,4141350.6"
  python3 routing_tool/send_routing_request.py --start "586420.1,4141220.8" --end "586650.2,4141350.6" --via "586500.0,4141280.0;586560.0,4141310.0"
"""
from __future__ import annotations

import argparse
import os
import sys
import time


def _inject_apollo_python_paths() -> None:
    script_dir = os.path.dirname(os.path.abspath(__file__))
    apollo_root = os.path.normpath(os.path.join(script_dir, ".."))
    candidates = [
        os.path.join(apollo_root, ".aem/envroot/opt/apollo/neo/python"),
        os.path.join(apollo_root, "cyber/python"),
    ]
    for p in candidates:
        if os.path.isdir(p) and p not in sys.path:
            sys.path.insert(0, p)


def _parse_xy(text: str) -> tuple[float, float]:
    parts = [v.strip() for v in text.split(",")]
    if len(parts) != 2:
        raise ValueError(f"Invalid point '{text}', expected 'x,y'")
    return float(parts[0]), float(parts[1])


def _parse_via(via_text: str) -> list[tuple[float, float]]:
    if not via_text:
        return []
    points = []
    for token in via_text.split(";"):
        token = token.strip()
        if not token:
            continue
        points.append(_parse_xy(token))
    return points


def main() -> int:
    parser = argparse.ArgumentParser(description="Publish /apollo/raw_routing_request")
    parser.add_argument("--start", required=True, help="Start point 'x,y'")
    parser.add_argument("--end", required=True, help="End point 'x,y'")
    parser.add_argument(
        "--via",
        default="",
        help="Optional via points: 'x1,y1;x2,y2;...'",
    )
    parser.add_argument(
        "--channel",
        default="/apollo/raw_routing_request",
        help="Routing request channel",
    )
    parser.add_argument(
        "--repeat",
        type=int,
        default=3,
        help="Publish times for reliability",
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.2,
        help="Interval seconds between publishes",
    )
    args = parser.parse_args()

    _inject_apollo_python_paths()
    try:
        from cyber.python.cyber_py3 import cyber
        from modules.common_msgs.routing_msgs import routing_pb2
    except Exception as e:
        print(f"[ERROR] Failed to import Apollo python modules: {e}")
        return 2

    sx, sy = _parse_xy(args.start)
    ex, ey = _parse_xy(args.end)
    vias = _parse_via(args.via)

    cyber.init("minimal_routing_request_sender")
    node = cyber.Node("minimal_routing_request_sender_node")
    writer = node.create_writer(args.channel, routing_pb2.RoutingRequest)

    req = routing_pb2.RoutingRequest()
    req.header.timestamp_sec = time.time()
    req.header.module_name = "minimal_routing_request_sender"
    req.header.sequence_num = int(time.time() * 1000) % 1000000000

    wp = req.waypoint.add()
    wp.pose.x = sx
    wp.pose.y = sy

    for vx, vy in vias:
        mid = req.waypoint.add()
        mid.pose.x = vx
        mid.pose.y = vy

    wp = req.waypoint.add()
    wp.pose.x = ex
    wp.pose.y = ey

    print(
        f"[INFO] Publishing RoutingRequest: start=({sx},{sy}) end=({ex},{ey}) "
        f"via_count={len(vias)} channel={args.channel}"
    )

    repeat = max(1, args.repeat)
    for i in range(repeat):
        req.header.timestamp_sec = time.time()
        req.header.sequence_num += 1
        writer.write(req)
        print(f"[INFO] published {i + 1}/{repeat}")
        if i + 1 < repeat:
            time.sleep(max(0.0, args.interval))

    time.sleep(0.1)
    cyber.shutdown()
    print("[OK] done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


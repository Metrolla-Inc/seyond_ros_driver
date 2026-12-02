#!/usr/bin/env python3
"""Smoke checker: subscribe to a PointCloud2 topic and require clouds decoded from fake_seyond.py.

Requires N clouds (after the first, which can be partial) on TOPIC with header.frame_id FRAME,
fields x y z intensity among them, at least MIN_POINTS points each, every point RANGE_M from the
sensor (the driver's coordinate_mode 3 only permutes axes), and header stamps 100 ms apart from the
synthetic frames' start times (--stamps recorded, the default) or, with --stamps now (recording
playback's RECORDING_STAMPS=now), stamps within 5 s of this host's clock, strictly increasing and
spaced one frame (100 ms, +-20 ms) apart except at a loop, where they still never go back. Prints a
JSON summary; exit 0 on success, 1 otherwise.

Compact data (fake_seyond.py --data compact, converted with its angle table): the SDK adds the
Robin-W's own position corrections (lookup_xyz_adjustment_, int8 millimetres per axis), so
--tolerance 0.25 there; --fov H V also requires every point within H degrees across and V degrees
up or down (the synthetic table's 55 and 12.5, plus the corrections).

Usage: check_cloud.py TOPIC FRAME [--clouds 3] [--min-points 2000] [--timeout 60] [--stamps recorded|now]
                      [--tolerance 0.001] [--fov H V]
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2

RANGE_M = 10.0
START_S = 1767323045.0  # fake_seyond.START_US
FRAME_S = 0.1


def summarise(m: PointCloud2, tolerance: float = 0.001, fov=None) -> dict:
    data = bytes(m.data)
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    bad, lo, hi, outside = 0, math.inf, 0.0, 0
    for i in range(n):
        x, y, z = struct.unpack_from("<fff", data, i * m.point_step + off["x"])
        r = math.sqrt(x * x + y * y + z * z)
        lo, hi = min(lo, r), max(hi, r)
        if abs(r - RANGE_M) > tolerance:
            bad += 1
        # coordinate_mode 3: x forward, y left, z up
        if fov and r > 0 and (abs(math.degrees(math.atan2(y, x))) > fov[0]
                              or abs(math.degrees(math.asin(max(-1.0, min(1.0, z / r))))) > fov[1]):
            outside += 1
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    return {"stamp": f"{m.header.stamp.sec}.{m.header.stamp.nanosec:09d}", "frame_id": m.header.frame_id,
            "points": n, "fields": [f.name for f in m.fields], "point_step": m.point_step,
            "range_min": round(lo, 5), "range_max": round(hi, 5), "off_range": bad, "outside_fov": outside,
            "frame_number": round((stamp - START_S) / FRAME_S, 3)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("topic")
    ap.add_argument("frame")
    ap.add_argument("--clouds", type=int, default=3)
    ap.add_argument("--min-points", type=int, default=2000)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--stamps", choices=("recorded", "now"), default="recorded")
    ap.add_argument("--tolerance", type=float, default=0.001, help="metres from RANGE_M")
    ap.add_argument("--fov", type=float, nargs=2, metavar=("H", "V"), help="degrees across, up/down")
    a = ap.parse_args()
    got: list[PointCloud2] = []
    arrived: list[float] = []
    rclpy.init()
    node = rclpy.create_node("seyond_smoke_check")
    node.create_subscription(PointCloud2, a.topic, lambda m: (got.append(m), arrived.append(time.time())),
                             QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.monotonic()
    while len(got) < a.clouds + 1 and time.monotonic() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    rclpy.shutdown()
    clouds = [summarise(m, a.tolerance, a.fov) for m in got[1:a.clouds + 1]]
    problems = []
    if len(clouds) < a.clouds:
        problems.append(f"{len(got)} clouds on {a.topic} in {a.timeout:g} s, wanted {a.clouds + 1}")
    for c in clouds:
        if c["frame_id"] != a.frame:
            problems.append(f"frame_id {c['frame_id']!r}, wanted {a.frame!r}")
        if not {"x", "y", "z", "intensity"} <= set(c["fields"]):
            problems.append(f"fields {c['fields']} lack x y z intensity")
        if c["points"] < a.min_points:
            problems.append(f"{c['points']} points, wanted at least {a.min_points}")
        if c["off_range"]:
            problems.append(f"{c['off_range']} points not {RANGE_M} m (+-{a.tolerance:g}) from the sensor")
        if c["outside_fov"]:
            problems.append(f"{c['outside_fov']} points outside +-{a.fov[0]:g} x +-{a.fov[1]:g} degrees")
        if a.stamps == "recorded" and (abs(c["frame_number"] - round(c["frame_number"])) > 1e-3
                                       or c["frame_number"] < 0):
            problems.append(f"stamp {c['stamp']} is not a synthetic frame start")
    if a.stamps == "now":
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in got[1:a.clouds + 1]]
        for s, t in zip(stamps, arrived[1:a.clouds + 1]):
            if abs(s - t) > 5.0:
                problems.append(f"stamp {s:.3f} is {s - t:+.3f} s from this host's clock at arrival")
        gaps = [b - a_ for a_, b in zip(stamps, stamps[1:])]
        if any(g <= 0 for g in gaps):
            problems.append(f"stamps go back or repeat: smallest step {min(gaps):.3f} s")
        spaced = [g for g in gaps if abs(g - FRAME_S) <= 0.02]
        if gaps and len(spaced) < len(gaps) - max(1, len(gaps) // 50):
            problems.append(f"only {len(spaced)} of {len(gaps)} steps are one frame apart")
    print(json.dumps({"topic": a.topic, "clouds": clouds, "problems": problems}, indent=1))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())

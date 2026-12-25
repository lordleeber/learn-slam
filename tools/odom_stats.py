#!/usr/bin/env python3
"""Statistics of what an independent subscriber received (ROADMAP step-3).

Input (written by tools/odom_recorder.py, one row per message, as received):
  odom.csv:   stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id
  images.csv: stamp_ns,recv_ns   (optional: cam0 images seen by the same recorder)
  stamp_ns = header.stamp in ns; recv_ns = time.time_ns() when the callback ran.
Output (JSON):
  received, frames (image frames in the bag), coverage = received / frames,
  rate_hz (received messages over the receive-time span), stamps_monotonic and
  non_increasing (messages whose stamp is not greater than the one before:
  repeats or going back), frame_id / child_frame_id seen, and latency_ms
  (min / median / p95 / max of odom recv - image recv for the same stamp;
  both clocks are the recorder's own, so no cross-process clock enters).
--tum: the received poses as TUM ("t[s] x y z qx qy qz qw"), the stamp
printed from the integer ns with 9 decimals, numbers copied as received.
Jumps: steps between consecutive received positions longer than --jump-m
(default 0.5 m; EuRoC moves < 0.1 m per frame at 20 Hz): count, list, max.
Segments: --split-at-ns T ... (the stamps of the frames at which the node
saw ORB-SLAM3's map change: IMU initialisation, loop closure, map merge)
cut the stream into pieces that each live in ONE world frame; reported
with their sizes, and --tum-last-segment writes the last piece (from the
last split on) as TUM.
Exit: 0 ok (also for an empty recording), 2 usage / missing input.
"""
import argparse
import csv
import json
import statistics
import sys
from pathlib import Path


def pct(values, p):
    v = sorted(values)
    return v[min(len(v) - 1, int(round(p * (len(v) - 1))))]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--odom-csv", required=True, type=Path)
    ap.add_argument("--images-csv", type=Path)
    ap.add_argument("--frames", type=int, required=True, help="image frames in the bag")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--tum", type=Path)
    ap.add_argument("--jump-m", type=float, default=0.5)
    ap.add_argument("--split-at-ns", type=int, nargs="*", default=[])
    ap.add_argument("--tum-last-segment", type=Path)
    a = ap.parse_args(argv)
    if not a.odom_csv.is_file():
        print(f"odom_stats: {a.odom_csv} not found", file=sys.stderr)
        return 2
    with open(a.odom_csv) as f:
        rows = list(csv.DictReader(f))
    stamps = [int(r["stamp_ns"]) for r in rows]
    recv = [int(r["recv_ns"]) for r in rows]
    non_inc = sum(1 for p, q in zip(stamps, stamps[1:]) if q <= p)
    out = {
        "received": len(rows),
        "frames": a.frames,
        "coverage": (len(rows) / a.frames) if a.frames else 0.0,
        "stamps_monotonic": non_inc == 0,
        "non_increasing": non_inc,
        "frame_id": sorted({r["frame_id"] for r in rows}),
        "child_frame_id": sorted({r["child_frame_id"] for r in rows}),
        "rate_hz": None,
        "latency_ms": None,
        "latency_matched": 0,
    }
    if len(rows) >= 2 and recv[-1] > recv[0]:
        out["rate_hz"] = (len(rows) - 1) / ((recv[-1] - recv[0]) / 1e9)
    if a.images_csv is not None and a.images_csv.is_file() and rows:
        with open(a.images_csv) as f:
            img = {int(r["stamp_ns"]): int(r["recv_ns"]) for r in csv.DictReader(f)}
        lat = [(rv - img[st]) / 1e6 for st, rv in zip(stamps, recv) if st in img]
        out["latency_matched"] = len(lat)
        if lat:
            out["latency_ms"] = {"min": min(lat), "median": statistics.median(lat),
                                 "p95": pct(lat, 0.95), "max": max(lat)}
    pos = [(float(r["x"]), float(r["y"]), float(r["z"])) for r in rows]
    steps = [sum((q[k] - p[k]) ** 2 for k in range(3)) ** 0.5 for p, q in zip(pos, pos[1:])]
    big = [{"stamp_ns": stamps[i + 1], "step_m": s} for i, s in enumerate(steps) if s > a.jump_m]
    out["jumps"] = {"threshold_m": a.jump_m, "count": len(big), "list": big[:20],
                    "max_step_m": max(steps) if steps else None}
    cuts = sorted(a.split_at_ns)
    bounds = [None] + cuts + [None]
    segs = []
    for lo, hi in zip(bounds, bounds[1:]):
        n = sum(1 for st in stamps if (lo is None or st >= lo) and (hi is None or st < hi))
        segs.append({"from_ns": lo, "n": n})
    out["segments"] = segs
    start = cuts[-1] if cuts else None
    last_rows = [(r, st) for r, st in zip(rows, stamps) if start is None or st >= start]
    out["last_segment"] = {"from_ns": start, "n": len(last_rows),
                           "fraction": (len(last_rows) / len(rows)) if rows else 0.0}

    def tum(path, pairs):
        with open(path, "w") as f:
            for r, st in pairs:
                sec, nsec = divmod(st, 1_000_000_000)
                f.write(f"{sec}.{nsec:09d} {r['x']} {r['y']} {r['z']} "
                        f"{r['qx']} {r['qy']} {r['qz']} {r['qw']}\n")
    if a.tum:
        tum(a.tum, zip(rows, stamps))
    if a.tum_last_segment:
        tum(a.tum_last_segment, last_rows)
    text = json.dumps(out, indent=2) + "\n"
    if a.json:
        a.json.write_text(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())

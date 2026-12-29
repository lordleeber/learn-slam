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
  With a recv_sim_ns column (odom_recorder.py --clock-topic, step-16: the
  newest simulated time the recorder had seen when the pose arrived) also
  latency_sim_ms = recv_sim - stamp, in the simulator's clock (PX4 in
  lockstep runs on it); rows without a value are left out of it.
--tum: the received poses as TUM ("t[s] x y z qx qy qz qw"), the stamp
printed from the integer ns with 9 decimals, numbers copied as received.
Jumps: steps between consecutive received positions longer than --jump-m
(default 0.5 m; EuRoC moves < 0.1 m per frame at 20 Hz): count, list, max;
each jump's since_change_s (time since the latest split at or before it,
null if none) and unmarked (jumps with no split in the --marked-within-s
before them, default 2 s: the stream can switch frames some frames after
the node saw the change).
Segments: --split-at-ns T ... (the stamps of the frames at which the node
saw ORB-SLAM3's world frame change: new or reset map, IMU initialisation,
loop correction, global BA; patches/orbslam3/0005) cut the stream into
pieces that are meant to each live in ONE world frame (--split-at-jumps:
also at every jump, since the stream can keep the old frame for some frames
after the mark); reported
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
    ap.add_argument("--split-at-jumps", action="store_true",
                    help="also cut segments at every jump (a step > --jump-m is a frame switch)")
    ap.add_argument("--min-last-segment", type=int, default=10,
                    help="the last segment is the last piece with at least this many poses")
    ap.add_argument("--marked-within-s", type=float, default=2.0,
                    help="a jump counts as marked if a map change came at most this long before it")
    a = ap.parse_args(argv)
    if not a.odom_csv.is_file():
        print(f"odom_stats: {a.odom_csv} not found", file=sys.stderr)
        return 2
    fields = ("stamp_ns", "recv_ns", "x", "y", "z", "qx", "qy", "qz", "qw", "frame_id", "child_frame_id")
    with open(a.odom_csv) as f:
        all_rows = list(csv.DictReader(f))

    def ok_row(r):
        # a recorder killed mid-row leaves a short last line: skip and count it
        if any(r.get(k) in (None, "") for k in fields):
            return False
        try:
            int(r["stamp_ns"]), int(r["recv_ns"]), [float(r[k]) for k in fields[2:9]]
        except ValueError:
            return False
        return True
    rows = [r for r in all_rows if ok_row(r)]
    stamps = [int(r["stamp_ns"]) for r in rows]
    recv = [int(r["recv_ns"]) for r in rows]
    non_inc = sum(1 for p, q in zip(stamps, stamps[1:]) if q <= p)
    out = {
        "received": len(rows),
        "bad_rows": len(all_rows) - len(rows),
        "frames": a.frames,
        "coverage": (len(rows) / a.frames) if a.frames else 0.0,
        "stamps_monotonic": non_inc == 0,
        "non_increasing": non_inc,
        "frame_id": sorted({r["frame_id"] for r in rows}),
        "child_frame_id": sorted({r["child_frame_id"] for r in rows}),
        "rate_hz": None,
        "latency_ms": None,
        "latency_matched": 0,
        "latency_sim_ms": None,
        "latency_sim_matched": 0,
    }
    sim = []
    for r, st in zip(rows, stamps):
        v = r.get("recv_sim_ns")
        if v not in (None, ""):
            try:
                sim.append((int(v) - st) / 1e6)
            except ValueError:
                pass
    if sim:
        out["latency_sim_matched"] = len(sim)
        out["latency_sim_ms"] = {"min": min(sim), "median": statistics.median(sim),
                                 "p95": pct(sim, 0.95), "max": max(sim)}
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
    cuts = sorted(a.split_at_ns)
    big = []
    for i, step in enumerate(steps):
        if step > a.jump_m:
            st = stamps[i + 1]
            before = [c for c in cuts if c <= st]
            big.append({"stamp_ns": st, "step_m": step,
                        "since_change_s": (st - before[-1]) / 1e9 if before else None})
    unmarked = sum(1 for j in big if j["since_change_s"] is None or j["since_change_s"] > a.marked_within_s)
    out["jumps"] = {"threshold_m": a.jump_m, "count": len(big), "list": big[:20],
                    "max_step_m": max(steps) if steps else None,
                    "marked_within_s": a.marked_within_s, "unmarked": unmarked}
    if a.split_at_jumps:
        cuts = sorted(set(cuts) | {j["stamp_ns"] for j in big})
    bounds = [None] + cuts + [None]
    segs = []
    for lo, hi in zip(bounds, bounds[1:]):
        n = sum(1 for st in stamps if (lo is None or st >= lo) and (hi is None or st < hi))
        segs.append({"from_ns": lo, "n": n})
    out["segments"] = segs
    # the last piece with enough poses to evaluate (a cut on one of the last
    # poses would leave 0-1); the poses after it are counted as skipped
    k = len(segs) - 1
    while k > 0 and segs[k]["n"] < a.min_last_segment:
        k -= 1
    lo, hi = bounds[k], bounds[k + 1]
    last_rows = [(r, st) for r, st in zip(rows, stamps)
                 if (lo is None or st >= lo) and (hi is None or st < hi)]
    out["last_segment"] = {"from_ns": lo, "n": len(last_rows),
                           "fraction": (len(last_rows) / len(rows)) if rows else 0.0}
    if k < len(segs) - 1:
        out["last_segment"]["skipped_tail"] = sum(s["n"] for s in segs[k + 1:])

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

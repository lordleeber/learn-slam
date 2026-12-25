#!/usr/bin/env python3
"""Check a converted EuRoC ROS 2 bag against the ASL folders (ROADMAP G4).

What "preserved" means here, checked message by message:
- every ASL stream (mav0/cam0, cam1, imu0) has a topic with the expected
  ROS 2 type (/cam0/image_raw, /cam1/image_raw: sensor_msgs/msg/Image;
  /imu0: sensor_msgs/msg/Imu), with as many messages as data.csv rows;
- header.stamp of the k-th message == the k-th ASL timestamp, within
  IMU_TOL = 1e-9
STAMP_TOL_NS = 128 ns. Measured on MH_01 (2026-12-25): the bag's stamps
  are exact (...555500) while the ASL data.csv ones went through a float64
  on export (...555584; the float64 spacing at 1.4e18 ns is 256 ns, so
  rounding moves a stamp by at most 128 ns); |diff| <= 108 ns there. Both
  name the same instant (EuRoC: mid-exposure, VI-Sensor clock). The report
  gives min/max of bag − ASL and how many are exactly equal;
- for a few images (first, middle, last of each camera) the pixel bytes
  equal the PNG in the ASL folder;
- every IMU message's angular_velocity and linear_acceleration equal the
  CSV row's w_RS_S and a_RS_S within IMU_TOL = 1e-9 (on MH_01 they are
  bit-identical doubles).
Also reported, not judged: every other topic (EuRoC has /leica/position or
/vicon/... ground-truth topics), the bag's receive time minus header.stamp
(the ROS 1 recorder's latency; ros2 bag play schedules messages by THIS
time, not by header.stamp), image encodings and frame_ids.

Usage: inspect_euroc_bag.py --bag ROS2_BAG_DIR --mav0 MAV0_DIR [--json OUT]
Exit: 0 all checks pass, 1 a check fails (named on stderr), 2 usage/input.
Prints a Markdown table (for docs/baseline.md) on stdout.
"""
import argparse
import json
import statistics
import sys
from pathlib import Path

import numpy as np

IMU_TOL = 1e-9
STAMP_TOL_NS = 128  # half the float64 spacing at EuRoC's ~1.4e18 ns
EXPECTED = {  # topic -> (ROS 2 type, ASL stream)
    "/cam0/image_raw": ("sensor_msgs/msg/Image", "cam0"),
    "/cam1/image_raw": ("sensor_msgs/msg/Image", "cam1"),
    "/imu0": ("sensor_msgs/msg/Imu", "imu0"),
}


def asl_rows(mav0, stream):
    rows = []
    with open(mav0 / stream / "data.csv") as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            rows.append(line.strip().split(","))
    return rows


def ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--bag", required=True, type=Path)
    ap.add_argument("--mav0", required=True, type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--pixel-samples", type=int, default=3,
                    help="images per camera whose pixels are compared (default 3)")
    a = ap.parse_args()
    if not (a.bag / "metadata.yaml").is_file():
        print(f"error: {a.bag} is not a ROS 2 bag (no metadata.yaml)", file=sys.stderr)
        return 2
    for s in ("cam0", "cam1", "imu0"):
        if not (a.mav0 / s / "data.csv").is_file():
            print(f"error: {a.mav0}/{s}/data.csv missing", file=sys.stderr)
            return 2

    from PIL import Image
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    asl = {s: asl_rows(a.mav0, s) for s in ("cam0", "cam1", "imu0")}
    problems = []
    topics = {}
    pixels_checked = 0
    pixels_equal = True
    with AnyReader([a.bag], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as reader:
        meta_storage = getattr(reader.readers[0], "storage_identifier", None)
        for c in reader.connections:
            topics.setdefault(c.topic, {"type": c.msgtype, "count": 0, "stamps": [],
                                        "log": [], "encoding": set(), "frame_id": set(),
                                        "qos": c.ext.offered_qos_profiles
                                        if hasattr(c.ext, "offered_qos_profiles") else None})
        want_px = {}
        for topic, (_, stream) in EXPECTED.items():
            if stream.startswith("cam"):
                n = len(asl[stream])
                idx = sorted({0, n // 2, n - 1})[: a.pixel_samples] if n else []
                want_px[topic] = set(idx)
        index = {t: 0 for t in topics}
        for conn, t_log, raw in reader.messages():
            rec = topics[conn.topic]
            k = index[conn.topic]
            index[conn.topic] += 1
            rec["count"] += 1
            if conn.topic not in EXPECTED and not conn.msgtype.endswith("Stamped"):
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            if not hasattr(msg, "header"):
                continue
            rec["stamps"].append(ns(msg.header.stamp))
            rec["log"].append(t_log)
            rec["frame_id"].add(msg.header.frame_id)
            if conn.topic == "/imu0" and k < len(asl["imu0"]):
                row = [float(x) for x in asl["imu0"][k][1:7]]
                got = [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z,
                       msg.linear_acceleration.x, msg.linear_acceleration.y,
                       msg.linear_acceleration.z]
                diff = max(abs(x - y) for x, y in zip(got, row))
                rec["imu_diff"] = max(rec.get("imu_diff", 0.0), diff)
                if diff > IMU_TOL:
                    rec["imu_bad"] = rec.get("imu_bad", 0) + 1
            if conn.msgtype == "sensor_msgs/msg/Image":
                rec["encoding"].add(msg.encoding)
                if k in want_px.get(conn.topic, ()):
                    stream = EXPECTED[conn.topic][1]
                    rows = asl[stream]
                    if k < len(rows):
                        png = np.asarray(Image.open(a.mav0 / stream / "data" / rows[k][1]))
                        got = np.frombuffer(bytes(msg.data), np.uint8)
                        got = got.reshape(msg.height, msg.step)[:, : msg.width]
                        pixels_checked += 1
                        if png.shape != got.shape or not np.array_equal(png, got):
                            pixels_equal = False
                            problems.append(f"{conn.topic}: pixels of message {k} differ from "
                                            f"{stream}/data/{rows[k][1]}")

    out = {"bag": str(a.bag), "mav0": str(a.mav0), "storage": meta_storage, "topics": {}}
    for topic, rec in sorted(topics.items()):
        r = {"type": rec["type"], "count": rec["count"]}
        if rec["frame_id"]:
            r["frame_id"] = sorted(rec["frame_id"])
        if rec["encoding"]:
            r["encoding"] = sorted(rec["encoding"])
        if rec["stamps"]:
            st = np.array(rec["stamps"], dtype=np.int64)
            lg = np.array(rec["log"], dtype=np.int64)
            d_ms = (lg - st) / 1e6
            r["log_minus_stamp_ms"] = {"min": float(d_ms.min()),
                                       "median": float(statistics.median(d_ms.tolist())),
                                       "max": float(d_ms.max())}
            r["stamps_monotonic"] = bool(np.all(np.diff(st) > 0))
        if "imu_diff" in rec:
            r["imu_max_abs_diff"] = rec["imu_diff"]
            if rec.get("imu_bad"):
                problems.append(f"{topic}: {rec['imu_bad']} messages whose gyro/accel value differs "
                                f"from imu0/data.csv by more than {IMU_TOL}")
        if topic in EXPECTED:
            want_type, stream = EXPECTED[topic]
            r["asl_rows"] = len(asl[stream])
            if rec["type"] != want_type:
                problems.append(f"{topic}: type {rec['type']}, expected {want_type}")
            if rec["count"] != len(asl[stream]):
                problems.append(f"{topic}: {rec['count']} messages, "
                                f"{stream}/data.csv has {len(asl[stream])} rows")
            asl_t = [int(row[0]) for row in asl[stream]]
            n = min(len(asl_t), len(rec["stamps"]))
            d = [x - y for x, y in zip(rec["stamps"], asl_t)]
            if d:
                r["stamp_minus_asl_ns"] = {"min": min(d), "max": max(d),
                                           "n_exact": sum(1 for x in d if x == 0)}
            eq = len(asl_t) == len(rec["stamps"]) and all(abs(x) <= STAMP_TOL_NS for x in d)
            r["stamps_equal_asl"] = eq
            if not eq:
                n_diff = sum(1 for x in d if abs(x) > STAMP_TOL_NS)
                problems.append(f"{topic}: header.stamp differs from {stream}/data.csv by more "
                                f"than {STAMP_TOL_NS} ns ({n_diff} of {n} differ)")
        out["topics"][topic] = r
    for topic in EXPECTED:
        if topic not in topics:
            problems.append(f"{topic}: not in the bag")
    out["pixels_checked"] = pixels_checked
    out["pixels_equal_png"] = pixels_equal
    out["problems"] = problems
    out["ok"] = not problems

    print("| topic | type | messages | ASL rows | header.stamp − ASL (ns, min / max) "
          "| receive − stamp (ms, min / median / max) |")
    print("|---|---|---|---|---|---|")
    for topic, r in out["topics"].items():
        lm = r.get("log_minus_stamp_ms")
        lms = f"{lm['min']:.2f} / {lm['median']:.2f} / {lm['max']:.2f}" if lm else "—"
        sd = r.get("stamp_minus_asl_ns")
        eq = "—" if sd is None else (f"{sd['min']} / {sd['max']}"
                                     + ("" if r["stamps_equal_asl"] else " (OVER TOLERANCE)"))
        print(f"| {topic} | {r['type']} | {r['count']} | {r.get('asl_rows', '—')} | {eq} | {lms} |")
    print(f"\npixels compared with the PNGs: {pixels_checked} images, "
          f"{'all equal' if pixels_equal else 'DIFFERENT'}")
    if a.json:
        a.json.write_text(json.dumps(out, indent=2) + "\n")
    for p in problems:
        print(f"FAIL: {p}", file=sys.stderr)
    return 0 if out["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

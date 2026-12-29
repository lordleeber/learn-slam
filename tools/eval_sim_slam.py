#!/usr/bin/env python3
"""eval_sim_slam.py — evaluate one ORB-SLAM3 run on Gazebo data (step-16).

Reads what a run of scripts/run_ros2_sim_replay.sh (bag replay) or
scripts/run_sitl_gps_square.sh --slam (live) left in --run:
  odom.csv, images.csv   tools/odom_recorder.py (the independent subscriber)
  node_stats.json        the SLAM node (states, map_changes, track_ms)
  f_traj.txt             ORB-SLAM3's own trajectory, written at shutdown
and --truth, the Gazebo truth in the frame the mode reports (sim_truth.py:
cam0 for stereo, imu for stereo_inertial), on the 4 ms grid.

Three views, as in step-3, all SE(3)-aligned, poses matched at the same
stamp (--t-max-diff 0.001 s: the truth has a pose at every image stamp):
  online      every pose the recorder received,
  online_last the received poses from the last world-frame change on
              (map_changes and jumps; odom_stats.py --split-at-jumps),
  final       f_traj.txt.
The subscriber's numbers (received, coverage = received / --frames,
latency in wall time and, with recv_sim_ns, in simulated time) come from
odom_stats.py. A step between two received positions longer than
--jump-m (default 1.0 m) counts as a world-frame switch: the square is
flown at up to 10 m/s, 0.53 m between frames, so odom_stats' EuRoC default
of 0.5 m would cut the stream at every fast frame (step-16).
transport: odom_published (node) against received (recorder), the
receive rate of the odometry itself (step-3: received = published).
--update-run-json: also put the result into --run/run.json's "eval"
(re-evaluating a finished batch without running it again).

Writes --run/eval.json:
  {"subscriber": {...}, "node": {states, track_ms, map_changes},
   "online"|"online_last"|"final": null or {ate_rmse_m, ate_max_m,
   ate_median_m, rpe_rmse_m, n_matched, align}}
A view with nothing to evaluate is null (not an error).
Usage: eval_sim_slam.py --run DIR --truth TUM --frames N|auto [--jump-m M]
           [--update-run-json]
Exit: 0 written, 1 missing truth or run directory, 2 usage error.
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

TOOLS = Path(__file__).resolve().parent


def tool(name, *args):
    return subprocess.run([sys.executable, str(TOOLS / name), *map(str, args)],
                          capture_output=True, text=True)


def ate(est, fmt, truth):
    if not (Path(est).is_file() and Path(est).stat().st_size):
        return None
    with tempfile.TemporaryDirectory() as td:
        r = tool("eval_traj.py", "--est", est, "--est-format", fmt, "--ref", truth, "--ref-format", "tum",
                 "--align", "se3", "--t-max-diff", "0.001", "--out-dir", td)
        if r.returncode != 0:
            return {"error": (r.stderr or r.stdout).strip()[-300:]}
        m = json.loads((Path(td) / "metrics.json").read_text())
    return {"ate_rmse_m": m["ate"]["rmse"], "ate_max_m": m["ate"]["max"], "ate_median_m": m["ate"]["median"],
            "rpe_rmse_m": m["rpe"]["rmse"], "n_matched": m["n_matched"], "align": "se3"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", required=True, type=Path)
    ap.add_argument("--truth", required=True, type=Path)
    ap.add_argument("--frames", required=True,
                    help="image frames published, or auto: max(images in images.csv, node rx_cam0)")
    ap.add_argument("--jump-m", type=float, default=1.0)
    ap.add_argument("--update-run-json", action="store_true")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    if not a.truth.is_file() or not a.run.is_dir():
        print(f"error: need the run directory and the truth file ({a.run}, {a.truth})", file=sys.stderr)
        return 1
    d = a.run
    node = {}
    try:
        node = json.loads((d / "node_stats.json").read_text())
    except (OSError, ValueError):
        pass
    if a.frames == "auto":
        seen = 0
        if (d / "images.csv").is_file():
            import csv
            with open(d / "images.csv") as f:
                for r in csv.DictReader(f):   # a cut-off last row is no frame
                    try:
                        int(r["stamp_ns"]), int(r["recv_ns"])
                        seen += 1
                    except (TypeError, ValueError, KeyError):
                        pass
        a.frames = max(seen, int(node.get("rx_cam0") or 0))
    else:
        try:
            a.frames = int(a.frames)
        except ValueError:
            print("error: --frames must be a number or auto", file=sys.stderr)
            return 2
    splits = [c["stamp_ns"] for c in node.get("map_changes", [])]
    sub = {"received": 0, "frames": a.frames, "coverage": 0.0}
    if (d / "odom.csv").is_file():
        args = ["--odom-csv", d / "odom.csv", "--frames", a.frames, "--json", d / "subscriber.json",
                "--tum", d / "online.tum", "--split-at-jumps", "--tum-last-segment", d / "online_last.tum",
                "--jump-m", a.jump_m]
        if (d / "images.csv").is_file():
            args += ["--images-csv", d / "images.csv"]
        if splits:
            args += ["--split-at-ns", *splits]
        r = tool("odom_stats.py", *args)
        if r.returncode == 0:
            sub = json.loads((d / "subscriber.json").read_text())
    have = sub.get("received", 0) > 0
    out = {"subscriber": sub,
           "node": {k: node.get(k) for k in ("states", "track_ms", "map_changes", "frames_processed",
                                             "rx_cam0", "rx_cam1", "rx_imu", "unpaired_dropped", "max_queue",
                                             "odom_published")},
           "transport": {"odom_published": node.get("odom_published"), "odom_received": sub.get("received", 0),
                         "ratio": (sub.get("received", 0) / node["odom_published"]) if node.get("odom_published") else None},
           "online": ate(d / "online.tum", "tum", a.truth) if have else None,
           "online_last": ate(d / "online_last.tum", "tum", a.truth) if have else None,
           "final": ate(d / "f_traj.txt", "orbslam3", a.truth)}
    (d / "eval.json").write_text(json.dumps(out, indent=2) + "\n")
    if a.update_run_json and (d / "run.json").is_file():
        rj = json.loads((d / "run.json").read_text())
        rj["eval"] = out
        (d / "run.json").write_text(json.dumps(rj, indent=2) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())

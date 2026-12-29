#!/usr/bin/env python3
"""sim_truth.py — Gazebo truth of the x500_stereo model as a TUM trajectory.

The run scripts bridge the model's pose (gz PosePublisher, world frame ENU,
the model frame = base_link) to /model/<instance>/pose and record it in the
bag (step-4). SLAM reports a different frame, so this tool moves the truth
to the frame being evaluated (step-16):
  body : base_link (what the topic carries)
  imu  : stereo_link, where vio_imu sits: ORB-SLAM3's inertial modes report
         T_w_b of this IMU
  cam0 : the left camera's OPTICAL frame (x right, y down, z forward):
         ORB-SLAM3's stereo mode reports T_w_c of the (rectified) left
         camera; Gazebo's camera looks along its link's +x, so
         R_link_optical = [[0,0,1],[-1,0,0],[0,-1,0]]
The offsets are read from the model file (sim/models/x500_stereo/model.sdf:
stereo_link relative to base_link, left_camera_link relative to
stereo_link), not copied here.

Timing: the pose comes every 12 ms of simulated time (Gazebo's 4 ms steps,
a 100 Hz publisher), the images on the 4 ms grid but every 48/52 ms. The
nearest truth can be 6 ms away from an image, which at 4 m/s is 2.4 cm, so
by default the truth is interpolated onto the 4 ms grid (linear position,
slerp rotation, only between two poses at most --max-gap-ms apart):
every image stamp then has a truth pose at exactly its time.

Usage: sim_truth.py --bag DIR --out FILE.tum [--frame body|imu|cam0]
           [--model-sdf PATH] [--topic T] [--grid-ms 4] [--max-gap-ms 30]
  --grid-ms 0 writes the poses as recorded.
Exit: 0 written, 1 bad input (no bag, no pose messages), 2 usage error.
"""
import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

REPO = Path(__file__).resolve().parent.parent
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


class Fail(Exception):
    pass


def link_pose(sdf_text, link):
    """(R, t) of <link name=link> relative to the frame its <pose> names."""
    root = ET.fromstring(sdf_text)
    for el in root.iter("link"):
        if el.get("name") == link:
            pe = el.find("pose")
            if pe is None or not (pe.text or "").strip():
                return np.eye(3), np.zeros(3)
            v = [float(x) for x in pe.text.split()]
            if len(v) != 6:
                raise Fail(f"link {link}: pose needs 6 numbers, got {pe.text!r}")
            return Rotation.from_euler("xyz", v[3:]).as_matrix(), np.array(v[:3])
    raise Fail(f"model file has no link '{link}'")


def frame_offset(sdf_text, frame):
    """T_base_frame as (R, t)."""
    if frame == "body":
        return np.eye(3), np.zeros(3)
    Rs, ts = link_pose(sdf_text, "stereo_link")
    if frame == "imu":
        return Rs, ts
    Rl, tl = link_pose(sdf_text, "left_camera_link")
    return Rs @ Rl @ R_LINK_OPTICAL, ts + Rs @ tl


def apply_offset(p, q_xyzw, R_off, t_off):
    Rw = Rotation.from_quat(q_xyzw)
    return p + Rw.apply(t_off), (Rw * Rotation.from_matrix(R_off)).as_quat()


def resample(t_ns, p, q_xyzw, grid_ns, max_gap_ns):
    """Interpolate onto multiples of grid_ns lying between two poses at most
    max_gap_ns apart (and the poses that already lie on the grid)."""
    order = np.argsort(t_ns, kind="stable")
    t_ns, p, q_xyzw = t_ns[order], p[order], q_xyzw[order]
    keep = np.concatenate([[True], np.diff(t_ns) > 0])  # duplicate stamps: keep the first
    t_ns, p, q_xyzw = t_ns[keep], p[keep], q_xyzw[keep]
    g0 = -(-t_ns[0] // grid_ns) * grid_ns
    grid = np.arange(g0, t_ns[-1] + 1, grid_ns, dtype=np.int64)
    i = np.searchsorted(t_ns, grid, side="right") - 1  # t[i] <= g
    i = np.clip(i, 0, len(t_ns) - 1)
    exact = t_ns[i] == grid
    j = np.minimum(i + 1, len(t_ns) - 1)
    ok = exact | ((j > i) & (t_ns[j] - t_ns[i] <= max_gap_ns))
    grid, i, j, exact = grid[ok], i[ok], j[ok], exact[ok]
    w = np.where(exact, 0.0, (grid - t_ns[i]) / np.maximum(t_ns[j] - t_ns[i], 1))
    pos = p[i] + (p[j] - p[i]) * w[:, None]
    rots = Rotation.from_quat(q_xyzw)
    quat = np.empty((len(grid), 4))
    for k in range(len(grid)):  # pairwise slerp (scipy's Slerp needs increasing times)
        if exact[k] or i[k] == j[k]:
            quat[k] = q_xyzw[i[k]]
        else:
            s = Slerp([0.0, 1.0], Rotation.concatenate([rots[i[k]], rots[j[k]]]))
            quat[k] = s([w[k]]).as_quat()[0]
    return grid, pos, quat


def read_bag(bag, topic):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    if not (Path(bag) / "metadata.yaml").is_file():
        raise Fail(f"{bag}: not a ROS 2 bag (no metadata.yaml)")
    t, p, q = [], [], []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        con = [c for c in r.connections if c.topic == topic]
        if not con:
            raise Fail(f"{bag}: no topic {topic}")
        for c, _, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype)
            t.append(m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec)
            pp, qq = m.pose.position, m.pose.orientation
            p.append((pp.x, pp.y, pp.z))
            q.append((qq.x, qq.y, qq.z, qq.w))
    if len(t) < 2:
        raise Fail(f"{bag}: fewer than 2 messages on {topic}")
    return np.array(t, dtype=np.int64), np.array(p), np.array(q)


def write_tum(path, t_ns, p, q):
    with open(path, "w") as f:
        for k in range(len(t_ns)):
            f.write(f"{t_ns[k] // 1_000_000_000}.{t_ns[k] % 1_000_000_000:09d} "
                    + " ".join(repr(float(x)) for x in (*p[k], *q[k])) + "\n")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bag", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--frame", choices=["body", "imu", "cam0"], default="body")
    ap.add_argument("--model-sdf", default=str(REPO / "sim/models/x500_stereo/model.sdf"))
    ap.add_argument("--topic", default="/model/x500_stereo_0/pose")
    ap.add_argument("--grid-ms", type=float, default=4.0)
    ap.add_argument("--max-gap-ms", type=float, default=30.0)
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    if a.grid_ms < 0 or a.max_gap_ms <= 0:
        print("error: --grid-ms must be >= 0 and --max-gap-ms > 0", file=sys.stderr)
        return 2
    try:
        try:
            sdf = Path(a.model_sdf).read_text()
        except OSError as e:
            raise Fail(f"model file: {e}")
        R_off, t_off = frame_offset(sdf, a.frame)
        t, p, q = read_bag(a.bag, a.topic)
        if a.grid_ms > 0:
            t, p, q = resample(t, p, q, int(round(a.grid_ms * 1e6)), int(round(a.max_gap_ms * 1e6)))
        p, q = apply_offset(p, q, R_off, t_off)
        write_tum(a.out, t, p, q)
    except Fail as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print(f"{a.out}: {len(t)} poses, frame {a.frame}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

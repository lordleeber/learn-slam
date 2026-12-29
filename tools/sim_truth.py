#!/usr/bin/env python3
"""sim_truth.py — Gazebo truth of the x500_stereo model as a TUM trajectory.

The run scripts bridge the model's pose (gz PosePublisher, world frame ENU,
the model frame = base_link) to /model/<instance>/pose and record it in the
bag (step-4). SLAM reports a different frame, so this tool moves the truth
to the frame being evaluated (step-16):
  body : base_link
  imu  : stereo_link, where vio_imu sits: ORB-SLAM3's inertial modes report
         T_w_b of this IMU
  cam0 : the left camera's OPTICAL frame (x right, y down, z forward):
         ORB-SLAM3's stereo mode reports T_w_c of the (rectified) left
         camera; Gazebo's camera looks along its link's +x, so
         R_link_optical = [[0,0,1],[-1,0,0],[0,-1,0]]
The topic carries the MODEL frame, not base_link: x500_stereo includes x500
(merged), which includes x500_base (merged) with its own <pose> 0 0 .24, so
base_link is 0.24 m above the model frame (step-16 review: taking the model
pose for base_link put the cameras 0.24 m too low, a lever arm that SE(3)
alignment cannot remove). The offsets are read from the model files, not
copied here: base_link in the model frame by following the merged includes
(--models-path), stereo_link relative to base_link and left_camera_link
relative to stereo_link from sim/models/x500_stereo/model.sdf (a pose
relative to any other frame is refused), the left camera sensor's own
<pose> folded in.

Timing: the pose comes every 12 ms of simulated time (Gazebo's 4 ms steps,
a 100 Hz publisher), the images on the 4 ms grid but every 48/52 ms. The
nearest truth can be 6 ms away from an image, which at 4 m/s is 2.4 cm, so
by default the truth is interpolated onto the 4 ms grid (linear position,
slerp rotation, only between two poses at most --max-gap-ms apart):
every image stamp then has a truth pose at exactly its time.

Usage: sim_truth.py --bag DIR --out FILE.tum [--frame body|imu|cam0]
           [--model-sdf PATH] [--models-path DIR:DIR] [--topic T]
           [--grid-ms 4] [--max-gap-ms 30]
  --models-path: where included models are looked up (default the repo's
  sim/models and PX4's Tools/simulation/gz/models)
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


def pose6(text):
    v = [float(x) for x in (text or "").split()]
    if len(v) != 6:
        raise Fail(f"a pose needs 6 numbers, got {text!r}")
    return Rotation.from_euler("xyz", v[3:]).as_matrix(), np.array(v[:3])


def compose(a, b):
    return a[0] @ b[0], a[1] + a[0] @ b[1]


IDENTITY = (np.eye(3), np.zeros(3))


def link_pose(sdf_text, link, relative_to):
    """(R, t) of <link name=link> relative to the frame `relative_to`."""
    root = ET.fromstring(sdf_text)
    for el in root.iter("link"):
        if el.get("name") == link:
            pe = el.find("pose")
            if pe is None or not (pe.text or "").strip():
                if relative_to != "__model__":
                    raise Fail(f"link {link} has no pose relative to {relative_to}")
                return IDENTITY
            rel = pe.get("relative_to", "__model__")
            if rel != relative_to:
                raise Fail(f"link {link}: pose relative to '{rel}', expected '{relative_to}'")
            return pose6(pe.text)
    raise Fail(f"model file has no link '{link}'")


def sensor_pose(sdf_text, link, sensor):
    root = ET.fromstring(sdf_text)
    for el in root.iter("link"):
        if el.get("name") == link:
            for se in el.findall("sensor"):
                if se.get("name") == sensor:
                    pe = se.find("pose")
                    if pe is None or not (pe.text or "").strip():
                        return IDENTITY
                    if pe.get("relative_to") not in (None, link):
                        raise Fail(f"sensor {sensor}: pose relative to '{pe.get('relative_to')}'")
                    return pose6(pe.text)
    raise Fail(f"model file has no sensor '{sensor}' in link '{link}'")


def find_model(uri, search):
    name = uri.strip()
    if name.startswith("model://"):
        name = name[len("model://"):]
    for d in search:
        f = Path(d) / name / "model.sdf"
        if f.is_file():
            return f
    raise Fail(f"included model '{uri}' not found in {', '.join(map(str, search))}")


def base_link_in_model(model_sdf, search, depth=0):
    """(R, t) of base_link in the frame of the model in model_sdf, following
    merged includes: a merged model's frame sits at its <include><pose>, or
    at the included model's own <pose> when the include gives none."""
    if depth > 8:
        raise Fail("includes nested too deep")
    m = ET.parse(model_sdf).getroot().find("model")
    for el in m.findall("link"):
        if el.get("name") == "base_link":
            pe = el.find("pose")
            return IDENTITY if pe is None or not (pe.text or "").strip() else pose6(pe.text)
    for inc in m.findall("include"):
        if inc.get("merge") != "true":
            continue
        sub = find_model(inc.find("uri").text, search)
        sm = ET.parse(sub).getroot().find("model")
        ip, mp = inc.find("pose"), sm.find("pose")
        if ip is not None and (ip.text or "").strip():
            T = pose6(ip.text)
        elif mp is not None and (mp.text or "").strip():
            T = pose6(mp.text)
        else:
            T = IDENTITY
        try:
            return compose(T, base_link_in_model(sub, search, depth + 1))
        except Fail as e:
            if "no base_link" not in str(e):
                raise
    raise Fail(f"{model_sdf}: no base_link in it or its merged includes")


def frame_offset(sdf_text, frame, base=IDENTITY):
    """T_model_frame as (R, t); base = T_model_base_link."""
    if frame == "body":
        return base
    T = compose(base, link_pose(sdf_text, "stereo_link", "base_link"))
    if frame == "imu":
        return T
    T = compose(T, link_pose(sdf_text, "left_camera_link", "stereo_link"))
    T = compose(T, sensor_pose(sdf_text, "left_camera_link", "left"))
    return T[0] @ R_LINK_OPTICAL, T[1]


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
    ap.add_argument("--models-path", default=f"{REPO / 'sim/models'}:{REPO / 'third_party/src/px4/Tools/simulation/gz/models'}")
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
        base = base_link_in_model(a.model_sdf, [p for p in a.models_path.split(":") if p])
        R_off, t_off = frame_offset(sdf, a.frame, base=base)
        t, p, q = read_bag(a.bag, a.topic)
        if a.grid_ms > 0:
            t, p, q = resample(t, p, q, int(round(a.grid_ms * 1e6)), int(round(a.max_gap_ms * 1e6)))
        p, q = apply_offset(p, q, R_off, t_off)
        write_tum(a.out, t, p, q)
    except (Fail, ET.ParseError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    print(f"{a.out}: {len(t)} poses, frame {a.frame}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

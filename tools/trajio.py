"""Trajectory file reading/writing shared by the tools in this directory.

Formats:
- tum:      one pose per line, "t[s] tx ty tz qx qy qz qw" (quaternion w LAST).
- euroc:    EuRoC ASL ground truth, mav0/state_groundtruth_estimate0/data.csv:
            "t[ns], px, py, pz, qw, qx, qy, qz, ..." (quaternion w FIRST, 17 cols).
- orbslam3: what ORB-SLAM3 v1.0 System::SaveTrajectoryEuRoC writes (f_*.txt,
            kf_*.txt): "t[ns] tx ty tz qx qy qz qw", space separated, the
            stamp printed as a fixed-point number with 6 decimals (1e9*t
            through a double, so the last digits are rounded by up to
            ~128 ns; harmless next to the 0.01 s association window).
            Which pose it is depends on the ORB-SLAM3 mode: T_w_c0 (left
            camera) for mono, T_w_r1 (rectified left camera) for stereo,
            T_w_b (IMU body) for the inertial modes.
evo reads tum and euroc itself; orbslam3 is parsed here.

Timestamps: evo converts EuRoC nanoseconds to float seconds. A float64 of
~1.4e9 s keeps about 0.2 us resolution, far finer than the 0.01 s matching
window, so association is safe; but when we WRITE files we print the
original integer nanoseconds so no precision is lost on a round trip.
"""
from pathlib import Path

import numpy as np
from evo.core.trajectory import PoseTrajectory3D
from evo.tools import file_interface

FORMATS = ("tum", "euroc", "orbslam3")


class TrajectoryInputError(Exception):
    """A trajectory file is missing, unreadable or in the wrong format."""


def read(path, fmt):
    path = Path(path)
    if not path.is_file():
        raise TrajectoryInputError(f"{path}: no such file")
    try:
        if fmt == "tum":
            traj = file_interface.read_tum_trajectory_file(str(path))
        elif fmt == "euroc":
            traj = file_interface.read_euroc_csv_trajectory(str(path))
        elif fmt == "orbslam3":
            traj = _read_orbslam3(path)
        else:
            raise ValueError(f"unknown format {fmt!r}")
    except file_interface.FileInterfaceException as e:
        raise TrajectoryInputError(f"{path}: not a valid {fmt} trajectory: {e}") from e
    return traj, _stamp_strings(path, fmt, traj.num_poses)


def _read_orbslam3(path):
    stamps, xyz, quat = [], [], []
    with open(path) as f:
        for lineno, line in enumerate(f, 1):
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            tok = s.split(" ")
            if len(tok) != 8:
                raise TrajectoryInputError(
                    f"{path}:{lineno}: expected 8 space-separated columns "
                    f"(t[ns] tx ty tz qx qy qz qw), got {len(tok)}")
            try:
                v = [float(x) for x in tok]
            except ValueError:
                raise TrajectoryInputError(f"{path}:{lineno}: not a number in {s!r}")
            stamps.append(v[0] / 1e9)
            xyz.append(v[1:4])
            quat.append([v[7], v[4], v[5], v[6]])  # file: x y z w -> evo: w x y z
    if not stamps:
        raise TrajectoryInputError(f"{path}: no poses")
    return PoseTrajectory3D(positions_xyz=np.array(xyz),
                            orientations_quat_wxyz=np.array(quat),
                            timestamps=np.array(stamps))


def _stamp_strings(path, fmt, n):
    """The timestamps exactly as written in the file, as 'sec.nsec' strings.

    Read separately from evo so that a tool that rewrites a trajectory can
    copy the stamps verbatim instead of going through float seconds.
    """
    out = []
    with open(path) as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            tok = s.split("," if fmt == "euroc" else None)[0].strip()
            if fmt == "orbslam3":
                tok = tok.split(".")[0]  # integer nanoseconds; decimals are 0
            if fmt in ("euroc", "orbslam3"):
                try:
                    ns = int(tok)
                except ValueError:
                    raise TrajectoryInputError(
                        f"{path}: EuRoC timestamps must be integer nanoseconds, got {tok!r}")
                sec, nsec = divmod(ns, 1_000_000_000)
                out.append(f"{sec}.{nsec:09d}")
            else:
                out.append(tok)
    if len(out) != n:
        raise TrajectoryInputError(f"{path}: read {len(out)} stamps but {n} poses")
    return out


def write_tum(path, stamp_strings, xyz, quat_wxyz):
    """Write TUM; quat_wxyz is evo's (w, x, y, z) order, TUM wants w last."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as f:
        for t, p, q in zip(stamp_strings, xyz, quat_wxyz):
            f.write(f"{t} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                    f"{q[1]:.12f} {q[2]:.12f} {q[3]:.12f} {q[0]:.12f}\n")


def copy_traj(traj):
    return PoseTrajectory3D(
        positions_xyz=np.array(traj.positions_xyz),
        orientations_quat_wxyz=np.array(traj.orientations_quat_wxyz),
        timestamps=np.array(traj.timestamps),
    )

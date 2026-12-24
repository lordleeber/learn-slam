#!/usr/bin/env python3
"""Turn EuRoC's ground truth (IMU body pose) into a cam0 (left camera) one.

Why: ORB-SLAM3 saves T_w_c0, the LEFT CAMERA pose, in its non-inertial modes
(mono, stereo) and T_w_b, the IMU BODY pose, in its inertial modes
(src/System.cc, SaveTrajectoryEuRoC). EuRoC's ground truth is a body pose.
Comparing a camera trajectory with a body ground truth leaves the camera-IMU
lever arm (~7 cm on EuRoC) in the error, and no SE(3)/Sim(3) alignment can
remove it: it is fixed in the body and rotates with it. So the non-inertial
modes are evaluated against the output of this tool, the inertial ones
against data.csv directly. (ORB-SLAM3's paper does the same: its repo ships
separate "EuRoC_left_cam" and "EuRoC_imu" ground truth.)

Frames (all from the sequence's own sensor.yaml files, row-major T_BS):
  R    the reference frame of the ground truth (Vicon / Leica)
  Sgt  the ground-truth sensor, state_groundtruth_estimate0 (T_B_Sgt)
  B    EuRoC's body frame (the IMU)
  C0   cam0 (T_B_C0)
  T_R_C0(t) = T_R_Sgt(t) * inv(T_B_Sgt) * T_B_C0   (same timestamp t)

Output: TUM ("t[s] tx ty tz qx qy qz qw"), stamps copied verbatim.
Exit codes: 0 ok, 2 usage error, 3 input error.
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

import trajio


def read_T_BS(path):
    path = Path(path)
    if not path.is_file():
        raise trajio.TrajectoryInputError(f"{path}: sensor.yaml not found")
    try:
        doc = yaml.safe_load(path.read_text())
        T = np.array(doc["T_BS"]["data"], dtype=float).reshape(4, 4)
    except (yaml.YAMLError, KeyError, TypeError, ValueError) as e:
        raise trajio.TrajectoryInputError(f"{path}: no 4x4 T_BS.data: {e}") from e
    R = T[:3, :3]
    # EuRoC prints the matrices with ~12 digits, so allow a little slack.
    if (not np.allclose(R @ R.T, np.eye(3), atol=1e-6) or abs(np.linalg.det(R) - 1) > 1e-6
            or not np.allclose(T[3], [0, 0, 0, 1])):
        raise trajio.TrajectoryInputError(f"{path}: T_BS is not a rigid transform")
    return T


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--mav0", required=True, help="a sequence's mav0/ directory")
    ap.add_argument("--camera", default="cam0", help="camera sub-directory (default cam0)")
    ap.add_argument("--out", required=True, help="output TUM file")
    a = ap.parse_args(argv)
    mav0 = Path(a.mav0)
    gt_dir = mav0 / "state_groundtruth_estimate0"
    try:
        T_B_Sgt = read_T_BS(gt_dir / "sensor.yaml")
        T_B_C = read_T_BS(mav0 / a.camera / "sensor.yaml")
        traj, stamps = trajio.read(gt_dir / "data.csv", "euroc")
    except trajio.TrajectoryInputError as e:
        print(f"euroc_cam_gt: {e}", file=sys.stderr)
        return 3
    T_Sgt_C = np.linalg.inv(T_B_Sgt) @ T_B_C
    R_R_S = Rotation.from_quat(traj.orientations_quat_wxyz[:, [1, 2, 3, 0]])  # scipy: w last
    xyz = traj.positions_xyz + R_R_S.apply(T_Sgt_C[:3, 3])
    R_R_C = R_R_S * Rotation.from_matrix(T_Sgt_C[:3, :3])
    q = R_R_C.as_quat()  # x y z w
    trajio.write_tum(a.out, stamps, xyz, q[:, [3, 0, 1, 2]])
    print(f"euroc_cam_gt: wrote {len(stamps)} {a.camera} poses to {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

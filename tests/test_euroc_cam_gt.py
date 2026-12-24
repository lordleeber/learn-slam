"""Spec for tools/euroc_cam_gt.py (step-2).

ORB-SLAM3's non-inertial modes (mono, stereo) save T_w_c0, the pose of the
LEFT CAMERA cam0; the inertial modes save T_w_b, the IMU body pose
(src/System.cc, SaveTrajectoryEuRoC). EuRoC's ground truth is the pose of
its own sensor frame S_gt in the Vicon/Leica reference R; every sensor's
sensor.yaml gives T_BS, the sensor's pose in the body frame B (the IMU).
So the camera ground truth is

    T_R_C0 = T_R_Sgt * inv(T_B_Sgt) * T_B_C0.

Comparing a camera trajectory with the body ground truth would leave the
~7 cm camera-IMU lever arm in the error, which no SE(3) alignment can remove
(it rotates with the body). Output: TUM, stamps copied verbatim.
"""
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import helix, run_tool, write_euroc_gt


def write_sensor_yaml(path, T):
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = [", ".join(f"{v:.12f}" for v in T[i]) for i in range(4)]
    # EuRoC's layout: a 4x4 row-major matrix under T_BS.data.
    path.write_text(
        "# General sensor definitions.\nsensor_type: camera\n"
        "comment: VI-Sensor cam0 (MT9M034)\n\n"
        "# Sensor extrinsics wrt. the body-frame.\nT_BS:\n"
        "  cols: 4\n  rows: 4\n"
        f"  data: [{rows[0]},\n         {rows[1]},\n         {rows[2]},\n         {rows[3]}]\n"
    )


def make_mav0(root, T_B_C0, T_B_Sgt=np.eye(4), n=400):
    mav0 = root / "mav0"
    stamps, xyz, quat = helix(n=n)
    write_euroc_gt(mav0 / "state_groundtruth_estimate0" / "data.csv", stamps, xyz, quat)
    write_sensor_yaml(mav0 / "state_groundtruth_estimate0" / "sensor.yaml", T_B_Sgt)
    write_sensor_yaml(mav0 / "cam0" / "sensor.yaml", T_B_C0)
    return mav0, stamps, xyz, quat


def T_of(rotvec, t):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


def read_tum(path):
    rows = [l.split() for l in path.read_text().splitlines() if l.strip()]
    stamps = [r[0] for r in rows]
    a = np.array([[float(v) for v in r[1:]] for r in rows])
    return stamps, a[:, :3], a[:, 3:]  # xyz, (qx qy qz qw)


def convert(mav0, out, *extra):
    return run_tool("euroc_cam_gt.py", "--mav0", mav0, "--out", out, *extra)


def test_identity_extrinsics_reproduce_the_ground_truth(tmp_path):
    mav0, stamps, xyz, quat = make_mav0(tmp_path / "seq", np.eye(4))
    out = tmp_path / "cam0.tum"
    r = convert(mav0, out)
    assert r.returncode == 0, r.stderr
    s, p, q = read_tum(out)
    assert len(s) == len(stamps)
    sec, nsec = divmod(int(stamps[0]), 1_000_000_000)
    assert s[0] == f"{sec}.{nsec:09d}"
    np.testing.assert_allclose(p, xyz, atol=1e-8)


def test_camera_position_is_body_position_plus_rotated_lever_arm(tmp_path):
    lever = np.array([-0.0216, -0.0647, 0.0098])  # shape of EuRoC's cam0 T_BS
    T_B_C0 = T_of([0.0, 0.0, np.pi / 2], lever)
    mav0, stamps, xyz, quat = make_mav0(tmp_path / "seq", T_B_C0)
    out = tmp_path / "cam0.tum"
    assert convert(mav0, out).returncode == 0
    _, p, q = read_tum(out)
    R_w_b = Rotation.from_quat(quat[:, [1, 2, 3, 0]])  # scipy wants w last
    np.testing.assert_allclose(p, xyz + R_w_b.apply(lever), atol=1e-8)
    want = (R_w_b * Rotation.from_rotvec([0.0, 0.0, np.pi / 2])).as_quat()
    np.testing.assert_allclose(np.abs(np.sum(q * want, axis=1)), 1.0, atol=1e-8)


def test_ground_truth_sensor_frame_is_taken_out_first(tmp_path):
    # If the ground-truth sensor were not the body, T_R_B = T_R_Sgt inv(T_B_Sgt).
    T_B_Sgt = T_of([0.1, -0.2, 0.3], [0.01, 0.02, -0.03])
    T_B_C0 = T_of([0.0, 0.0, 0.5], [0.05, 0.0, 0.0])
    mav0, stamps, xyz, quat = make_mav0(tmp_path / "seq", T_B_C0, T_B_Sgt, n=20)
    out = tmp_path / "cam0.tum"
    assert convert(mav0, out).returncode == 0
    _, p, q = read_tum(out)
    for i in range(len(xyz)):
        T_R_S = np.eye(4)
        T_R_S[:3, :3] = Rotation.from_quat(quat[i, [1, 2, 3, 0]]).as_matrix()
        T_R_S[:3, 3] = xyz[i]
        want = T_R_S @ np.linalg.inv(T_B_Sgt) @ T_B_C0
        np.testing.assert_allclose(p[i], want[:3, 3], atol=1e-8)


def test_eval_of_camera_trajectory_against_cam_gt_is_zero(tmp_path):
    # The point of the tool: a perfect camera trajectory has ~0 ATE against
    # the converted ground truth, and about the lever arm against the body.
    lever = np.array([-0.0216, -0.0647, 0.0098])
    mav0, stamps, xyz, quat = make_mav0(tmp_path / "seq", T_of([0, 0, np.pi / 2], lever))
    cam = tmp_path / "cam0.tum"
    assert convert(mav0, cam).returncode == 0
    gt = mav0 / "state_groundtruth_estimate0" / "data.csv"

    def ate(ref, ref_format):
        r = run_tool("eval_traj.py", "--est", cam, "--est-format", "tum",
                     "--ref", ref, "--ref-format", ref_format, "--align", "se3")
        assert r.returncode == 0, r.stderr
        return json.loads(r.stdout)["ate"]["rmse"]

    assert ate(cam, "tum") < 1e-6
    assert ate(gt, "euroc") > 0.01


@pytest.mark.parametrize("missing", ["cam0", "state_groundtruth_estimate0"])
def test_missing_sensor_yaml_is_an_input_error(tmp_path, missing):
    mav0, *_ = make_mav0(tmp_path / "seq", np.eye(4), n=10)
    (mav0 / missing / "sensor.yaml").unlink()
    r = convert(mav0, tmp_path / "x.tum")
    assert r.returncode == 3
    assert "sensor.yaml" in r.stderr


def test_non_rigid_T_BS_is_rejected(tmp_path):
    T = np.eye(4)
    T[0, 0] = 2.0  # not a rotation
    mav0, *_ = make_mav0(tmp_path / "seq", T, n=10)
    r = convert(mav0, tmp_path / "x.tum")
    assert r.returncode == 3

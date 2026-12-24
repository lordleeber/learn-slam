"""Spec for the 'orbslam3' trajectory format in tools/trajio.py (step-2).

The format is what ORB-SLAM3 v1.0 writes with System::SaveTrajectoryEuRoC
(src/System.cc, the non-map overload): one pose per line,

    f << setprecision(6) << 1e9*t << " " << setprecision(9)
      << x << " " << y << " " << z << " " << qx << " " << qy << " " << qz << " " << qw

with `f << fixed`, so: timestamp in NANOSECONDS printed as a fixed-point
number with 6 decimals, then position, then the quaternion with w LAST,
separated by single spaces. The tests write files in exactly that shape
(taken from the ORB-SLAM3 source, not from our reader).
"""
import json

import numpy as np
import pytest

from conftest import helix, run_tool, write_euroc_gt


def write_orbslam3(path, stamps_ns, xyz, quat_wxyz):
    with open(path, "w") as f:
        for t, p, q in zip(stamps_ns, xyz, quat_wxyz):
            # 1e9*t goes through a double in ORB-SLAM3: print it the same way.
            ts = float(int(t))
            f.write(f"{ts:.6f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                    f"{q[1]:.9f} {q[2]:.9f} {q[3]:.9f} {q[0]:.9f}\n")
    return path


def test_orbslam3_is_a_known_format():
    import sys
    sys.path.insert(0, str(__import__("conftest").TOOLS))
    import trajio
    assert "orbslam3" in trajio.FORMATS


def test_reads_nanosecond_stamps_and_w_last_quaternion(tmp_path):
    import sys
    sys.path.insert(0, str(__import__("conftest").TOOLS))
    import trajio
    stamps, xyz, quat = helix(n=50)
    path = write_orbslam3(tmp_path / "f_traj.txt", stamps, xyz, quat)
    traj, stamp_strings = trajio.read(path, "orbslam3")
    assert traj.num_poses == 50
    np.testing.assert_allclose(traj.timestamps, stamps / 1e9, atol=1e-6)
    np.testing.assert_allclose(traj.positions_xyz, xyz, atol=1e-8)
    # evo keeps quaternions w first
    np.testing.assert_allclose(np.abs(np.sum(traj.orientations_quat_wxyz * quat, axis=1)),
                               1.0, atol=1e-8)
    sec, nsec = divmod(int(float(f"{float(int(stamps[0])):.6f}")), 1_000_000_000)
    assert stamp_strings[0] == f"{sec}.{nsec:09d}"


def test_eval_traj_accepts_orbslam3_estimate(tmp_path):
    stamps, xyz, quat = helix()
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = write_orbslam3(tmp_path / "f_traj.txt", stamps, xyz, quat)
    r = run_tool("eval_traj.py", "--est", est, "--est-format", "orbslam3",
                 "--ref", gt, "--ref-format", "euroc", "--align", "se3")
    assert r.returncode == 0, r.stderr
    out = json.loads(r.stdout)
    assert out["n_matched"] == len(stamps)
    assert out["ate"]["rmse"] < 1e-6


@pytest.mark.parametrize("bad", [
    "1403636580863555584.000000 1 2 3 0 0 0\n",          # 7 columns
    "1403636580863555584.000000,1,2,3,0,0,0,1\n",       # commas
    "abc 1 2 3 0 0 0 1\n",
])
def test_malformed_orbslam3_file_is_an_input_error(tmp_path, bad):
    stamps, xyz, quat = helix(n=10)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = tmp_path / "f_bad.txt"
    est.write_text(bad)
    r = run_tool("eval_traj.py", "--est", est, "--est-format", "orbslam3",
                 "--ref", gt, "--ref-format", "euroc", "--align", "se3")
    assert r.returncode == 3, (r.stdout, r.stderr)

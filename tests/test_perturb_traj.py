"""Spec: ROADMAP step-1 acceptance needs ground truth with per-axis Gaussian
noise (fixed seeds) and a whole-trajectory rotation + scale. These tests pin
what tools/perturb_traj.py must produce, independent of how it is written.
"""
import numpy as np

from conftest import helix, run_tool, write_euroc_gt


def read_tum(path):
    rows = [l.split() for l in open(path) if l.strip() and not l.startswith("#")]
    stamps = [r[0] for r in rows]
    vals = np.array([[float(x) for x in r[1:]] for r in rows])
    return stamps, vals[:, 0:3], vals[:, 3:7]  # xyz, (qx,qy,qz,qw)


def gt_stamps_as_tum_strings(stamps_ns):
    return [f"{t // 1_000_000_000}.{t % 1_000_000_000:09d}" for t in map(int, stamps_ns)]


def test_noise_keeps_stamps_and_orientation_and_has_requested_sigma(tmp_path):
    stamps, xyz, quat = helix()
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    out = tmp_path / "noisy.tum"
    r = run_tool("perturb_traj.py", "--ref", gt, "--ref-format", "euroc",
                 "--out", out, "--noise-sigma", "0.05", "--seed", "0")
    assert r.returncode == 0, r.stderr
    t_out, p_out, q_out = read_tum(out)
    # Timestamps must survive with full nanosecond precision, or association
    # against the original ground truth silently drops poses.
    assert t_out == gt_stamps_as_tum_strings(stamps)
    np.testing.assert_allclose(q_out, quat[:, [1, 2, 3, 0]], atol=1e-9)
    d = p_out - xyz
    assert np.all(np.abs(d.mean(axis=0)) < 0.005)
    np.testing.assert_allclose(d.std(axis=0), 0.05, rtol=0.06)


def test_same_seed_is_reproducible_and_different_seed_differs(tmp_path):
    stamps, xyz, quat = helix(n=300)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    outs = []
    for name, seed in [("a", "7"), ("b", "7"), ("c", "8")]:
        out = tmp_path / f"{name}.tum"
        r = run_tool("perturb_traj.py", "--ref", gt, "--ref-format", "euroc",
                     "--out", out, "--noise-sigma", "0.05", "--seed", seed)
        assert r.returncode == 0, r.stderr
        outs.append(out.read_text())
    assert outs[0] == outs[1]
    assert outs[0] != outs[2]


def test_noise_without_seed_is_refused(tmp_path):
    stamps, xyz, quat = helix(n=50)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    r = run_tool("perturb_traj.py", "--ref", gt, "--ref-format", "euroc",
                 "--out", tmp_path / "x.tum", "--noise-sigma", "0.05")
    assert r.returncode == 2
    assert "--seed" in r.stderr


def test_rotate_30_deg_about_z_and_scale_2(tmp_path):
    stamps, xyz, quat = helix(n=500)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    out = tmp_path / "sim.tum"
    r = run_tool("perturb_traj.py", "--ref", gt, "--ref-format", "euroc",
                 "--out", out, "--rotate-deg", "30", "--scale", "2")
    assert r.returncode == 0, r.stderr
    _, p_out, q_out = read_tum(out)
    a = np.deg2rad(30)
    rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    np.testing.assert_allclose(p_out, 2.0 * xyz @ rz.T, atol=1e-6)
    # Orientation is rotated too: yaw grows by 30 deg (helix yaw is about z).
    yaw_in = 2 * np.arctan2(quat[:, 3], quat[:, 0])
    yaw_out = 2 * np.arctan2(q_out[:, 2], q_out[:, 3])
    dyaw = np.angle(np.exp(1j * (yaw_out - yaw_in)))
    np.testing.assert_allclose(dyaw, a, atol=1e-6)

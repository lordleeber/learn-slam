"""Spec for tools/reloc_eval.py (ROADMAP step-14: relocalisation against the ground truth).

A map built from sequence A lives in A's VO world; its trajectory and A's
ground truth give the SE(3) that takes that world to the ground truth's
(Umeyama, no scale). Relocalised poses of sequence B (in the map's world)
are moved with it and compared with B's ground truth, which must share A's
frame (EuRoC's machine hall sequences do). A relocalisation is good when its
position error is below --max-err-m.
"""
import json
import math
import sys

import numpy as np

from conftest import TOOLS, run


def quat_z(deg):
    a = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(a), math.cos(a))


def write(p, rows):
    p.write_text("".join(f"{t:.9f} {x:.9f} {y:.9f} {z:.9f} {q[0]:.12f} {q[1]:.12f} {q[2]:.12f} {q[3]:.12f}\n"
                         for t, (x, y, z), q in rows))


def setup(tmp_path, reloc_rows):
    # the map's world = the ground truth's turned 90 deg about z and moved by (1, 2, 0)
    th = math.radians(90)
    Rz = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    gt_a, est_a = [], []
    for k in range(50):
        t = 10 + 0.1 * k
        p = np.array([0.2 * k, math.sin(0.3 * k), 0.05 * k])
        gt_a.append((t, tuple(p), quat_z(3 * k)))
        q = Rz.T @ (p - np.array([1.0, 2.0, 0.0]))
        est_a.append((t, tuple(q), quat_z(3 * k - 90)))
    write(tmp_path / "gt_a.tum", gt_a)
    write(tmp_path / "traj_a.tum", est_a)
    gt_b = [(100 + 0.1 * k, (1.0, 0.5 * k * 0.1, 0.0), quat_z(0)) for k in range(30)]
    write(tmp_path / "gt_b.tum", gt_b)
    rows = []
    for t, err in reloc_rows:  # a relocalisation of B at time t, err metres off in x
        k = round((t - 100) / 0.1)
        p = np.array(gt_b[k][1]) + np.array([err, 0, 0])
        rows.append((t, tuple(Rz.T @ (p - np.array([1.0, 2.0, 0.0]))), quat_z(-90)))
    write(tmp_path / "reloc.tum", rows)


def tool(tmp_path, *extra):
    return run([sys.executable, TOOLS / "reloc_eval.py", "--reloc", tmp_path / "reloc.tum", "--map-traj",
                tmp_path / "traj_a.tum", "--map-gt", tmp_path / "gt_a.tum", "--gt", tmp_path / "gt_b.tum",
                "--out", tmp_path / "e.json", *map(str, extra)])


def test_errors_after_the_map_alignment(tmp_path):
    setup(tmp_path, [(100.5, 0.02), (101.0, 0.5), (102.0, 0.1)])
    p = tool(tmp_path, "--max-err-m", "0.3")
    assert p.returncode == 0, p.stderr
    r = json.loads((tmp_path / "e.json").read_text())
    assert r["relocalised"] == 3 and r["good"] == 2
    assert [round(x["pos_err_m"], 6) for x in r["per_frame"]] == [0.02, 0.5, 0.1]
    assert all(x["rot_err_deg"] < 1e-6 for x in r["per_frame"])
    assert r["first_good_t"] == 100.5 and abs(r["first_good_after_s"] - 0.5) < 1e-9
    assert r["map_alignment_rmse_m"] < 1e-9
    assert abs(r["pos_err_m"]["median"] - 0.1) < 1e-9


def test_none_good(tmp_path):
    setup(tmp_path, [(101.0, 0.5)])
    assert tool(tmp_path, "--max-err-m", "0.3").returncode == 0
    r = json.loads((tmp_path / "e.json").read_text())
    assert r["good"] == 0 and r["first_good_t"] is None


def test_no_relocalisation_at_all(tmp_path):
    setup(tmp_path, [])
    assert tool(tmp_path).returncode == 0
    r = json.loads((tmp_path / "e.json").read_text())
    assert r["relocalised"] == 0 and r["pos_err_m"] is None


def test_missing_file_exits_3_usage_2(tmp_path):
    setup(tmp_path, [(100.5, 0.0)])
    (tmp_path / "gt_b.tum").unlink()
    assert tool(tmp_path).returncode == 3
    assert run([sys.executable, TOOLS / "reloc_eval.py", "--reloc", "x"]).returncode == 2

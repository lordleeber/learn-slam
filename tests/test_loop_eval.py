"""Spec for tools/loop_eval.py (ROADMAP step-14: loop precision and recall).

A loop (query keyframe, match keyframe, measured pose of the query camera in
the match camera) is correct when the measured relative pose agrees with
the ground truth's within --max-trans-err / --max-rot-err. A query keyframe
has an opportunity when some keyframe at least --min-gap-s older is within
--near-m of it with optical axes within --near-deg. precision = correct
loops / loops; recall = query keyframes with an opportunity and a correct
loop / query keyframes with an opportunity.
"""
import json
import math
import sys

import numpy as np

from conftest import TOOLS, run


def quat_z(deg):  # (x, y, z, w) of a yaw
    a = math.radians(deg) / 2
    return (0.0, 0.0, math.sin(a), math.cos(a))


def write_tum(p, rows):
    p.write_text("".join(f"{t:.9f} {x:.9f} {y:.9f} {z:.9f} {q[0]:.12f} {q[1]:.12f} {q[2]:.12f} {q[3]:.12f}\n"
                         for t, (x, y, z), q in rows))


def gt_square(tmp_path):
    # 0..60 s, one pose per 0.5 s: out along x for 30 s at 0.2 m/s, back along x 0.1 m to the side
    rows = []
    for k in range(121):
        t = 100 + 0.5 * k
        x = 0.1 * k if k <= 60 else 0.1 * (120 - k)
        y = 0.0 if k <= 60 else 0.1
        rows.append((t, (x, y, 0.0), quat_z(0)))
    write_tum(tmp_path / "gt.tum", rows)
    kf = [r for i, r in enumerate(rows) if i % 4 == 0]  # a keyframe every 2 s
    write_tum(tmp_path / "kf.tum", kf)
    return rows


def write_loops(p, loops):
    lines = ["query,match,t_query,t_match,score,matches,inliers,tx,ty,tz,qx,qy,qz,qw"]
    for q, m, tq, tm, (x, y, z), qq in loops:
        lines.append(f"{q},{m},{tq:.9f},{tm:.9f},0.03,100,80,{x},{y},{z},{qq[0]},{qq[1]},{qq[2]},{qq[3]}")
    p.write_text("\n".join(lines) + "\n")


def tool(tmp_path, *extra):
    return run([sys.executable, TOOLS / "loop_eval.py", "--loops", tmp_path / "loops.csv", "--keyframes",
                tmp_path / "kf.tum", "--gt", tmp_path / "gt.tum", "--min-gap-s", "20", "--out",
                tmp_path / "eval.json", *map(str, extra)])


def test_correct_and_wrong_loops_give_precision_and_recall(tmp_path):
    gt_square(tmp_path)
    # keyframe 25 (t 150, x 2.0, y 0.1) sees keyframe 5 (t 110, x 2.0): true relative pose (0, 0.1, 0)
    # keyframe 28 (t 156, x 0.8, y 0.1) sees keyframe 2 (t 104, x 0.8): measured 0.5 m off -> wrong
    write_loops(tmp_path / "loops.csv", [(25, 5, 150, 110, (0.0, 0.1, 0.0), quat_z(0)),
                                         (28, 2, 156, 104, (0.0, 0.6, 0.0), quat_z(0))])
    p = tool(tmp_path)
    assert p.returncode == 0, p.stderr
    r = json.loads((tmp_path / "eval.json").read_text())
    assert r["loops"] == 2 and r["correct"] == 1 and r["precision"] == 0.5
    [a, b] = r["per_loop"]
    assert a["correct"] and a["trans_err_m"] < 1e-6 and a["rot_err_deg"] < 1e-6 and abs(a["gt_distance_m"] - 0.1) < 1e-6
    assert not b["correct"] and abs(b["trans_err_m"] - 0.5) < 1e-6
    # opportunities, worked out by hand: a keyframe on the way back at x = 12 - 0.4 k has a twin on
    # the way out (x = 0.4 j) within 1 m and >= 20 s (10 keyframes) older from k = 19 on: 19..30
    assert r["opportunities"] == 12
    assert r["recalled"] == 1 and abs(r["recall"] - 1 / 12) < 1e-12


def test_heading_and_tilt_are_judged_apart(tmp_path):
    # the machine hall's ground-truth orientation is an estimate (the laser tracker
    # measures position): its heading (about the vertical) drifts, its tilt does not,
    # so the two parts of the rotation error get their own limits
    gt_square(tmp_path)
    write_loops(tmp_path / "loops.csv", [(25, 5, 150, 110, (0.0, 0.1, 0.0), quat_z(4))])
    assert tool(tmp_path, "--max-yaw-err", "3").returncode == 0
    r = json.loads((tmp_path / "eval.json").read_text())
    [l] = r["per_loop"]
    assert r["correct"] == 0 and abs(l["yaw_err_deg"] - 4) < 1e-6 and l["tilt_err_deg"] < 1e-6
    assert abs(l["rot_err_deg"] - 4) < 1e-6
    assert tool(tmp_path, "--max-yaw-err", "5").returncode == 0
    assert json.loads((tmp_path / "eval.json").read_text())["correct"] == 1
    a = math.radians(2) / 2  # 2 deg about x: tilt
    write_loops(tmp_path / "loops.csv", [(25, 5, 150, 110, (0.0, 0.1, 0.0), (math.sin(a), 0.0, 0.0, math.cos(a)))])
    assert tool(tmp_path, "--max-yaw-err", "5", "--max-tilt-err", "1").returncode == 0
    r = json.loads((tmp_path / "eval.json").read_text())
    [l] = r["per_loop"]
    assert r["correct"] == 0 and abs(l["tilt_err_deg"] - 2) < 1e-6 and l["yaw_err_deg"] < 1e-6
    assert r["thresholds"]["max_yaw_err_deg"] == 5 and r["thresholds"]["max_tilt_err_deg"] == 1


def test_no_loops_gives_no_precision(tmp_path):
    gt_square(tmp_path)
    write_loops(tmp_path / "loops.csv", [])
    assert tool(tmp_path).returncode == 0
    r = json.loads((tmp_path / "eval.json").read_text())
    assert r["loops"] == 0 and r["precision"] is None and r["recall"] == 0


def test_times_outside_the_ground_truth_are_left_out_and_counted(tmp_path):
    # EuRoC's ground truth starts about a second after the first image: the first
    # keyframes, and any loop that uses them, cannot be checked
    gt_square(tmp_path)
    kf = (tmp_path / "kf.tum").read_text()
    (tmp_path / "kf.tum").write_text("98.000000000 0 0 0 0 0 0 1\n" + kf)
    write_loops(tmp_path / "loops.csv", [(25, 5, 150, 110, (0.0, 0.1, 0.0), quat_z(0)),
                                         (26, 0, 152, 98, (0.0, 0.1, 0.0), quat_z(0))])
    p = tool(tmp_path)
    assert p.returncode == 0, p.stderr
    r = json.loads((tmp_path / "eval.json").read_text())
    assert r["keyframes_without_gt"] == 1 and r["keyframes"] == 32
    assert r["loops"] == 2 and r["unverifiable"] == 1 and r["correct"] == 1 and r["precision"] == 1.0
    assert r["per_loop"][1]["correct"] is None


def test_a_bad_row_exits_1(tmp_path):
    gt_square(tmp_path)
    (tmp_path / "loops.csv").write_text("query,match,t_query\n1,0,x\n")
    assert tool(tmp_path).returncode == 1


def test_a_bad_id_or_inlier_count_exits_1_without_a_traceback(tmp_path):
    # review: query, match and inliers were parsed outside the bad-row check
    gt_square(tmp_path)
    for bad in ("query", "inliers"):
        write_loops(tmp_path / "loops.csv", [(30, 0, 160.0, 100.0, (-0.1, 0.0, 0.0), quat_z(0))])
        rows = (tmp_path / "loops.csv").read_text().splitlines()
        head = rows[0].split(",")
        vals = rows[1].split(",")
        vals[head.index(bad)] = ""
        (tmp_path / "loops.csv").write_text(rows[0] + "\n" + ",".join(vals) + "\n")
        p = tool(tmp_path)
        assert p.returncode == 1 and "bad row" in p.stderr and "Traceback" not in p.stderr, (bad, p.stderr)


def test_missing_file_exits_3_and_usage_exits_2(tmp_path):
    gt_square(tmp_path)
    assert tool(tmp_path).returncode == 3  # no loops.csv
    assert run([sys.executable, TOOLS / "loop_eval.py", "--loops", "x"]).returncode == 2

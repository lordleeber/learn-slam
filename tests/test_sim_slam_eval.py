"""Spec for tools/eval_sim_slam.py and tools/summarize_sim_slam.py (step-16).

eval_sim_slam.py evaluates ONE run of ORB-SLAM3 on Gazebo data, from what
the run left behind, with the same three views as step-3:
  online      = the poses the independent recorder RECEIVED (odom.csv),
  online_last = the received poses from the last world-frame change on
                (node_stats map_changes, and jumps),
  final       = ORB-SLAM3's own f_traj.txt;
each against the Gazebo truth in the frame the mode reports (stereo: cam0,
stereo_inertial: imu; sim_truth.py), SE(3) alignment, poses matched at
EXACTLY the same stamp (the truth is on the 4 ms grid; 1 ms window).
The subscriber side (count, coverage, latency in wall and simulated time)
comes from tools/odom_stats.py.
summarize_sim_slam.py: median, min and max over the runs of every
(source, mode), and the subscriber's coverage and latency distribution.
"""
import json

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import run_tool

HDR = "stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id"


def make_run(d, n=200, noise=0.0, seed=0, with_final=True, sim_clock=False, map_change_at=None):
    """A square-ish truth on the 4 ms grid, images every 48/52 ms, the
    estimate = truth in another world frame (+ noise)."""
    rng = np.random.default_rng(seed)
    d.mkdir(parents=True, exist_ok=True)
    t_grid = np.arange(0, 60_000_000_000, 4_000_000, dtype=np.int64) + 10_000_000_000
    s = (t_grid - t_grid[0]) / 1e9
    p = np.stack([5 * np.sin(s / 5), 5 * (1 - np.cos(s / 5)), 2 + 0.1 * s], 1)
    q = Rotation.from_euler("z", (s / 5)[:, None]).as_quat()
    with open(d / "truth.tum", "w") as f:
        for k in range(len(t_grid)):
            f.write(f"{t_grid[k] // 10**9}.{t_grid[k] % 10**9:09d} " + " ".join(map(lambda v: repr(float(v)), (*p[k], *q[k]))) + "\n")
    # images: alternate 48 / 52 ms
    img = [t_grid[0] + 400_000_000]
    for i in range(n - 1):
        img.append(img[-1] + (48_000_000 if i % 2 else 52_000_000))
    img = np.array(img)
    idx = np.searchsorted(t_grid, img)
    W = Rotation.from_euler("xyz", [0.1, -0.2, 1.0])
    off = np.array([3.0, -1.0, 0.5])
    pe = W.apply(p[idx]) + off + rng.normal(0, noise, (n, 3))
    qe = (W * Rotation.from_quat(q[idx])).as_quat()
    with open(d / "images.csv", "w") as f:
        f.write("stamp_ns,recv_ns\n")
        for i, st in enumerate(img):
            f.write(f"{st},{10**18 + i * 50_000_000}\n")
    with open(d / "odom.csv", "w") as f:
        f.write(HDR + (",recv_sim_ns" if sim_clock else "") + "\n")
        for i in range(5, n):   # the first 5 frames: no pose (not initialised)
            extra = f",{img[i] + 30_000_000}" if sim_clock else ""
            f.write(f"{img[i]},{10**18 + i * 50_000_000 + 20_000_000},"
                    + ",".join(map(lambda v: repr(float(v)), (*pe[i], *qe[i]))) + f",orbslam3_world,imu0{extra}\n")
    if with_final:
        with open(d / "f_traj.txt", "w") as f:
            for i in range(5, n):
                f.write(f"{img[i]:.6f} " + " ".join(map(lambda v: repr(float(v)), (*pe[i], *qe[i]))) + "\n")
    changes = [] if map_change_at is None else [{"frame": map_change_at, "stamp_ns": int(img[map_change_at])}]
    (d / "node_stats.json").write_text(json.dumps({"mode": "stereo_inertial", "frames_processed": n,
                                                   "states": {"1": 5, "2": n - 5}, "map_changes": changes,
                                                   "track_ms": {"median": 20.0, "p95": 30.0, "max": 40.0}}))
    return n


def ev(d, n, *extra):
    return run_tool("eval_sim_slam.py", "--run", d, "--truth", d / "truth.tum", "--frames", n, *extra)


def test_perfect_estimate_in_another_world_frame_has_zero_error(tmp_path):
    d = tmp_path / "r"
    n = make_run(d)
    r = ev(d, n)
    assert r.returncode == 0, r.stderr
    e = json.loads((d / "eval.json").read_text())
    for view in ("online", "final"):
        assert e[view]["ate_rmse_m"] < 1e-6, view
        assert e[view]["n_matched"] == n - 5      # every pose matched its stamp exactly
        assert e[view]["align"] == "se3"
    assert e["subscriber"]["received"] == n - 5
    assert e["subscriber"]["coverage"] == pytest.approx((n - 5) / n)
    assert e["subscriber"]["latency_ms"]["median"] == pytest.approx(20.0)
    assert e["node"]["states"] == {"1": 5, "2": n - 5}


def test_noise_shows_up_and_the_sim_latency_is_passed_on(tmp_path):
    d = tmp_path / "r"
    n = make_run(d, noise=0.05, sim_clock=True)
    assert ev(d, n).returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert 0.06 < e["final"]["ate_rmse_m"] < 0.11          # sqrt(3) * 0.05
    assert e["subscriber"]["latency_sim_ms"]["median"] == pytest.approx(30.0)


def test_last_segment_starts_at_the_last_map_change(tmp_path):
    d = tmp_path / "r"
    n = make_run(d, map_change_at=120)
    assert ev(d, n).returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert e["online_last"]["n_matched"] == n - 120


def test_missing_final_or_no_odometry_is_reported_not_fatal(tmp_path):
    d = tmp_path / "r"
    n = make_run(d, with_final=False)
    assert ev(d, n).returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert e["final"] is None and e["online"]["ate_rmse_m"] < 1e-6
    (d / "odom.csv").write_text(HDR + "\n")
    assert ev(d, n).returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert e["online"] is None and e["subscriber"]["received"] == 0


def test_eval_usage_and_input_errors(tmp_path):
    assert run_tool("eval_sim_slam.py").returncode == 2
    assert run_tool("eval_sim_slam.py", "--run", tmp_path, "--truth", tmp_path / "no.tum", "--frames", 1).returncode == 1


def batch(tmp_path, runs):
    b = tmp_path / "batch"
    for src, mode, i, status, ate, ate_online, cov, lat, lat_sim in runs:
        d = b / src / mode / f"run{i}"
        d.mkdir(parents=True)
        ev_ = {"final": None if ate is None else {"ate_rmse_m": ate, "ate_max_m": ate * 2, "rpe_rmse_m": 0.01, "n_matched": 100, "align": "se3"},
               "online": None if ate_online is None else {"ate_rmse_m": ate_online, "ate_max_m": 1, "rpe_rmse_m": 0.01, "n_matched": 90, "align": "se3"},
               "online_last": None,
               "subscriber": {"received": int(cov * 100), "frames": 100, "coverage": cov,
                              "latency_ms": {"min": lat, "median": lat, "p95": lat + 5, "max": lat + 10},
                              "latency_sim_ms": None if lat_sim is None else {"min": lat_sim, "median": lat_sim, "p95": lat_sim, "max": lat_sim},
                              "jumps": {"count": 0}},
               "node": {"states": {"2": 100}, "track_ms": {"median": 20.0, "p95": 30.0, "max": 40.0}, "map_changes": []}}
        (d / "run.json").write_text(json.dumps({"source": src, "mode": mode, "run": i, "status": status, "eval": ev_}))
    (b / "meta.json").write_text(json.dumps({"kind": "replay"}))
    return b


def test_summary_medians_ranges_and_statuses(tmp_path):
    b = batch(tmp_path, [
        ("bag1", "stereo", 1, "ok", 0.10, 0.12, 1.0, 30, None),
        ("bag1", "stereo", 2, "ok", 0.30, 0.31, 0.98, 50, None),
        ("bag2", "stereo", 1, "ok", 0.20, 0.22, 0.99, 40, None),
        ("bag2", "stereo", 2, "node_failed", None, None, 0.0, 0, None),
        ("bag1", "stereo_inertial", 1, "ok", 0.15, 0.5, 0.88, 35, 20),
    ])
    r = run_tool("summarize_sim_slam.py", "--batch", b)
    assert r.returncode == 0, r.stderr
    s = json.loads((b / "summary.json").read_text())
    st = s["modes"]["stereo"]
    assert st["runs"] == 4 and st["ok"] == 3 and st["statuses"] == {"node_failed": 1, "ok": 3}
    assert st["final_ate_m"] == {"median": 0.20, "min": 0.10, "max": 0.30, "n": 3}
    assert st["online_ate_m"]["median"] == pytest.approx(0.22)
    assert st["coverage"]["min"] == pytest.approx(0.98)
    assert st["latency_ms_median"]["median"] == pytest.approx(40)
    assert st["latency_ms_p95"]["max"] == pytest.approx(55)
    assert s["modes"]["stereo_inertial"]["latency_sim_ms_median"]["median"] == pytest.approx(20)
    # and per source
    assert s["sources"]["bag1"]["stereo"]["final_ate_m"]["median"] == pytest.approx(0.2)
    md = (b / "summary.md").read_text()
    assert "SE(3)" in md and "stereo_inertial" in md and "0.200" in md


def test_summary_refuses_an_empty_batch(tmp_path):
    (tmp_path / "e").mkdir()
    assert run_tool("summarize_sim_slam.py", "--batch", tmp_path / "e").returncode == 1
    assert run_tool("summarize_sim_slam.py").returncode == 2


def test_summary_of_a_live_batch_reads_the_runs_under_slam(tmp_path):
    # run_sitl_gps_square.sh --slam keeps each run's SLAM part in run<i>/slam/
    b = tmp_path / "live"
    for i, ate in ((1, 0.1), (2, 0.2), (3, 0.4)):
        d = b / f"run{i}" / "slam"
        d.mkdir(parents=True)
        (d / "run.json").write_text(json.dumps({"source": "live", "mode": "stereo_inertial", "run": i, "status": "ok",
                                                "eval": {"final": {"ate_rmse_m": ate}, "subscriber": {"coverage": 0.9}}}))
    r = run_tool("summarize_sim_slam.py", "--batch", b, "--glob", "run*/slam/run.json", "--kind", "live")
    assert r.returncode == 0, r.stderr
    s = json.loads((b / "summary.json").read_text())
    assert s["meta"]["kind"] == "live"
    assert s["modes"]["stereo_inertial"]["final_ate_m"]["median"] == pytest.approx(0.2)
    assert "(live)" in (b / "summary.md").read_text()


def test_fast_flight_is_not_a_jump(tmp_path):
    # step-16: the square is flown at up to 10 m/s, 0.53 m between frames;
    # odom_stats' EuRoC default (a step > 0.5 m is a world-frame switch)
    # cut the stream at every fast frame and left only the landing as the
    # "last segment". Here the threshold is 1.0 m (about twice the
    # fastest true step), so true motion of 0.6 m per frame is no jump.
    d = tmp_path / "r"
    n = make_run(d)
    rows = (d / "odom.csv").read_text().splitlines()
    out = [rows[0]]
    for k, line in enumerate(rows[1:]):
        v = line.split(",")
        v[2] = repr(float(v[2]) + 0.6 * k)   # 0.6 m per frame along x (estimate frame)
        out.append(",".join(v))
    (d / "odom.csv").write_text("\n".join(out) + "\n")
    assert ev(d, n).returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert e["subscriber"]["jumps"]["count"] == 0
    assert e["subscriber"]["jumps"]["threshold_m"] == 1.0
    assert e["online_last"]["n_matched"] == n - 5


def test_update_run_json_puts_the_new_evaluation_into_it(tmp_path):
    d = tmp_path / "r"
    n = make_run(d)
    (d / "run.json").write_text(json.dumps({"status": "ok", "mode": "stereo", "eval": {"old": True}}))
    assert ev(d, n, "--update-run-json").returncode == 0
    rj = json.loads((d / "run.json").read_text())
    assert "old" not in rj["eval"] and rj["eval"]["final"]["ate_rmse_m"] < 1e-6 and rj["status"] == "ok"


def test_frames_auto_counts_what_the_subscribers_saw(tmp_path):
    # live runs: the bag recorder starts after the simulator, so the bag's
    # camera_info undercounts the frames; the node and the recorder start
    # first. --frames auto = max(images the recorder saw, images the node got).
    d = tmp_path / "r"
    n = make_run(d)
    st = json.loads((d / "node_stats.json").read_text())
    st["rx_cam0"] = n + 3
    (d / "node_stats.json").write_text(json.dumps(st))
    assert ev(d, "auto").returncode == 0
    e = json.loads((d / "eval.json").read_text())
    assert e["subscriber"]["frames"] == n + 3
    st["rx_cam0"] = n - 7
    (d / "node_stats.json").write_text(json.dumps(st))
    assert ev(d, "auto").returncode == 0
    assert json.loads((d / "eval.json").read_text())["subscriber"]["frames"] == n


def test_summary_has_the_transport_and_image_receive_ratios(tmp_path):
    b = tmp_path / "b"
    d = b / "live" / "stereo" / "run1"
    d.mkdir(parents=True)
    (d / "run.json").write_text(json.dumps({"source": "live", "mode": "stereo", "run": 1, "status": "ok", "eval": {
        "subscriber": {"frames": 100, "received": 90, "coverage": 0.9},
        "node": {"rx_cam0": 99}, "transport": {"odom_published": 90, "odom_received": 90, "ratio": 1.0}}}))
    assert run_tool("summarize_sim_slam.py", "--batch", b).returncode == 0
    m = json.loads((b / "summary.json").read_text())["modes"]["stereo"]
    assert m["odom_received_over_published"]["min"] == 1.0
    assert m["images_received_by_node"]["min"] == pytest.approx(0.99)


def test_frames_auto_skips_a_cut_off_last_image_row(tmp_path):
    # review: a recorder killed mid-write leaves a short last line; it is no frame
    d = tmp_path / "r"
    n = make_run(d)
    with open(d / "images.csv", "a") as f:
        f.write("123456")
    assert ev(d, "auto").returncode == 0
    assert json.loads((d / "eval.json").read_text())["subscriber"]["frames"] == n

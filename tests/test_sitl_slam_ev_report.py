"""Spec for tools/sitl_slam_ev_report.py (ROADMAP step-17 acceptance):
"estimator_status_flags.cs_ev_pos 為真，ulog 的外部視覺 innovation 統計記入
基線" and "GPS 與外部視覺並存時，GPS、SLAM、Gazebo 真值三方對照記入基線（G12）".

Everything comes from PX4's ULog (PX4's clock = Gazebo's in lockstep):
- the flight window: lift-off (truth 0.5 m up after OFFBOARD) to AUTO_LAND,
  as tools/sitl_gps_report.py;
- the truth: vehicle_local_position_groundtruth is GZBridge's MODEL frame
  (step-16: base_link is 0.24 m above it, PX4's x500_base <pose>), so it is
  moved to base_link with vehicle_attitude_groundtruth and the offset read
  from the model files (tools/sim_truth.py) — the frame the EKF, the GPS
  antenna (x500_base's navsat on base_link) and tools/slam_to_px4.py use;
- flags: share of the window each estimator_status_flags flag was true, and
  of the part of it after the first vision sample;
- innovations: estimator_aid_src_ev_pos / _ev_hgt in the window: |innovation|,
  test ratio, fused and rejected shares;
- vision input: vehicle_visual_odometry: rate, latency (timestamp -
  timestamp_sample, both PX4's), reset_counter steps;
- three ways against the base_link truth, horizontally: the GPS fix
  (vehicle_gps_position, NED around the world origin), the SLAM (the vision
  samples, SE(3)-aligned to the truth per reset segment, since each reset
  is a new world) and the EKF's estimate (vehicle_local_position, truth
  moved into the EKF's frame as tools/gps_truth_error.py); the SLAM's time
  lag against the truth (should be 0: G8);
- at each reset in the window: how far the EKF's error moved across it.
"""
import importlib.util
import json
import math

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import REPO, run

TOOL = REPO / "tools" / "sitl_slam_ev_report.py"


@pytest.fixture(scope="module")
def rp():
    spec = importlib.util.spec_from_file_location("rp", TOOL)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def wxyz(R):
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    return np.array([w, x, y, z])


def test_model_truth_moves_to_base_link(rp):
    # level: 0.24 m up (NED: -0.24 in z); rolled 90 deg right: base_link is
    # then 0.24 m to the left of the model frame... in NED, body z = east
    q_level = np.array([[1.0, 0, 0, 0]])
    p = rp.base_link_truth(np.zeros((1, 3)), q_level, np.array([0, 0, -0.24]))
    assert np.allclose(p, [[0, 0, -0.24]])
    q_roll = wxyz(Rotation.from_euler("x", 90, degrees=True).as_matrix())[None]
    p = rp.base_link_truth(np.zeros((1, 3)), q_roll, np.array([0, 0, -0.24]))
    assert np.allclose(p, [[0, 0.24, 0]], atol=1e-9)


@pytest.mark.skipif(not (REPO / "third_party/src/px4/Tools/simulation/gz/models/x500_base/model.sdf").is_file(),
                    reason="PX4 not fetched")
def test_lever_from_the_model_files(rp):
    assert np.allclose(rp.base_link_in_model_frd(), [0, 0, -0.24])


def test_share_true_from_and_after(rp):
    t = np.array([0.0, 2.0, 5.0, 8.0])
    v = np.array([0, 1, 0, 1])
    assert rp.share_true(t, v, 0.0, 10.0) == pytest.approx((3 + 2) / 10)
    assert rp.share_true(t, v, 4.0, 10.0) == pytest.approx((1 + 2) / 6)
    with pytest.raises(ValueError):
        rp.share_true(t, v, -1.0, 10.0)


def make_flight(n=400, dt=0.05, seed=0):
    rng = np.random.default_rng(seed)
    t = 10 + np.arange(n) * dt
    p = np.c_[10 * np.sin(t / 3), 8 * np.cos(t / 4), -5 - np.sin(t)] + rng.normal(0, 0.001, (n, 3))
    return t, p


def test_segmentwise_alignment_removes_each_world(rp):
    t, p = make_flight()
    rc = np.zeros(len(t), int)
    rc[150:] = 1
    rc[300:] = 2
    ev = p.copy()
    for k, (yaw, off) in enumerate(((0.3, [5, 1, 0]), (-1.2, [0, -3, 0.5]), (2.0, [1, 1, 1]))):
        R = Rotation.from_euler("z", yaw).as_matrix()
        s = rc == k
        ev[s] = (p[s] - off) @ R      # each segment its own world
    r = rp.slam_error(t, ev, rc, t, p, min_samples=20)
    assert r["segments"] == 3 and r["horizontal"]["max"] < 0.01
    # aligned as one world instead, it would be metres off
    one = rp.slam_error(t, ev, np.zeros(len(t), int), t, p, min_samples=20)
    assert one["horizontal"]["median"] > 1


def test_lag_scan_finds_an_injected_lag(rp):
    t, p = make_flight(dt=0.004 * 12)
    tt = 10 + np.arange(0, 400 * 0.05, 0.004)
    pt = np.c_[10 * np.sin(tt / 3), 8 * np.cos(tt / 4), -5 - np.sin(tt)]
    ev_t = t + 0.040                # stamped 40 ms late
    lag = rp.best_lag(ev_t, p, tt, pt, np.arange(-0.1, 0.1001, 0.004))
    assert lag == pytest.approx(-0.040, abs=0.0021)
    assert rp.best_lag(t, p, tt, pt, np.arange(-0.1, 0.1001, 0.004)) == pytest.approx(0, abs=0.0021)


def test_jump_across_a_reset(rp):
    te = np.arange(0, 10, 0.01)
    err = np.zeros((len(te), 2))
    err[te >= 5.0] = [0.3, 0.4]     # the estimate's error steps by 0.5 m at 5 s
    assert rp.jump_across(te, err, 5.0, 0.5) == pytest.approx(0.5)
    assert rp.jump_across(te, err, 2.0, 0.5) == pytest.approx(0.0)


def test_innovation_stats(rp):
    a = {"timestamp": np.array([1e6, 2e6, 3e6, 4e6]), "innovation[0]": np.array([0.3, 0.0, 3.0, 0.1]),
         "innovation[1]": np.array([0.4, 0.0, 4.0, 0.0]), "test_ratio[0]": np.array([0.1, 0, 2, 0.5]),
         "test_ratio[1]": np.array([0.2, 0, 1, 0.1]), "fused": np.array([1, 1, 0, 1]),
         "innovation_rejected": np.array([0, 0, 1, 0])}
    s = rp.innovation_stats(a, 1.5, 4.5, dims=2)
    assert s["n"] == 3 and s["norm"]["max"] == pytest.approx(5.0) and s["fused_share"] == pytest.approx(2 / 3)
    assert s["rejected_share"] == pytest.approx(1 / 3) and s["test_ratio_max"] == pytest.approx(2.0)


def test_usage():
    assert run(["python3", TOOL]).returncode == 2
    r = run(["python3", TOOL, "--help"])
    assert r.returncode == 0 and "cs_ev_pos" in r.stdout


def test_batch_with_nothing_to_report_fails(tmp_path):
    (tmp_path / "run1").mkdir()
    (tmp_path / "run1" / "run.json").write_text(json.dumps({"run": 1, "status": "start_failed"}))
    r = run(["python3", TOOL, tmp_path])
    assert r.returncode == 1 and "no run" in r.stderr


def test_heading_of_the_rotation_ekf2_applied(rp):
    # measurement = R(yaw) p_ev (ev_pos_control.cpp, FRD); observation =
    # measurement - bias, so the yaw comes back from observation + bias
    rng = np.random.default_rng(4)
    p = rng.uniform(-20, 20, (200, 2))
    yaw = math.radians(95.0)
    R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    bias = np.array([0.4, -1.2])
    obs = p @ R.T - bias
    assert rp.applied_heading_deg(obs, np.tile(bias, (200, 1)), p, min_r=3.0) == pytest.approx(95.0, abs=1e-6)


def test_yaw_error_wraps(rp):
    ekf = np.array([179.0, -179.0, 10.0])
    true = np.array([-179.0, 179.0, 4.0])
    assert np.allclose(rp.yaw_error_deg(ekf, true), [-2.0, 2.0, 6.0])


def test_innovation_stats_can_leave_the_reset_samples_out(rp):
    # at a reset sample the aid source still shows the innovation against
    # the old bias (ev_pos_control.cpp computes it before the reset)
    a = {"timestamp": np.array([1e6, 2e6, 3e6]), "timestamp_sample": np.array([0.9e6, 1.9e6, 2.9e6]),
         "innovation[0]": np.array([0.1, 9.0, 0.2]), "innovation[1]": np.array([0.0, 0.0, 0.0]),
         "test_ratio[0]": np.array([0.1, 50, 0.1]), "test_ratio[1]": np.array([0, 0, 0]),
         "fused": np.array([1, 0, 1]), "innovation_rejected": np.array([0, 1, 0])}
    s = rp.innovation_stats(a, 0.0, 5.0, dims=2, skip_samples_s=[1.9])
    assert s["n"] == 2 and s["norm"]["max"] == pytest.approx(0.2) and s["skipped"] == 1


def test_transport_counts_only_inside_the_logged_span(rp):
    # the logger starts after the first samples and stops at disarm: only
    # the span it covered says whether uXRCE-DDS lost any
    sent = np.arange(0, 100) * 50_000
    logged = np.r_[sent[10:40], sent[41:90]]
    t = rp.transport(sent, logged)
    assert t == {"sent": 100, "inside_logged_span": 80, "lost_inside": 1, "logged": 79}


def test_one_broken_run_does_not_sink_the_batch(rp, tmp_path, monkeypatch):
    # review: only four exception types were caught; a TypeError from one
    # odd ULog ended the whole report
    for i in (1, 2):
        (tmp_path / f"run{i}").mkdir()
        (tmp_path / f"run{i}" / "run.json").write_text(json.dumps({"run": i, "status": "ok"}))
    h = {"median": 0.1, "p95": 0.2, "max": 0.3, "n": 5, "rmse": 0.1}
    good = {"run": 2, "status": "ok", "flags_share": {"cs_ev_pos": 1.0, "cs_gnss_pos": 1.0},
            "innovations": {"ev_pos": {}, "ev_hgt": {}}, "vision_input": {}, "gps": {"horizontal": h},
            "ekf": {"horizontal": h, "vertical": h}}

    def fake(d, n):
        if d.name == "run1":
            raise TypeError("'NoneType' object has no attribute 'dtype'")
        return good
    monkeypatch.setattr(rp, "report_run", fake)
    assert rp.main([str(tmp_path)]) == 0
    out = json.loads((tmp_path / "ev_report.json").read_text())
    assert out["summary"]["reported"] == 1 and "TypeError" in out["runs"][0]["error"]


def test_transport_is_not_compared_with_a_time_fault(rp):
    # review (step-19): with --fault-dt-ms the sent timestamp_sample carries
    # the offset and PX4 clamps it, so the two columns cannot be matched
    assert rp.transport_comparable({"fault": {"dt_ms": 100.0}}) is False
    assert rp.transport_comparable({"fault": {"dt_ms": 0.0}}) is True
    assert rp.transport_comparable({}) is True


def test_the_last_segment_needs_enough_samples(rp):
    # review (step-21): a heading sync just before the end left 1-2 samples
    segs = [{"reset_counter": 0, "n": 400}, {"reset_counter": 1, "n": 300}, {"reset_counter": 2, "n": 5}]
    assert rp.last_segment(segs, 20)["reset_counter"] == 1
    assert rp.last_segment(segs[:1], 20)["reset_counter"] == 0
    assert rp.last_segment([{"reset_counter": 0, "n": 3}], 20) is None

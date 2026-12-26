"""Spec for tools/gps_truth_error.py (ROADMAP step-4 acceptance: PX4's
horizontal error in GPS mode against the Gazebo truth, median and max).

Frames, from PX4 v1.17.0's source:
- Gazebo's world is ENU; GZBridge turns a pose into NED as
  (x, y, z)_ned = (y, x, -z)_enu (GZBridge.cpp, "position ENU -> NED").
- The world's origin sits at the latitude/longitude/altitude given to
  Gazebo's set_spherical_coordinates (px4-rc.gzsim: PX4_HOME_LAT/LON/ALT).
- vehicle_local_position is NED around the EKF's own origin
  (ref_lat, ref_lon, ref_alt), set from the first GPS fixes, so it is NOT
  the world origin; PX4 projects with an azimuthal equidistant projection
  on a sphere of radius 6371000 m (src/lib/geo/geo.cpp MapProjection).
So the truth is moved into the EKF's frame before comparing: horizontally by
where the world origin lies in the EKF's projection, vertically by
ref_alt - world_alt. The truth is interpolated linearly at each estimate's
time; an estimate outside the truth's time span, or next to a gap in the
truth longer than max_gap_s, is left out (and counted).
"""
import importlib.util
import json
import math

import numpy as np
import pytest

from conftest import TOOLS, run_tool

spec = importlib.util.spec_from_file_location("gps_truth_error", TOOLS / "gps_truth_error.py")
g = importlib.util.module_from_spec(spec)
spec.loader.exec_module(g)

R = 6371000.0
HOME = (47.397742, 8.545594, 488.0)   # PX4's default SITL home


def test_projection_matches_px4_mapprojection():
    assert g.project(HOME[0], HOME[1], HOME[0], HOME[1]) == pytest.approx((0.0, 0.0), abs=1e-9)
    n, e = g.project(HOME[0], HOME[1], HOME[0] + 1e-3, HOME[1])
    assert n == pytest.approx(R * math.radians(1e-3), rel=1e-6) and e == pytest.approx(0.0, abs=1e-6)
    n, e = g.project(HOME[0], HOME[1], HOME[0], HOME[1] + 1e-3)
    assert e == pytest.approx(R * math.radians(1e-3) * math.cos(math.radians(HOME[0])), rel=1e-5)


def test_truth_with_ekf_origin_at_world_origin_is_just_enu_to_ned():
    enu = np.array([[1.0, 2.0, 3.0]])
    ned = g.truth_in_ekf_frame(enu, HOME, HOME)
    assert ned == pytest.approx(np.array([[2.0, 1.0, -3.0]]))


def test_ekf_origin_one_metre_north_and_half_up_shifts_the_truth():
    dlat = math.degrees(1.0 / R)
    ekf = (HOME[0] + dlat, HOME[1], HOME[2] + 0.5)
    ned = g.truth_in_ekf_frame(np.array([[0.0, 0.0, 0.0]]), HOME, ekf)
    # the world origin lies 1 m south of the EKF origin and 0.5 m below it
    assert ned[0] == pytest.approx([-1.0, 0.0, 0.5], abs=1e-6)


def test_constant_east_offset_gives_constant_horizontal_error():
    t_truth = np.arange(0.0, 10.0, 0.004)                 # 250 Hz
    xy_truth = np.c_[t_truth * 2.0, np.zeros_like(t_truth)]
    t_est = np.arange(0.05, 9.9, 0.01)                    # 100 Hz, between truth samples
    xy_est = np.c_[t_est * 2.0, np.full_like(t_est, 0.3)]
    r = g.horizontal_error(t_est, xy_est, t_truth, xy_truth, max_gap_s=0.1)
    assert r["errors"] == pytest.approx(np.full(len(t_est), 0.3), abs=1e-9)
    s = g.stats(r["errors"])
    assert s["median"] == pytest.approx(0.3) and s["max"] == pytest.approx(0.3)
    assert s["n"] == len(t_est) and r["dropped"] == 0


def test_estimates_outside_truth_or_next_to_a_gap_are_left_out():
    t_truth = np.r_[np.arange(0.0, 2.0, 0.01), np.arange(3.0, 5.0, 0.01)]   # 1 s gap
    xy_truth = np.zeros((len(t_truth), 2))
    t_est = np.array([-0.5, 0.5, 2.5, 4.0, 6.0])
    xy_est = np.ones((5, 2))
    r = g.horizontal_error(t_est, xy_est, t_truth, xy_truth, max_gap_s=0.1)
    assert list(r["t"]) == [0.5, 4.0]
    assert r["dropped"] == 3
    assert r["errors"] == pytest.approx([math.sqrt(2)] * 2)


def test_cli_reads_csvs_applies_window_and_writes_json(tmp_path):
    t = np.arange(0.0, 20.0, 0.01)
    truth = tmp_path / "truth.csv"
    # gz ENU: moving east 1 m/s
    np.savetxt(truth, np.c_[t, t, np.zeros_like(t), np.full_like(t, 5.0)], delimiter=",",
               header="t_s,x_enu,y_enu,z_enu", comments="")
    est = tmp_path / "est.csv"
    te = np.arange(0.0, 20.0, 0.1)
    # NED: east is y; 0.2 m north error after t >= 10
    xn = np.where(te >= 10, 0.2, 0.0)
    np.savetxt(est, np.c_[te, xn, te, np.full_like(te, -5.0),
                          np.full_like(te, HOME[0]), np.full_like(te, HOME[1]), np.full_like(te, HOME[2])],
               delimiter=",", header="t_s,x,y,z,ref_lat,ref_lon,ref_alt", comments="")
    out = tmp_path / "err.json"
    r = run_tool("gps_truth_error.py", "--est", est, "--truth", truth,
                 "--world-origin", ",".join(map(str, HOME)), "--from", "10", "--to", "19", "--out", out)
    assert r.returncode == 0, r.stderr
    res = json.loads(out.read_text())
    assert res["horizontal"]["median"] == pytest.approx(0.2, abs=1e-6)
    assert res["horizontal"]["max"] == pytest.approx(0.2, abs=1e-6)
    assert res["vertical"]["median"] == pytest.approx(0.0, abs=1e-6)
    assert res["window_s"] == [10.0, 19.0]


def test_ned_truth_with_its_own_origin_is_shifted_the_same_way():
    # PX4's ULog has the Gazebo truth already in NED around the world origin
    # (vehicle_local_position_groundtruth, from GZBridge, with ref_lat/lon/alt)
    dlat = math.degrees(1.0 / R)
    ekf = (HOME[0] + dlat, HOME[1], HOME[2] + 0.5)
    ned = g.truth_ned_in_ekf_frame(np.array([[3.0, 4.0, -5.0]]), HOME, ekf)
    assert ned[0] == pytest.approx([2.0, 4.0, -4.5], abs=1e-6)
    enu = g.truth_in_ekf_frame(np.array([[4.0, 3.0, 5.0]]), HOME, ekf)
    assert enu[0] == pytest.approx(ned[0])

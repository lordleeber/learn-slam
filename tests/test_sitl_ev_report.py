"""Spec for tools/sitl_ev_report.py — the step-5 numbers from a
run_sitl_perfect_ev_hold.sh batch, all from PX4's own log (ULog), not ROS.

ROADMAP step-5 acceptance:
- estimator_status_flags read on the PX4 side: cs_ev_pos, cs_ev_vel,
  cs_ev_hgt, cs_ev_yaw true and the GPS fusion flags (cs_gnss_pos,
  cs_gnss_vel, cs_gps_hgt) false. The flags topic is published on change,
  so a value holds until the next sample; the report gives, per flag, the
  share of the window it was true.
- the hold: 60 s in Position mode, 5 runs in a row; the horizontal drift
  against the Gazebo truth, median and max. Two figures: how far the
  vehicle really moved from where the hold started (truth only), and how
  far PX4's estimate was from the truth (vehicle_local_position against
  vehicle_local_position_groundtruth).
- the negative test: after EKF2_EV_CTRL 0 the EV flags go false and
  Position mode is not kept.
The hold window is the first stretch of nav_state POSCTL (2) in
vehicle_status after the offboard take-off (OFFBOARD, 14).
"""
import importlib.util

import numpy as np
import pytest

from conftest import TOOLS

spec = importlib.util.spec_from_file_location("sitl_ev_report", TOOLS / "sitl_ev_report.py")
r = importlib.util.module_from_spec(spec)
spec.loader.exec_module(r)


def test_hold_window_is_the_first_posctl_stretch():
    t = np.array([0, 1, 2, 3, 4, 5, 6, 7.0])
    nav = np.array([4, 14, 14, 2, 2, 2, 18, 2])
    assert r.hold_window(t, nav) == (3.0, 6.0)


def test_hold_window_skips_posctl_on_the_ground_before_offboard():
    # with the centred sticks streaming, commander puts the disarmed vehicle
    # in POSCTL by itself before the offboard take-off (seen 2026-12-26)
    t = np.array([7.5, 13.7, 14.8, 24.0, 34.1, 41.1])
    nav = np.array([4, 2, 14, 2, 18, 2])
    assert r.hold_window(t, nav) == (24.0, 34.1)


def test_hold_window_open_at_the_end_of_the_log():
    assert r.hold_window(np.array([0, 1, 2.0]), np.array([14, 2, 2])) == (1.0, 2.0)


def test_hold_window_needs_offboard_first():
    with pytest.raises(ValueError, match="OFFBOARD"):
        r.hold_window(np.array([0, 1.0]), np.array([2, 2]))


def test_hold_window_missing():
    with pytest.raises(ValueError, match="POSCTL"):
        r.hold_window(np.array([0, 1.0]), np.array([14, 18]))


def test_true_share_holds_each_sample_until_the_next():
    t = np.array([0.0, 10.0, 15.0])
    v = np.array([1, 0, 1])
    assert r.true_share(t, v, 5.0, 25.0) == pytest.approx((5 + 10) / 20)   # 5-10 true, 10-15 false, 15-25 true
    assert r.true_share(t, v, 11.0, 14.0) == 0.0
    assert r.true_share(t, v, 0.0, 10.0) == 1.0


def test_true_share_before_the_first_sample_is_unknown():
    with pytest.raises(ValueError):
        r.true_share(np.array([5.0]), np.array([1]), 0.0, 10.0)


def test_first_change_after():
    t = np.array([0.0, 10.0, 12.5, 20.0])
    v = np.array([1, 1, 0, 1])
    assert r.first_false_after(t, v, 9.0) == 12.5
    assert r.first_false_after(t, v, 13.0) is None


def test_drift_is_distance_from_the_truth_at_hold_start():
    t = np.arange(0, 10.01, 0.5)
    xy = np.c_[0.1 * t, np.zeros_like(t)]
    d = r.drift(t, xy, 2.0, 8.0)
    assert d["max"] == pytest.approx(0.6)
    assert d["end"] == pytest.approx(0.6)
    assert d["median"] == pytest.approx(0.3)


def test_required_and_forbidden_flags():
    assert set(r.EV_FLAGS) == {"cs_ev_pos", "cs_ev_vel", "cs_ev_hgt", "cs_ev_yaw"}
    assert set(r.GPS_FLAGS) == {"cs_gnss_pos", "cs_gnss_vel", "cs_gps_hgt"}


def test_posctl_exit_counts_only_px4_leaving_by_itself():
    # self-review: the node's own NAV_LAND at the hold's planned end is not
    # "Position mode could not be held"
    nav_t = np.array([0.0, 10.0, 20.0, 70.0, 75.0])
    nav = np.array([14, 2, 2, 18, 18])
    assert r.posctl_exit_after(nav_t, nav, after=50.0, planned_end=70.0) is None
    nav = np.array([14, 2, 2, 1, 18])
    assert r.posctl_exit_after(nav_t, nav, after=50.0, planned_end=80.0) == (70.0, 1)
    assert r.posctl_exit_after(nav_t, nav, after=50.0, planned_end=60.0) is None


def test_batch_flag_summary_uses_the_stretch_before_ev_off():
    seg = lambda ev, gps: {"share_true": {**{k: ev for k in r.EV_FLAGS}, **{k: gps for k in r.GPS_FLAGS}}}
    plain = {"flags": [seg(1.0, 0.0)]}
    neg = {"flags": [seg(1.0, 0.0), seg(0.03, 0.0)], "ev_off": {"at_px4_s": 1.0}}
    assert r.flag_summary([plain, neg]) == (1.0, 0.0)

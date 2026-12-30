"""Spec for tools/sitl_slam_hold_report.py — the step-18 numbers from a
run_sitl_slam_ev_hold.sh batch, all from PX4's own log (ULog).

ROADMAP step-18 acceptance: take off, cut the GPS, hold 60 s in Position
mode on the live SLAM, land, 5 runs in a row; the horizontal drift against
the Gazebo truth, median and max, next to step-5's perfect-vision bound and
§0's provisional 0.5 m.

- the window: from the GPS cut (the flight's `param set EKF2_GPS_CTRL 0`
  event, where its command had finished, in PX4 time) to the end of the
  Position-mode hold; the stretch before it (GPS and SLAM together) is
  reported too;
- drift: how far the truth (at base_link) moved horizontally from where it
  was at the cut: median, max, at the end;
- the estimate: vehicle_local_position with its own resets taken out
  (delta_xy at each xy_reset_counter step), its displacement since the cut
  against the truth's: how far PX4 believed it moved versus how far it did
  (the cut itself resets EKF2's position to the vision's, ev_pos_control.cpp);
- flags: share of the window each EV / GNSS flag was true, and how long the
  GNSS position flag took to go false after the cut; whether PX4 left
  Position mode before the planned end; xy_valid share;
- vision in the window: samples, reset_counter steps (a SLAM map change with
  no GPS: EKF2 resets its position to the vision's).
"""
import importlib.util
import json

import numpy as np
import pytest

from conftest import TOOLS, run


@pytest.fixture(scope="module")
def rp():
    spec = importlib.util.spec_from_file_location("sitl_slam_hold_report", TOOLS / "sitl_slam_hold_report.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_gps_cut_is_where_the_command_finished(rp):
    events = [{"sim_s": 40.0, "done_sim_s": 40.3, "action": "param set EKF2_GPS_CTRL 0", "rc": 0}]
    # node hold start 10.0 s, PX4 hold start 12.0 s: 40.3 - 10 + 12
    assert rp.gps_cut_px4_s(events, node_hold_start=10.0, px4_hold_start=12.0) == pytest.approx(42.3)


def test_no_gps_cut_is_an_error(rp):
    with pytest.raises(ValueError, match="EKF2_GPS_CTRL"):
        rp.gps_cut_px4_s([{"sim_s": 5.0, "action": "param set EKF2_EV_CTRL 0", "rc": 0}], 0.0, 0.0)


def test_a_failed_gps_cut_is_an_error(rp):
    with pytest.raises(ValueError, match="failed"):
        rp.gps_cut_px4_s([{"sim_s": 5.0, "action": "param set EKF2_GPS_CTRL 0", "rc": 1}], 0.0, 0.0)


def test_estimate_resets_are_taken_out(rp):
    t = np.arange(10.0)
    xy = np.c_[t * 0.1, np.zeros(10)]
    # a reset at sample 4 moves the estimate by (+3, -1); delta_xy carries it
    jumped = xy.copy()
    jumped[4:] += [3.0, -1.0]
    rc = np.r_[np.zeros(4), np.ones(6)]
    dxy = np.zeros((10, 2))
    dxy[4:] = [3.0, -1.0]            # PX4 keeps the last reset's delta until the next one
    cont = rp.without_resets(jumped, rc, dxy)
    np.testing.assert_allclose(cont - cont[0], xy - xy[0], atol=1e-12)


def test_two_resets_add_up(rp):
    xy = np.zeros((6, 2))
    xy[2:] += [1.0, 0.0]
    xy[4:] += [0.0, 2.0]
    rc = np.array([5, 5, 6, 6, 7, 7])
    dxy = np.array([[0, 0], [0, 0], [1, 0], [1, 0], [0, 2], [0, 2.0]])
    np.testing.assert_allclose(rp.without_resets(xy, rc, dxy), np.zeros((6, 2)), atol=1e-12)


def test_reset_counter_wraps_at_256(rp):
    xy = np.zeros((3, 2))
    xy[1:] += [1.0, 1.0]
    rc = np.array([255, 0, 0])
    dxy = np.array([[0, 0], [1, 1], [1, 1.0]])
    np.testing.assert_allclose(rp.without_resets(xy, rc, dxy), np.zeros((3, 2)), atol=1e-12)


def test_drift_from_the_cut(rp):
    t = np.linspace(0, 10, 101)
    xy = np.c_[np.where(t > 5, (t - 5) * 0.02, 0.0), np.zeros_like(t)]
    d = rp.drift_from(t, xy, 5.0, 10.0)
    assert d["max"] == pytest.approx(0.1) and d["end"] == pytest.approx(0.1)
    assert d["median"] == pytest.approx(0.05, abs=0.002)


def test_estimate_drift_error(rp):
    # the estimate believes it stays, the truth moves 0.3 m: error 0.3 at the end
    t = np.linspace(0, 10, 11)
    est = np.zeros((11, 2))
    truth = np.c_[np.linspace(0, 0.3, 11), np.zeros(11)]
    e = rp.estimate_drift_error(t, est, t, truth, 0.0, 10.0)
    assert e["max"] == pytest.approx(0.3) and e["end"] == pytest.approx(0.3)


def test_estimate_drift_error_ignores_a_constant_offset(rp):
    t = np.linspace(0, 10, 11)
    truth = np.c_[np.linspace(0, 0.3, 11), np.zeros(11)]
    e = rp.estimate_drift_error(t, truth + [5.0, -2.0], t, truth, 0.0, 10.0)
    assert e["max"] == pytest.approx(0.0, abs=1e-12)


def test_first_false_after(rp):
    t = np.array([0, 1, 2, 3.0])
    v = np.array([1, 1, 0, 0])
    assert rp.first_false_after(t, v, 0.5) == 2.0
    assert rp.first_false_after(t, np.ones(4), 0.5) is None


def test_verdict_against_the_threshold(rp):
    assert rp.verdict([0.1, 0.2], 0.5) == {"threshold_m": 0.5, "max_m": 0.2, "below": True}
    assert rp.verdict([0.1, 0.7], 0.5)["below"] is False


def test_usage():
    r = run(["python3", str(TOOLS / "sitl_slam_hold_report.py")])
    assert r.returncode == 2


def test_batch_with_nothing_to_report_fails(tmp_path):
    (tmp_path / "run1").mkdir()
    (tmp_path / "run1" / "run.json").write_text(json.dumps({"run": 1, "status": "timeout"}))
    r = run(["python3", str(TOOLS / "sitl_slam_hold_report.py"), str(tmp_path)])
    assert r.returncode == 1 and "no run" in r.stderr
    # the failed run is still listed
    rep = json.loads((tmp_path / "hold_report.json").read_text())
    assert rep["runs"][0]["status"] == "timeout"


def test_one_broken_run_does_not_sink_the_batch(rp, tmp_path, monkeypatch):
    for i in (1, 2):
        (tmp_path / f"run{i}").mkdir()
        (tmp_path / f"run{i}" / "run.json").write_text(json.dumps({"run": i, "status": "ok"}))

    def fake(d):
        if d.name == "run1":
            raise KeyError("no such column")
        return {"run": 2, "status": "ok", "drift_truth": {"median": 0.1, "max": 0.2, "end": 0.15},
                "est_drift_error": {"median": 0.05, "max": 0.1, "end": 0.1}}
    monkeypatch.setattr(rp, "report_run", fake)
    assert rp.main([str(tmp_path)]) == 0
    rep = json.loads((tmp_path / "hold_report.json").read_text())
    assert "KeyError" in rep["runs"][0]["error"]
    assert rep["summary"]["reported"] == 1


# ---- self-review -------------------------------------------------------------

def test_a_counter_step_over_one_is_flagged(rp):
    # two resets between two logged samples: delta_xy holds only the last one,
    # so the estimate with its resets taken out cannot be trusted (review)
    rc = np.array([7, 7, 9, 9])
    assert rp.missed_resets(rc) == 1
    assert rp.missed_resets(np.array([255, 0, 1, 1])) == 0
    assert rp.missed_resets(np.array([254, 0])) == 1


def test_verdict_needs_every_run_and_the_full_hold(rp):
    good = {"drift_truth": {"max": 0.05}, "window_s": 60.1, "left_posctl": None}
    assert rp.batch_verdict([good] * 5, 0.5, hold_s=60)["below"] is True
    # a run that did not report
    v = rp.batch_verdict([good] * 4 + [{"run": 5, "status": "timeout"}], 0.5, hold_s=60)
    assert v["below"] is False and "1 of 5" in v["why_not"]
    # PX4 left Position mode early
    left = dict(good, left_posctl={"after_cut_s": 10.0, "nav_state": 1})
    assert rp.batch_verdict([good] * 4 + [left], 0.5, hold_s=60)["below"] is False
    # a window shorter than the hold asked for
    short = dict(good, window_s=12.0)
    assert rp.batch_verdict([good] * 4 + [short], 0.5, hold_s=60)["below"] is False
    # over the threshold
    big = dict(good, drift_truth={"max": 0.7})
    assert rp.batch_verdict([good] * 4 + [big], 0.5, hold_s=60)["below"] is False


def test_a_flight_that_moved_after_the_cut_is_no_hold(rp):
    # review: --square after the GPS cut flies on purpose; its drift is not a hold
    good = {"drift_truth": {"max": 0.05}, "window_s": 60.1, "left_posctl": None, "moves_after_cut": 0}
    moved = dict(good, moves_after_cut=4)
    v = rp.batch_verdict([good] * 4 + [moved], 0.5, hold_s=60)
    assert v["below"] is False and "moved after the GPS cut" in v["why_not"]


def test_moves_after_the_cut_are_counted(rp):
    events = [{"sim_s": 49.8, "done_sim_s": 49.8, "action": "param set EKF2_GPS_CTRL 0", "rc": 0}]
    sq = [[40.0, 3.0, 0.3, 0.0], [45.0, 3.0, 0.0, 0.3], [50.0, 3.0, -0.3, 0.0], [55.0, 3.0, 0.0, -0.3]]
    assert rp.moves_after_cut(sq, events, 19.8) == 4          # the cut 30 s into the hold
    early = [[2.0, 3.0, 0.3, 0.0], [7.0, 3.0, 0.0, 0.3], [12.0, 3.0, -0.3, 0.0], [17.0, 3.0, 0.0, -0.3]]
    assert rp.moves_after_cut(early, events, 19.8) == 0       # step-21's warm-up square
    assert rp.moves_after_cut([[28.0, 3.0, 0.3, 0.0]], events, 19.8) == 1   # ends after it
    assert rp.moves_after_cut([], events, 19.8) == 0


def test_no_before_stretch_when_the_cut_is_at_the_start(rp):
    t = np.linspace(0, 10, 101)
    xy = np.zeros((101, 2))
    assert rp.drift_or_none(t, xy, 5.0, 5.02) is None
    assert rp.drift_or_none(t, xy, 5.0, 4.0) is None
    assert rp.drift_or_none(t, xy, 0.0, 5.0)["max"] == 0.0


# ---- step-19: the EKF2 response to an injected fault -------------------------

def test_vision_gaps(rp):
    t = np.r_[np.arange(0, 10, 0.05), np.arange(13, 20, 0.05)]
    g = rp.vision_gaps(t, 0.5, after=0.0, before=20.0)
    assert len(g) == 1
    assert g[0]["start_s"] == pytest.approx(9.95) and g[0]["length_s"] == pytest.approx(3.05)
    assert rp.vision_gaps(np.arange(0, 10, 0.05), 0.5, 0.0, 10.0) == []


def test_first_true_after(rp):
    t = np.array([0, 1, 2, 3.0])
    assert rp.first_true_after(t, np.array([1, 0, 0, 1]), 0.5) == 3.0
    assert rp.first_true_after(t, np.array([1, 0, 0, 0]), 0.5) is None


def test_gap_response(rp):
    # the flag goes false 1 s into a 3 s gap and back 0.2 s after it; the
    # truth moves 2 cm during the gap and 1 cm more in the 5 s after
    tf = np.array([0.0, 11.0, 13.2])
    ev = np.array([1, 0, 1])
    tg = np.linspace(0, 20, 2001)
    xy = np.c_[np.clip((tg - 10) * 0.02 / 3, 0, 0.02) + np.clip((tg - 13) * 0.002, 0, 0.01), np.zeros_like(tg)]
    r = rp.gap_response({"start_s": 10.0, "length_s": 3.0}, tf, ev, tg, xy, after_s=5.0)
    assert r["ev_pos_false_after_s"] == pytest.approx(1.0)
    assert r["ev_pos_back_after_end_s"] == pytest.approx(0.2)
    assert r["drift_in_gap_m"] == pytest.approx(0.02, abs=1e-3)
    assert r["drift_gap_and_after_m"] == pytest.approx(0.03, abs=1e-3)


def test_no_back_time_when_the_flag_never_went_false(rp):
    # review: a short gap the flag rode through gave a negative "back" time
    tf = np.array([0.0])
    ev = np.array([1])
    tg = np.linspace(0, 20, 201)
    xy = np.zeros((201, 2))
    r = rp.gap_response({"start_s": 10.0, "length_s": 0.52}, tf, ev, tg, xy)
    assert r["ev_pos_false_after_s"] is None and r["ev_pos_back_after_end_s"] is None
    # and a flag that went false only after the gap is not this gap's
    r = rp.gap_response({"start_s": 10.0, "length_s": 0.52}, np.array([0.0, 15.0, 16.0]),
                        np.array([1, 0, 1]), tg, xy)
    assert r["ev_pos_false_after_s"] is None and r["ev_pos_back_after_end_s"] is None


def test_gap_response_with_no_truth_inside(rp):
    tg = np.array([0.0, 20.0])
    r = rp.gap_response({"start_s": 10.0, "length_s": 0.6}, np.array([0.0]), np.array([1]), tg, np.zeros((2, 2)))
    assert r["drift_in_gap_m"] is None


def test_a_gap_across_the_window_edge_is_found(rp):
    # review: the samples were cut to the window first, hiding a gap that
    # straddles the GPS cut
    t = np.r_[np.arange(0, 10, 0.05), np.arange(13, 20, 0.05)]
    g = rp.vision_gaps(t, 0.5, after=11.0, before=20.0)
    assert len(g) == 1 and g[0]["start_s"] == pytest.approx(9.95)
    assert rp.vision_gaps(t, 0.5, after=14.0, before=20.0) == []


def test_the_summary_takes_every_gap_figure_from_one_gap(rp):
    # review: the response came from the first gap, the length from the longest
    short = {"start_s": 60.0, "length_s": 0.6, "ev_pos_false_after_s": 0.55, "ev_pos_back_after_end_s": 0.2,
             "drift_in_gap_m": 0.001, "drift_gap_and_after_m": 0.002, "xy_valid_min": 1.0}
    long_ = {"start_s": 80.0, "length_s": 3.0, "ev_pos_false_after_s": 0.56, "ev_pos_back_after_end_s": 0.21,
             "drift_in_gap_m": 0.02, "drift_gap_and_after_m": 0.03, "xy_valid_min": 1.0}
    assert rp.main_gap([short, long_]) is long_
    assert rp.main_gap([]) is None
    run = {"drift_truth": {"median": 0.01, "max": 0.05, "end": 0.01},
           "est_drift_error": {"median": 0.01, "max": 0.02, "end": 0.01}, "vision_gaps": [short, long_]}
    s = rp.summarize([run], 0.5)
    assert s["gap_length_s"]["median"] == 3.0 and s["gap_drift_in_gap_m"]["median"] == 0.02


# ---- step-21: a capped timestamp is warned about ------------------------------
# uXRCE-DDS caps timestamp_sample at its arrival (step-19), so a time offset
# larger than the latency shows up on PX4's side only as latency 0. The
# report counts the samples with latency <= 0 and warns when they are more
# than CAPPED_WARN_SHARE of a run's window.

def test_latency_stats_count_the_capped_samples(rp):
    s = rp.latency_stats(np.array([96.0, 92.0, 0.0, 0.0, -0.0]))
    assert s["median"] == 0.0 and s["max"] == 96.0
    assert s["capped_share"] == pytest.approx(0.6)
    assert rp.latency_stats(np.array([]))is None


def test_a_capped_batch_is_warned_about(rp):
    runs = [{"run": i, "drift_truth": {"median": 0.01, "max": 0.03, "end": 0.01},
             "est_drift_error": {"median": 0.0, "max": 0.01},
             "vision_latency_ms": {"median": m, "min": 0.0, "max": 96.0, "capped_share": c}}
            for i, (m, c) in enumerate([(0.0, 0.97), (96.0, 0.0)], 1)]
    s = rp.summarize(runs, 0.5)
    assert s["vision_latency_capped_runs"] == [1]
    w = rp.warnings(s)
    assert any("timestamp" in x and "run 1" in x for x in w), w


def test_no_warning_for_a_normal_latency(rp):
    runs = [{"run": 1, "drift_truth": {"median": 0.01, "max": 0.03, "end": 0.01},
             "est_drift_error": {"median": 0.0, "max": 0.01},
             "vision_latency_ms": {"median": 96.0, "min": 88.0, "max": 100.0, "capped_share": 0.0}}]
    s = rp.summarize(runs, 0.5)
    assert s["vision_latency_capped_runs"] == []
    assert not [x for x in rp.warnings(s) if "timestamp" in x]

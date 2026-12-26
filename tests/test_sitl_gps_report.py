"""Spec for tools/sitl_gps_report.py (ROADMAP step-4 acceptance, from the
bags of scripts/run_sitl_gps_square.sh --sim gz):

- PX4's horizontal error against the Gazebo truth in GPS mode (median, max),
  over the flight: from the switch to offboard (take-off) to the switch to
  AUTO_LAND, both read from vehicle_status in PX4's own log (ULog), with
  tools/gps_truth_error.py's frames. The estimate and the truth both come
  from that ULog (vehicle_local_position, vehicle_local_position_groundtruth:
  GZBridge's copy of the Gazebo pose), on PX4's own clock, which in lockstep
  SITL is Gazebo's. Not from the bag: what PX4 sends over uXRCE-DDS carries
  timestamps converted to the agent's clock, which drift from Gazebo's time
  when Gazebo runs slower than real time (seen 2026-12-26: 10 s over a 96 s
  run at a real-time factor of 0.47), and a few early ones are not converted
  yet. The bag's truth (/model/<name>/pose) gives a second figure, with both
  aligned by the time the recorder received them;
- the stereo images' and the IMU's real rate, from their header stamps
  (Gazebo time): count, rate, median step, largest gap, strictly increasing;
- how the stamps relate to Gazebo's time: each message's stamp against the
  /clock value when it was recorded (the lag, in simulated seconds), and the
  real-time factor (simulated over wall-clock seconds, from /clock);
- how far PX4's DDS timestamps drift from the recording clock.
These pure parts are tested here; reading the bag is exercised by the gz
run test.
"""
import importlib.util

import numpy as np
import pytest

from conftest import TOOLS

spec = importlib.util.spec_from_file_location("sitl_gps_report", TOOLS / "sitl_gps_report.py")
s = importlib.util.module_from_spec(spec)
spec.loader.exec_module(s)


def test_rate_stats_of_a_steady_20hz_stream_with_one_gap():
    t = np.r_[np.arange(0, 5, 0.05), np.arange(5.2, 10, 0.05)]
    r = s.rate_stats(t)
    assert r["n"] == len(t)
    assert r["median_dt_s"] == pytest.approx(0.05)
    assert r["max_gap_s"] == pytest.approx(0.25, abs=1e-9)
    assert r["rate_hz"] == pytest.approx((len(t) - 1) / (t[-1] - t[0]))
    assert r["strictly_increasing"] is True


def test_rate_stats_flags_a_repeated_stamp():
    r = s.rate_stats(np.array([0.0, 0.05, 0.05, 0.10]))
    assert r["strictly_increasing"] is False


def test_lag_against_clock_and_real_time_factor():
    # wall 0..10 s, clock runs at half speed: RTF 0.5
    wall = np.arange(0, 10, 0.01)
    clock = 100.0 + 0.5 * wall
    # messages recorded at wall w carry a stamp 0.02 s (sim) older than the clock then
    w_msg = np.arange(0.5, 9.5, 0.1)
    stamps = 100.0 + 0.5 * w_msg - 0.02
    r = s.stamp_vs_clock(w_msg, stamps, wall, clock)
    assert r["lag_s"]["median"] == pytest.approx(0.02, abs=1e-9)
    assert r["lag_s"]["max"] == pytest.approx(0.02, abs=1e-9)
    assert s.real_time_factor(wall, clock) == pytest.approx(0.5)


def test_flight_window_is_offboard_to_auto_land_in_vehicle_status():
    t = np.array([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])
    nav = np.array([4, 4, 14, 14, 14, 18, 18])     # loiter, offboard, land
    assert s.flight_window_from_status(t, nav) == (3.0, 6.0)
    with pytest.raises(ValueError):
        s.flight_window_from_status(t, np.array([4, 4, 14, 14, 14, 14, 14]))
    with pytest.raises(ValueError):
        s.flight_window_from_status(t, np.full(7, 4))


def test_flight_starts_when_the_truth_is_half_a_metre_up():
    # self-review: OFFBOARD comes before the arming and the spin-up; ground
    # samples (error ~2 cm) would pull the median down. The flight starts at
    # the later of OFFBOARD and the truth 0.5 m above where it started (NED).
    tg = np.arange(0.0, 10.0, 0.5)
    zg = np.where(tg < 4.0, -0.01, -0.01 - (tg - 4.0))      # leaves the ground at 4 s
    assert s.liftoff_time(tg, zg, after=3.0) == 4.5
    assert s.liftoff_time(tg, zg, after=6.0) == 6.0

"""Spec for tools/time_lag.py (ROADMAP step-5: find out why PX4's estimate
leads the Gazebo truth by about 0.12 s in step-4).

The tool answers one question: by how much should the estimate be moved in
time so that it lies on top of the truth? lag > 0 means the estimate LEADS:
est(t) is closest to truth(t + lag). It tries every lag in a grid and keeps
the one with the smallest median horizontal error; the error at lag 0 and at
the best lag are both reported, so a reader sees what the lag costs.
"""
import importlib.util
import json

import numpy as np
import pytest

from conftest import TOOLS, run_tool

spec = importlib.util.spec_from_file_location("time_lag", TOOLS / "time_lag.py")
tl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tl)


def circle(t):
    return np.c_[3 * np.cos(0.8 * t), 3 * np.sin(0.8 * t)]


def test_finds_a_known_lead():
    t_truth = np.arange(0, 40, 0.01)
    t_est = np.arange(5, 35, 0.02)
    est = circle(t_est + 0.11)          # the estimate is 0.11 s ahead
    r = tl.best_lag(t_est, est, t_truth, circle(t_truth), lags=np.arange(-0.3, 0.3001, 0.002))
    assert r["lag_s"] == pytest.approx(0.11, abs=0.003)
    assert r["at_best"]["median"] < 0.01
    assert r["at_zero"]["median"] > 0.2


def test_finds_a_known_delay_as_negative():
    t_truth = np.arange(0, 40, 0.01)
    t_est = np.arange(5, 35, 0.02)
    est = circle(t_est - 0.05)
    r = tl.best_lag(t_est, est, t_truth, circle(t_truth), lags=np.arange(-0.3, 0.3001, 0.002))
    assert r["lag_s"] == pytest.approx(-0.05, abs=0.003)


def test_no_lag_gives_zero():
    t = np.arange(0, 20, 0.01)
    r = tl.best_lag(t[100:-100], circle(t[100:-100]), t, circle(t), lags=np.arange(-0.1, 0.1001, 0.005))
    assert r["lag_s"] == pytest.approx(0.0, abs=0.003)


def test_a_lag_that_leaves_the_truth_span_drops_points_not_crashes():
    t_truth = np.arange(0, 10, 0.01)
    r = tl.best_lag(t_truth, circle(t_truth), t_truth, circle(t_truth), lags=[0.0, 0.5])
    assert r["lag_s"] == 0.0
    assert r["at_best"]["n"] == len(t_truth)


def test_cli_on_run_csvs(tmp_path):
    t_truth = np.arange(0, 30, 0.01)
    t_est = np.arange(3, 27, 0.02)
    xy = circle(t_est + 0.12)
    np.savetxt(tmp_path / "est.csv", np.c_[t_est, xy, np.zeros(len(t_est))], delimiter=",",
               header="t_s,x,y,z", comments="")
    np.savetxt(tmp_path / "truth.csv", np.c_[t_truth, circle(t_truth), np.zeros(len(t_truth))],
               delimiter=",", header="t_s,x_ekf,y_ekf,z_ekf", comments="")
    p = run_tool("time_lag.py", tmp_path)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["lag_s"] == pytest.approx(0.12, abs=0.003)


def test_cli_missing_files(tmp_path):
    p = run_tool("time_lag.py", tmp_path)
    assert p.returncode != 0
    assert "est.csv" in p.stderr

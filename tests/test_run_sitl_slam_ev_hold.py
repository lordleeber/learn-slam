"""Spec for scripts/run_sitl_slam_ev_hold.sh (ROADMAP step-18, the final chain).

"take off, cut the GPS (the way step-5 verified: param set EKF2_GPS_CTRL 0
in flight), hold 60 s in Position mode, land, 5 runs in a row"; the live
SLAM (step-17's chain) is then EKF2's only horizontal aiding.

The script is step-17's run_sitl_gps_square.sh with the arena world, the
live SLAM sent to EKF2 (--ev) and the hold flight: --hold SETTLE+HOLD,
--gps-off-at SETTLE (GPS and SLAM fused together for SETTLE simulated
seconds of the hold, so the SLAM's own start-up resets fall there).
--print-command prints that command and exits, without running anything.
"""
import shlex

import pytest

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "run_sitl_slam_ev_hold.sh"


def go(*args, env=None, timeout=60):
    return run(["bash", SCRIPT, *args], env=env, timeout=timeout)


@pytest.mark.parametrize("args", [["--bogus"], ["--runs", "0"], ["--runs"], ["--slam", "mono"],
                                  ["--settle", "-1"], ["--settle", "x"], ["--hold", "0"],
                                  ["--hold", "sixty"], ["--alt", "0"], ["--timeout", "1.5"]])
def test_usage_errors(args, tmp_path):
    r = go(*args, "--out", str(tmp_path / "o"), "--print-command")
    assert r.returncode == 2, r.stdout + r.stderr


def inner(*args):
    r = go(*args, "--print-command")
    assert r.returncode == 0, r.stderr
    words = shlex.split(r.stdout.strip())
    assert words[0].endswith("scripts/run_sitl_gps_square.sh")
    return words[1:]


def opt(words, name):
    return words[words.index(name) + 1]


def test_defaults_give_the_step18_batch():
    w = inner()
    for flag in ("--ev", "--world", "--slam", "--hold", "--gps-off-at"):
        assert flag in w
    assert opt(w, "--sim") == "gz" and opt(w, "--world") == "arena"
    # stereo: in a pure hover ORB-SLAM3's stereo-inertial mode never gets the
    # motion its IMU initialisation needs and resets its map every few
    # seconds (seen in the first try, 2026-12-30: 20 resets in 60 s)
    assert opt(w, "--slam") == "stereo"
    assert opt(w, "--runs") == "5"
    # 30 s of GPS + SLAM, then the 60 s the ROADMAP asks for without GPS
    assert float(opt(w, "--hold")) == 90 and float(opt(w, "--gps-off-at")) == 30
    assert opt(w, "--out").endswith("out/sitl_slam_ev_hold")
    assert "--ev-ctrl" not in w


def test_options_go_through(tmp_path):
    w = inner("--slam", "stereo_inertial", "--runs", "2", "--settle", "20", "--hold", "45", "--alt", "4",
              "--timeout", "1500", "--out", str(tmp_path / "b"))
    assert opt(w, "--slam") == "stereo_inertial" and opt(w, "--runs") == "2"
    assert float(opt(w, "--hold")) == 65 and float(opt(w, "--gps-off-at")) == 20
    assert opt(w, "--alt") == "4" and opt(w, "--timeout") == "1500"
    assert opt(w, "--out") == str(tmp_path / "b")


def test_settle_zero_cuts_gps_at_the_start_of_the_hold():
    w = inner("--settle", "0")
    assert float(opt(w, "--gps-off-at")) == 0 and float(opt(w, "--hold")) == 60


def test_a_long_hold_stays_a_plain_number():
    # review: printf %g gave 1.00005e+06, which the inner script refuses
    w = inner("--settle", "999990", "--hold", "60")
    assert opt(w, "--hold") == "1000050" and opt(w, "--gps-off-at") == "999990"
    w = inner("--settle", "12.5", "--hold", "60.25")
    assert opt(w, "--hold") == "72.75"


# ---- step-19: faults, passed on as run_sitl_gps_square.sh --ev-fault ----------

def test_faults_go_through():
    w = inner("--fault", "dt=100", "--fault", "drop=80:3")
    i = [k for k, x in enumerate(w) if x == "--ev-fault"]
    assert [w[k + 1] for k in i] == ["dt=100", "drop=80:3"]
    assert "--ev-fault" not in inner()


def test_fault_needs_a_value(tmp_path):
    r = go("--fault", "--print-command")
    assert r.returncode == 2


def test_squares_go_through():
    # step-21: --square AT:LEG:STICK is passed on as --hold-square
    w = inner("--square", "5:3:0.3", "--square", "40:3:0.3")
    i = [k for k, x in enumerate(w) if x == "--hold-square"]
    assert [w[k + 1] for k in i] == ["5:3:0.3", "40:3:0.3"]
    assert "--hold-square" not in inner()

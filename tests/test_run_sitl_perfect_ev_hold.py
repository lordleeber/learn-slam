"""Spec for scripts/run_sitl_perfect_ev_hold.sh (ROADMAP step-5).

"take off, enter Position mode, hold 60 s, land, end by itself", with the
Gazebo truth as external vision (airframe 4005_gz_x500_vision: Gazebo's
OdometryPublisher -> GZBridge -> vehicle_visual_odometry) and GPS off.

Per run (<out>/run<i>/), as run_sitl_gps_square.sh (scripts/sitl_common.sh):
own process groups, ROS_DOMAIN_ID and uXRCE-DDS port, PX4 in a fresh
working directory (ULog under px4/). PX4 gets scripts/px4_params_ev.sh's
values as PX4_PARAM_<NAME>; once it is up each value is read back with
`param show` (px4_params.json). A value an airframe overrode is set again;
one that needs a reboot (EKF2_HGT_REF, EKF2_EV_DELAY, EKF2_GPS_DELAY) and
is wrong makes the run start_failed, since EKF2 read it at start.
Variants:
  --gps boot-off   EKF2_GPS_CTRL 0 from boot (the baseline)
  --gps flight-off GPS fused at boot; 10 s into the hold `failure gps off`,
                   25 s into it `param set EKF2_GPS_CTRL 0` (hold >= 40 s)
  --ev-off-at S    the negative test: `param set EKF2_EV_CTRL 0` S s into
                   the hold (S < hold)
run.json: status ok | flight_failed | timeout | start_failed, the flight's
result (phases, hold window, events, left_posctl), the read-back params.
"""
import json
import os
import shutil

import pytest

from conftest import REPO, SCRIPTS, run

SCRIPT = SCRIPTS / "run_sitl_perfect_ev_hold.sh"
PX4_BUILD = REPO / "third_party" / "src" / "px4" / "build" / "px4_sitl_default"
AGENT = REPO / "third_party" / "opt" / "xrce_agent" / "bin" / "MicroXRCEAgent"
MSGS = REPO / "build" / "ros2" / "px4_msgs" / "install" / "share" / "px4_msgs" / "local_setup.bash"
ROS_GZ = REPO / "build" / "ros2" / "ros_gz" / "install"
have_gz = (PX4_BUILD / "bin" / "px4-gz_bridge").exists() and AGENT.exists() and MSGS.exists() \
    and ROS_GZ.exists() and shutil.which("gz")


def go(*args, env=None, timeout=60):
    return run(["bash", SCRIPT, *args], env=env, timeout=timeout)


@pytest.mark.parametrize("args", [
    ["--runs", "0"], ["--runs", "x"], ["--gps", "off"], ["--hold", "0"], ["--hold", "5s"],
    ["--alt", "-1"], ["--timeout", "0"], ["--ev-off-at", "70"], ["--ev-off-at", "x"],
    ["--gps", "flight-off", "--hold", "30"], ["--gps", "flight-off", "--ev-off-at", "5"],
    ["--out"], ["--bogus"]])
def test_usage_errors(args, tmp_path):
    p = go(*args)
    assert p.returncode == 2, p.stderr
    assert "Usage" in p.stderr


def test_missing_px4_build_fails_with_hint(tmp_path):
    p = go("--out", tmp_path / "o", env={"PX4_BUILD": str(tmp_path / "nope")})
    assert p.returncode == 1
    assert "build_px4_sitl.sh" in p.stderr


def test_out_with_an_earlier_batch_is_refused(tmp_path):
    (tmp_path / "o" / "run1").mkdir(parents=True)
    (tmp_path / "o" / "run1" / "run.json").write_text("{}")
    p = go("--out", tmp_path / "o")
    assert p.returncode == 1
    assert "earlier batch" in p.stderr


@pytest.mark.skipif(not have_gz, reason="needs PX4 with the Gazebo bridge, the agent, px4_msgs, ros_gz, gz")
def test_short_hold_flies_with_vision_and_no_gps(tmp_path):
    out = tmp_path / "o"
    p = go("--runs", "1", "--hold", "10", "--out", out, timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "no process left behind" in p.stdout
    r = json.loads((out / "run1" / "run.json").read_text())
    assert r["status"] == "ok", r
    f = r["flight"]
    assert f["result"] == "done" and f["left_posctl"] is None
    a, b = f["hold_window_s"]
    assert b - a == pytest.approx(10, abs=0.5)
    assert r["params"]["EKF2_GPS_CTRL"] == 0 and r["params"]["EKF2_EV_CTRL"] == 15
    assert r["params"]["EKF2_HGT_REF"] == 3
    assert list((out / "run1" / "px4").rglob("*.ulg"))

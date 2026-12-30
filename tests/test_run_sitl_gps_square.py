"""Spec for scripts/run_sitl_gps_square.sh (ROADMAP step-4).

"start Gazebo, PX4, the agent and the bridge; take off by itself (offboard),
fly a 20 m square, land, collect the data, end by itself"; acceptance: 3 runs
in a row, each finished and exited, nothing left for pgrep; the GPS-mode
horizontal error against the truth and the sensors' rates are recorded.

Per run (<out>/run<i>/), each process in its own group (setsid), its own
ROS_DOMAIN_ID (PX4's rcS copies it into UXRCE_DDS_DOM_ID) and its own
uXRCE-DDS UDP port (PX4_UXRCE_DDS_PORT), PX4 in a fresh working directory:
  MicroXRCEAgent, PX4 SITL, ros2 bag record (MCAP) of the PX4 topics (and,
  with Gazebo, the bridged sensors and truth), tools/px4_square_flight.py;
  when the flight ends (or --timeout passes) the bag recorder gets SIGINT
  first, then PX4, then the agent; every group must be gone.
run.json: status ok | flight_failed | timeout | start_failed, the flight's
result, wall time, the bag's message counts per topic.
--sim sih runs PX4's built-in SIH quadrotor (airframe 10040) with no
Gazebo: the same chain minus cameras and truth, used by these tests and as
a check that the flight logic works; --sim gz is the step-4 baseline.
Exit: 0 batch finished (a failed run is data), 1 missing input or a process
left behind, 2 usage error.
"""
import json
import os
import shutil
import subprocess

import pytest

from conftest import REPO, SCRIPTS, run

SCRIPT = SCRIPTS / "run_sitl_gps_square.sh"
PX4_BIN = REPO / "third_party" / "src" / "px4" / "build" / "px4_sitl_default" / "bin" / "px4"
AGENT = REPO / "third_party" / "opt" / "xrce_agent" / "bin" / "MicroXRCEAgent"
MSGS = REPO / "build" / "ros2" / "px4_msgs" / "install" / "share" / "px4_msgs" / "local_setup.bash"
have_sitl = PX4_BIN.exists() and AGENT.exists() and MSGS.exists()


def go(*args, env=None, timeout=60):
    return run(["bash", SCRIPT, *args], env=env, timeout=timeout)


@pytest.mark.parametrize("args", [["--sim", "unity"], ["--runs", "0"], ["--bogus"],
                                  ["--timeout"], ["--side", "20m"], ["--alt", "-5"],
                                  ["--alt", "five"],
                                  # step-16
                                  ["--world", "moon"], ["--world"], ["--world", "arena", "--sim", "sih"],
                                  ["--slam", "mono"], ["--slam", "stereo"],
                                  ["--slam", "stereo", "--world", "default"],
                                  # step-17: --ev feeds the live SLAM to EKF2, so it needs --slam
                                  ["--ev"], ["--ev", "--world", "arena"],
                                  ["--ev-ctrl", "3", "--world", "arena", "--slam", "stereo"],
                                  ["--ev", "--ev-ctrl", "16", "--world", "arena", "--slam", "stereo"],
                                  ["--ev", "--ev-ctrl", "x", "--world", "arena", "--slam", "stereo"],
                                  ["--ev", "--ev-ctrl", "--world", "arena", "--slam", "stereo"],
                                  # step-18: --hold flies the Position-mode hold (Gazebo's /clock)
                                  ["--hold", "0"], ["--hold", "ten"], ["--hold"],
                                  ["--hold", "30", "--sim", "sih"],
                                  # --gps-off-at cuts the GPS fusion: only with --hold and --ev
                                  ["--gps-off-at", "10"], ["--hold", "30", "--gps-off-at", "10"],
                                  ["--hold", "30", "--gps-off-at", "30", "--ev", "--world", "arena",
                                   "--slam", "stereo"],
                                  ["--hold", "30", "--gps-off-at", "-1", "--ev", "--world", "arena",
                                   "--slam", "stereo"],
                                  # step-19: --ev-fault goes to tools/slam_to_px4.py, so it needs --ev
                                  ["--ev-fault", "dt=100"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "bogus=1"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "dt=fast"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "rot=2:w"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "drop=80"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "drop=80:0"],
                                  # step-21: --hold-square needs --hold and AT:LEG:STICK
                                  ["--hold-square", "5:3:0.3"],
                                  ["--hold", "30", "--hold-square", "5:3"],
                                  ["--hold", "30", "--hold-square", "5:0:0.3"],
                                  ["--hold", "30", "--hold-square", "5:3:1.5"],
                                  ["--hold", "30", "--hold-square", "5:3:0"],
                                  ["--hold", "30", "--hold-square", "5:3:0.3:1"],
                                  ["--hold", "30", "--hold-square", "20:3:0.3"],   # ends at 38 s
                                  # review: two squares must not overlap
                                  ["--hold", "90", "--hold-square", "2:3:0.3", "--hold-square", "10:3:0.3"],
                                  # step-21: --ev-heading-sync needs --ev and a number >= 0
                                  ["--ev-heading-sync", "1"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-heading-sync", "-1"],
                                  ["--ev", "--world", "arena", "--slam", "stereo", "--ev-heading-sync", "x"]])
def test_usage_errors(args, tmp_path):
    r = go(*args, "--out", str(tmp_path / "o"))
    assert r.returncode == 2, r.stdout + r.stderr


def test_an_option_is_not_taken_as_a_value(tmp_path):
    # review (step-19): "--ev-fault --hold 30" took --hold as the fault spec
    r = go("--ev", "--world", "arena", "--slam", "stereo", "--ev-fault", "--hold", "30",
           "--out", str(tmp_path / "o"))
    assert r.returncode == 2 and "--ev-fault needs a value" in r.stderr


def test_missing_px4_build_fails_with_hint(tmp_path):
    # self-review: checked before px4_env.sh, so the hint is right also on a
    # machine without px4_msgs or ROS 2 (where px4_env.sh would stop first)
    r = go("--sim", "sih", "--out", str(tmp_path / "o"),
           env={"PX4_BUILD": str(tmp_path / "no-build"),
                "LEARN_SLAM_PX4_MSGS": str(tmp_path / "no-msgs"),
                "LEARN_SLAM_ROS2": str(tmp_path / "no-ros")})
    assert r.returncode == 1
    assert "build_px4_sitl.sh" in r.stderr


def test_out_with_an_earlier_batch_is_refused(tmp_path):
    (tmp_path / "o" / "run1").mkdir(parents=True)
    (tmp_path / "o" / "run1" / "run.json").write_text("{}")
    r = go("--sim", "sih", "--out", str(tmp_path / "o"))
    assert r.returncode == 1 and "earlier batch" in r.stderr


def own_leftovers(out):
    r = subprocess.run(["pgrep", "-af", str(out)], capture_output=True, text=True)
    return [l for l in r.stdout.splitlines() if "pgrep" not in l]


@pytest.mark.skipif(not have_sitl, reason="needs PX4 SITL, the XRCE agent and px4_msgs built")
def test_sih_run_flies_records_and_leaves_nothing(tmp_path):
    out = tmp_path / "o"
    # self-review: a trailing slash put "<out>/" in the script's own command
    # line, and the leftover check (pgrep -f "<out>/") found the script itself
    r = go("--sim", "sih", "--runs", "1", "--out", str(out) + "/", "--timeout", "240", timeout=400)
    assert r.returncode == 0, r.stdout + r.stderr
    rj = json.loads((out / "run1" / "run.json").read_text())
    assert rj["status"] == "ok", rj
    assert rj["flight"]["result"] == "done"
    counts = rj["bag"]["topics"]
    assert counts["/fmu/out/vehicle_local_position_v1"] > 100
    assert counts["/fmu/out/vehicle_status_v1"] > 10
    assert (out / "run1" / "bag" / "metadata.yaml").exists()
    assert "pgrep: no process left behind" in r.stdout
    assert own_leftovers(out) == []


@pytest.mark.skipif(not have_sitl, reason="needs PX4 SITL, the XRCE agent and px4_msgs built")
def test_sih_run_that_times_out_is_recorded_and_cleaned_up(tmp_path):
    out = tmp_path / "o"
    r = go("--sim", "sih", "--runs", "1", "--out", str(out), "--timeout", "15", timeout=200)
    assert r.returncode == 0, r.stdout + r.stderr
    rj = json.loads((out / "run1" / "run.json").read_text())
    assert rj["status"] == "timeout"
    assert own_leftovers(out) == []


BRIDGE = REPO / "build" / "ros2" / "ros_gz" / "install" / "lib" / "ros_gz_bridge" / "parameter_bridge"
have_gz = have_sitl and shutil.which("gz") is not None and BRIDGE.exists() \
    and (PX4_BIN.parent / "px4-gz_bridge").exists()


@pytest.mark.skipif(not have_gz, reason="needs Gazebo Harmonic, PX4 built with the gz bridge, ros_gz")
def test_gz_run_flies_and_records_cameras_imu_and_truth(tmp_path):
    out = tmp_path / "o"
    r = go("--sim", "gz", "--runs", "1", "--out", str(out), "--timeout", "400", timeout=600)
    assert r.returncode == 0, r.stdout + r.stderr
    rj = json.loads((out / "run1" / "run.json").read_text())
    assert rj["status"] == "ok", rj
    counts = rj["bag"]["topics"]
    for t in ("/stereo/left/image_raw", "/stereo/right/image_raw", "/stereo/imu",
              "/model/x500_stereo_0/pose", "/clock", "/fmu/out/vehicle_local_position_v1"):
        assert counts.get(t, 0) > 100, (t, counts)
    meta = json.loads((out / "meta.json").read_text())
    assert len(meta["world_origin"]) == 3
    assert own_leftovers(out) == []

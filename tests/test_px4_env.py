"""Spec for scripts/build_px4_msgs.sh and scripts/px4_env.sh (ROADMAP step-4).

px4_msgs (release/1.17, fetched by setup_third_party.sh kind=source) is an
ament_cmake package; like ros2/learn_slam_orbslam3 it is built with plain
CMake against the ROS 2 Jazzy archive (no colcon there) and installed into
build/ros2/px4_msgs/install. px4_env.sh is ros2_env.sh plus that install's
local_setup.bash, so `source scripts/px4_env.sh` gives `import px4_msgs` and
the px4_msgs types to `ros2`, also under set -euo pipefail (ament's
local_setup.bash reads unset variables too). It exports the paths the
step-4 scripts use: PX4_BUILD (PX4's SITL build dir) and XRCE_AGENT (the
MicroXRCEAgent binary installed in third_party/opt/xrce_agent).
"""
from conftest import REPO, SCRIPTS, run


def fake_ros(tmp_path):
    ros = tmp_path / "ros"
    ros.mkdir()
    (ros / "setup.bash").write_text("true\n")
    return ros


def test_build_fails_with_hint_when_px4_msgs_not_fetched(tmp_path):
    r = run(["bash", SCRIPTS / "build_px4_msgs.sh"],
            env={"PX4_MSGS_DIR": str(tmp_path / "nope"), "LEARN_SLAM_ROS2": str(fake_ros(tmp_path))})
    assert r.returncode == 1
    assert "setup_third_party.sh px4_msgs" in r.stderr


def test_env_sources_the_install_under_set_u(tmp_path):
    inst = tmp_path / "inst"
    (inst / "share" / "px4_msgs").mkdir(parents=True)
    (inst / "share" / "px4_msgs" / "local_setup.bash").write_text(
        'echo "${AMENT_TRACE_SETUP_FILES:-}" >/dev/null; [ -z "$UNSET_X" ]; export FAKE_PX4_MSGS=yes\n')
    env = {"LEARN_SLAM_ROS2": str(fake_ros(tmp_path)), "LEARN_SLAM_PX4_MSGS": str(inst)}
    r = run(["bash", "-c", f'set -euo pipefail; source "{SCRIPTS / "px4_env.sh"}"; '
             'echo "$FAKE_PX4_MSGS $PX4_BUILD $XRCE_AGENT"; case $- in *u*) echo has-u;; esac'],
            env=env)
    assert r.returncode == 0, r.stderr
    words = r.stdout.split()
    assert words[0] == "yes"
    assert words[1] == str(REPO / "third_party" / "src" / "px4" / "build" / "px4_sitl_default")
    assert words[2] == str(REPO / "third_party" / "opt" / "xrce_agent" / "bin" / "MicroXRCEAgent")
    assert "has-u" in words


def test_env_without_px4_msgs_build_says_how_to_build_it(tmp_path):
    env = {"LEARN_SLAM_ROS2": str(fake_ros(tmp_path)), "LEARN_SLAM_PX4_MSGS": str(tmp_path / "nope")}
    r = run(["bash", "-c", f'source "{SCRIPTS / "px4_env.sh"}" || exit 7'], env=env)
    assert r.returncode == 7
    assert "build_px4_msgs.sh" in r.stderr


def test_env_adds_the_ros_gz_build_when_there(tmp_path):
    inst = tmp_path / "inst"
    (inst / "share" / "px4_msgs").mkdir(parents=True)
    (inst / "share" / "px4_msgs" / "local_setup.bash").write_text("true\n")
    rg = tmp_path / "rosgz"
    (rg / "lib").mkdir(parents=True)
    env = {"LEARN_SLAM_ROS2": str(fake_ros(tmp_path)), "LEARN_SLAM_PX4_MSGS": str(inst),
           "LEARN_SLAM_ROS_GZ": str(rg), "AMENT_PREFIX_PATH": "/x", "LD_LIBRARY_PATH": "/y",
           "PYTHONPATH": "/z"}
    r = run(["bash", "-c", f'set -euo pipefail; source "{SCRIPTS / "px4_env.sh"}"; '
             'echo "$AMENT_PREFIX_PATH|$LD_LIBRARY_PATH|$PYTHONPATH"'], env=env)
    assert r.returncode == 0, r.stderr
    a, l, p = r.stdout.strip().split("|")
    assert a.split(":")[0] == str(rg)
    assert l.split(":")[0] == str(rg / "lib")
    assert p.split(":")[0] == str(rg / "lib" / "python3.12" / "site-packages")
    # absent: nothing added, no error
    env["LEARN_SLAM_ROS_GZ"] = str(tmp_path / "none")
    r = run(["bash", "-c", f'source "{SCRIPTS / "px4_env.sh"}" && echo "$AMENT_PREFIX_PATH"'], env=env)
    assert r.returncode == 0 and str(tmp_path / "none") not in r.stdout

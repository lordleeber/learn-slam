"""Spec for the OpenVINS engine of the ROS 2 SLAM node (ROADMAP step-20):
build/ros2/learn_slam_orbslam3/openvins_node is the step-3 node (same
parameters, topics, ready file, idle exit, stats file, f_traj.txt) with
OpenVINS (step-15's ov_msckf) instead of ORB-SLAM3, so that
scripts/run_sitl_slam_ev_hold.sh can run it unchanged through its SLAM_NODE
variable:
- only mode stereo_inertial (OpenVINS is a VIO): anything else is refused at
  start (exit 1, a message naming the mode);
- vocabulary and settings (ORB-SLAM3's) are ignored; engine_config names the
  OpenVINS estimator_config.yaml, default sim/openvins/x500_stereo/;
- odometry: child_frame_id "imu0", T_world_imu with OpenVINS's global frame
  (gravity aligned, z up) as the world, from the first initialised frame
  on; the world never changes (no loop closure, no map reset), so with
  world_frame_epochs the frame_id stays "<world>/0";
- on the step-16 bag (out/s16_bags/run1, the square in the textured arena)
  it initialises at the take-off and tracks to the end (ATE against the IMU
  truth, through scripts/run_ros2_sim_replay.sh --node).
"""
import json
import os
import subprocess

import pytest

from conftest import REPO, SCRIPTS

NODE = REPO / "build" / "ros2" / "learn_slam_orbslam3" / "openvins_node"
ROS2 = REPO / "third_party" / "opt" / "ros2" / "setup.bash"
BAG = REPO / "out" / "s16_bags" / "run1" / "bag"
need_node = pytest.mark.skipif(not NODE.exists(), reason="openvins_node not built (scripts/build_ros2_pkgs.sh)")


def node(*params, timeout=60, cwd=None):
    args = " ".join(f"-p {p}" for p in params)
    cmd = f"source {SCRIPTS / 'ros2_env.sh'} >/dev/null && exec {NODE} --ros-args {args}"
    return subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=timeout, cwd=cwd)


@need_node
@pytest.mark.parametrize("mode", ["stereo", "mono", "mono_inertial"])
def test_only_stereo_inertial(mode, tmp_path):
    r = node(f"mode:={mode}", f"ready_file:={tmp_path / 'ready'}")
    assert r.returncode == 1, r.stdout + r.stderr
    # review: "stereo" and "mono" are substrings of the fixed text; name the mode it got
    assert "runs only mode stereo_inertial" in r.stderr and f"got {mode}\n" in r.stderr
    assert not (tmp_path / "ready").exists()


@need_node
def test_a_missing_config_is_refused(tmp_path):
    r = node("mode:=stereo_inertial", f"engine_config:={tmp_path / 'none.yaml'}")
    assert r.returncode == 1 and "none.yaml" in r.stderr


@need_node
@pytest.mark.skipif(not BAG.exists(), reason="needs the step-16 bag out/s16_bags/run1/bag")
def test_replay_of_the_step16_bag(tmp_path):
    out = tmp_path / "replay"
    r = subprocess.run(["bash", SCRIPTS / "run_ros2_sim_replay.sh", "--bags", str(BAG), "--runs", "1",
                        "--modes", "stereo_inertial", "--node", str(NODE), "--out", str(out)],
                       capture_output=True, text=True, timeout=900)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    run = out / "run1" / "stereo_inertial" / "run1"
    rj = json.loads((run / "run.json").read_text())
    assert rj["status"] == "ok", rj
    st = json.loads((run / "node_stats.json").read_text())
    assert st["map_changes"] == []                       # one world for the whole flight
    rows = (run / "odom.csv").read_text().splitlines()
    head, first = rows[0].split(","), rows[1].split(",")
    assert first[head.index("child_frame_id")] == "imu0"
    assert first[head.index("frame_id")] == "orbslam3_world"   # the replay leaves world_frame_epochs off
    # initialised at the take-off (truth 0.1 m up), within 2 s ...
    gt = [l.split() for l in (out / "run1" / "gt_imu.tum").read_text().splitlines() if l and l[0] != "#"]
    z0 = float(gt[0][3])
    t_up = next(float(r[0]) for r in gt if float(r[3]) > z0 + 0.1)
    t_first = int(first[head.index("stamp_ns")]) * 1e-9
    assert 0 <= t_first - t_up < 2.0, (t_up, t_first)
    # ... and from then on a pose for every frame
    # ... and from then on a pose for every frame until the touchdown (step-21:
    # on the ground, at rest with few features, the health check may stop it)
    t_down = next(float(r[0]) for r in reversed(gt) if float(r[3]) > z0 + 0.05)
    frames = [int(l.split(",")[0]) for l in (run / "images.csv").read_text().splitlines()[1:]]
    t0_ns = int(first[head.index("stamp_ns")])
    flying = [t for t in frames if t0_ns <= t <= t_down * 1e9]
    sent = {int(l.split(",")[0]) for l in rows[1:]}
    assert all(t in sent for t in flying), len([t for t in flying if t not in sent])
    assert st["odom_published"] == len(rows) - 1
    ev = rj["eval"]
    assert ev["final"]["ate_rmse_m"] < 0.3, ev["final"]

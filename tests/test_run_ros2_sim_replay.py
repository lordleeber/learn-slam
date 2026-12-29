"""Spec for scripts/run_ros2_sim_replay.sh (ROADMAP step-16, offline half).

"重播 step-16 錄的 bag（離線）→ SLAM 節點 → 獨立 recorder", N runs per
(bag, mode), measured at the recorder and evaluated against the Gazebo
truth in the same bag (tools/sim_truth.py + tools/eval_sim_slam.py), the
batch summarised by tools/summarize_sim_slam.py.
Tested with the step-3 fake engine (fake_slam_node: ORB-SLAM3's interface,
scripted poses, fake_engine.cpp) on a small Gazebo-shaped bag whose model
pose is built so that the left camera's optical frame IS the fake's T_w_c:
then the stereo run's ATE is ~0 only if the script, the node and the
truth agree on topics, frames and stamps.
"""
import json
import shutil
import subprocess

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import REPO, SCRIPTS, run

SCRIPT = SCRIPTS / "run_ros2_sim_replay.sh"
ROS2 = REPO / "third_party" / "opt" / "ros2" / "setup.bash"
have_ros2 = ROS2.exists()
N_IMG = 60


def T_w_c(s):   # fake_engine.cpp
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec([0, 0, 0.1 * s]).as_matrix()
    T[:3, 3] = [s, 0.5 * np.sin(s), 0.1]
    return T


def cam0_in_base():
    import importlib.util
    spec = importlib.util.spec_from_file_location("st", REPO / "tools" / "sim_truth.py")
    st = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(st)
    model = REPO / "sim/models/x500_stereo/model.sdf"
    base = st.base_link_in_model(model, [REPO / "sim/models", REPO / "third_party/src/px4/Tools/simulation/gz/models"])
    R, t = st.frame_offset(model.read_text(), "cam0", base=base)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def write_bag(path):
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS2_JAZZY)
    Img, Imu = ts.types["sensor_msgs/msg/Image"], ts.types["sensor_msgs/msg/Imu"]
    Pose, PS = ts.types["geometry_msgs/msg/Pose"], ts.types["geometry_msgs/msg/PoseStamped"]
    Hdr, Time = ts.types["std_msgs/msg/Header"], ts.types["builtin_interfaces/msg/Time"]
    V3, Q, P = ts.types["geometry_msgs/msg/Vector3"], ts.types["geometry_msgs/msg/Quaternion"], ts.types["geometry_msgs/msg/Point"]
    stamp = lambda t: Time(sec=int(t // 1_000_000_000), nanosec=int(t % 1_000_000_000))
    t0 = 10_000_000_000
    img_t = [t0 + 400_000_000]
    for i in range(N_IMG - 1):
        img_t.append(img_t[-1] + (48_000_000 if i % 2 else 52_000_000))
    msgs = []
    px = np.zeros((6, 8), np.uint8)
    for t in img_t:
        for cam in ("left", "right"):
            m = Img(header=Hdr(stamp=stamp(t), frame_id=f"{cam}_camera_link"), height=6, width=8,
                    encoding="mono8", is_bigendian=0, step=8, data=px.reshape(-1).copy())
            msgs.append((t, f"/stereo/{cam}/image_raw", m))
    cov = np.zeros(9)
    for t in range(t0, img_t[-1] + 100_000_000, 4_000_000):
        m = Imu(header=Hdr(stamp=stamp(t), frame_id="stereo_link"), orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0),
                orientation_covariance=cov.copy(), angular_velocity=V3(x=0.0, y=0.0, z=0.0),
                angular_velocity_covariance=cov.copy(), linear_acceleration=V3(x=0.0, y=0.0, z=9.8),
                linear_acceleration_covariance=cov.copy())
        msgs.append((t, "/stereo/imu", m))
    Tcb = np.linalg.inv(cam0_in_base())
    for t in range(t0, img_t[-1] + 100_000_000, 12_000_000):
        T = T_w_c((t - img_t[0]) / 1e9) @ Tcb     # base pose whose cam0 is the fake's T_w_c
        q = Rotation.from_matrix(T[:3, :3]).as_quat()
        m = PS(header=Hdr(stamp=stamp(t), frame_id="learn_slam_arena"),
               pose=Pose(position=P(x=T[0, 3], y=T[1, 3], z=T[2, 3]), orientation=Q(x=q[0], y=q[1], z=q[2], w=q[3])))
        msgs.append((t, "/model/x500_stereo_0/pose", m))
    msgs.sort(key=lambda x: x[0])
    with Writer(path, version=8) as w:
        conns = {}
        for t, topic, m in msgs:
            if topic not in conns:
                conns[topic] = w.add_connection(topic, m.__msgtype__, typestore=ts)
            w.write(conns[topic], t, ts.serialize_cdr(m, m.__msgtype__))
    return img_t


@pytest.fixture(scope="module")
def nodes(tmp_path_factory):
    if not have_ros2:
        pytest.skip("needs ROS 2 (setup_third_party.sh ros2)")
    b = tmp_path_factory.mktemp("build")
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return b


@pytest.fixture(scope="module")
def bags(tmp_path_factory):
    root = tmp_path_factory.mktemp("bags")
    for k in (1, 2):
        (root / f"run{k}").mkdir()
        img_t = write_bag(root / f"run{k}" / "bag")
    orb = root / "orbslam3"
    (orb / "Vocabulary").mkdir(parents=True)
    (orb / "Vocabulary" / "ORBvoc.txt").write_text("fake\n")
    return {"root": root, "img_t": img_t, "env": {"ORBSLAM3_DIR": str(orb)}}


def go(nodes, bags, tmp_path, *args, timeout=600):
    out = tmp_path / "out"
    r = run(["bash", SCRIPT, "--node", nodes / "fake_slam_node", "--idle-exit", "2", "--out", out, *args],
            env=bags["env"], timeout=timeout)
    return r, out


def test_stereo_replay_end_to_end_against_the_gazebo_truth(nodes, bags, tmp_path):
    r, out = go(nodes, bags, tmp_path, "--bags", bags["root"] / "run1" / "bag", "--runs", "1", "--modes", "stereo")
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    rj = json.loads((out / "run1" / "stereo" / "run1" / "run.json").read_text())
    assert rj["status"] == "ok", rj
    e = rj["eval"]
    # fake: frames 0, 1 not initialised, the rest published and received
    assert e["subscriber"]["received"] == N_IMG - 2 and e["subscriber"]["frames"] == N_IMG
    assert e["node"]["rx_cam0"] == N_IMG and e["node"]["rx_cam1"] == N_IMG
    assert e["final"]["ate_rmse_m"] < 1e-3 and e["final"]["n_matched"] == N_IMG - 2
    assert e["online"]["ate_rmse_m"] < 1e-3
    assert e["subscriber"]["latency_ms"]["median"] > 0
    s = json.loads((out / "summary.json").read_text())
    assert s["modes"]["stereo"]["ok"] == 1 and s["meta"]["kind"] == "replay"
    assert (out / "run1" / "gt_cam0.tum").is_file() and (out / "run1" / "gt_imu.tum").is_file()
    left = subprocess.run(["pgrep", "-af", str(out)], capture_output=True, text=True).stdout
    assert [l for l in left.splitlines() if "pgrep" not in l] == []


def test_two_bags_two_modes_two_runs_each(nodes, bags, tmp_path):
    r, out = go(nodes, bags, tmp_path, "--bags", f"{bags['root'] / 'run1' / 'bag'} {bags['root'] / 'run2' / 'bag'}",
                "--runs", "2", timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    s = json.loads((out / "summary.json").read_text())
    assert set(s["sources"]) == {"run1", "run2"}
    assert s["modes"]["stereo"]["runs"] == 4 and s["modes"]["stereo_inertial"]["runs"] == 4
    assert s["modes"]["stereo_inertial"]["ok"] == 4
    # the inertial run got the IMU (the fake logs nothing here, the node counts)
    rj = json.loads((out / "run2" / "stereo_inertial" / "run2" / "run.json").read_text())
    assert rj["eval"]["node"]["rx_imu"] > 0


def test_refuses_an_earlier_batch(nodes, bags, tmp_path):
    d = tmp_path / "out" / "run1" / "stereo" / "run1"
    d.mkdir(parents=True)
    (d / "run.json").write_text("{}")
    r, _ = go(nodes, bags, tmp_path, "--bags", bags["root"] / "run1" / "bag")
    assert r.returncode == 1 and "earlier batch" in r.stderr


@pytest.mark.parametrize("args", [[], ["--bags"], ["--bags", "x", "--runs", "0"], ["--bags", "x", "--modes", "mono"],
                                  ["--bags", "x", "--timeout", "1.5"], ["--bags", "x", "--bogus"]])
def test_usage_errors(args, tmp_path):
    r = run(["bash", SCRIPT, "--out", tmp_path / "o", *args], timeout=60)
    assert r.returncode == 2, r.stdout + r.stderr


def test_a_directory_that_is_not_a_bag_is_refused(tmp_path):
    (tmp_path / "run1" / "bag").mkdir(parents=True)
    r = run(["bash", SCRIPT, "--out", tmp_path / "o", "--bags", tmp_path / "run1" / "bag"], timeout=60)
    assert r.returncode == 1 and "not a ROS 2 bag" in r.stderr


def test_two_bags_with_the_same_parent_name_are_refused(tmp_path):
    for p in ("a/run1/bag", "b/run1/bag"):
        (tmp_path / p).mkdir(parents=True)
        (tmp_path / p / "metadata.yaml").write_text("x")
    r = run(["bash", SCRIPT, "--out", tmp_path / "o", "--bags", f"{tmp_path / 'a/run1/bag'} {tmp_path / 'b/run1/bag'}"], timeout=60)
    assert r.returncode == 1 and "two bags" in r.stderr


def test_script_is_strict():
    t = SCRIPT.read_text()
    assert "set -euo pipefail" in t and "setsid" in t and "install_traps" in t

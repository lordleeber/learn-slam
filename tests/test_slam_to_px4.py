"""Spec for tools/slam_to_px4.py (ROADMAP step-17): ORB-SLAM3's odometry
(the step-3 node, nav_msgs/Odometry) -> px4_msgs/VehicleOdometry on
/fmu/in/vehicle_visual_odometry.

The expected values do not come from the converter's own maths:
- PX4 v1.17.0 GZBridge::odometryCallback / rotateQuaternion (Gazebo's
  ENU/FLU odometry -> the NED/FRD that EKF2 fuses as "perfect vision", step-5)
  is copied below as gzbridge(); a Gazebo pose of base_link goes through
  both, and the converter's output must be GZBridge's up to the constant,
  heading-only transform that msg/versioned/VehicleOdometry.msg allows for
  POSE_FRAME_FRD ("constant arbitrary heading offset from True North. Z is
  down");
- the sensor extrinsics come from the model file through tools/sim_truth.py,
  the same as the step-16 truth;
- the fields: msg/versioned/VehicleOdometry.msg (timestamp_sample in us,
  NaN = invalid, Hamilton w,x,y,z body -> world, reset_counter uint8) and
  EKF2's ev_control.cpp (a reset_counter change = an EV reset).
"""
import importlib.util
import json
import math
import os
import shutil
import subprocess
import time

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import REPO, SCRIPTS, run

TOOL = REPO / "tools" / "slam_to_px4.py"
MODEL = REPO / "sim" / "models" / "x500_stereo" / "model.sdf"
PX4_MODELS = REPO / "third_party" / "src" / "px4" / "Tools" / "simulation" / "gz" / "models"


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


@pytest.fixture(scope="module")
def sp():
    return load("slam_to_px4", TOOL)


@pytest.fixture(scope="module")
def st():
    return load("sim_truth", REPO / "tools" / "sim_truth.py")


# ---- PX4 v1.17.0 src/modules/simulation/gz_bridge/GZBridge.cpp, by hand ----
def qmul(a, b):   # Hamilton, (w, x, y, z), as gz::math::Quaterniond::operator*
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
                     w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
                     w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qinv(q):
    return np.array([q[0], -q[1], -q[2], -q[3]]) / np.dot(q, q)


def gzbridge(p_enu, q_flu_to_enu):
    """odometryCallback: position (y, x, -z); rotateQuaternion:
    q_FRD_to_NED = q_ENU_to_NED * q_FLU_to_ENU * q_FLU_to_FRD.Inverse()."""
    q_flu_to_frd = np.array([0.0, 1.0, 0.0, 0.0])
    q_enu_to_ned = np.array([0.0, 0.70711, 0.70711, 0.0])
    q = qmul(qmul(q_enu_to_ned, q_flu_to_enu), qinv(q_flu_to_frd))
    return np.array([p_enu[1], p_enu[0], -p_enu[2]]), q / np.linalg.norm(q)


def wxyz_to_R(q):
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def T(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def random_flight(n, seed, level_start=True):
    """Base_link poses in Gazebo's ENU world: a level start, then tilts up
    to ~30 deg and any heading."""
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        yaw = rng.uniform(-math.pi, math.pi)
        tilt = (0.0, 0.0) if (k == 0 and level_start) else rng.uniform(-0.5, 0.5, 2)
        R = Rotation.from_euler("ZYX", [yaw, tilt[0], tilt[1]]).as_matrix()
        out.append(T(R, rng.uniform(-20, 20, 3) + [0, 0, 10]))
    return out


def sensor_in_base(st, frame):
    R, t = st.frame_offset(MODEL.read_text(), frame)   # base = identity: relative to base_link
    return T(R, t)


def check_against_gzbridge(sp, out_pos, out_q, poses_enu):
    """out_* (converter, FRD world E) vs GZBridge(poses) (NED): one constant
    transform E -> NED, heading only."""
    ned = [gzbridge(P[:3, 3], np.r_[Rotation.from_matrix(P[:3, :3]).as_quat()[[3, 0, 1, 2]]]) for P in poses_enu]
    R0 = wxyz_to_R(ned[0][1]) @ wxyz_to_R(out_q[0]).T        # R_N_E from the first sample
    t0 = ned[0][0] - R0 @ out_pos[0]
    assert np.allclose(R0[2], [0, 0, 1], atol=1e-6), "E and NED differ by more than a heading"
    for (pn, qn), p, q in zip(ned, out_pos, out_q):
        assert np.allclose(R0 @ p + t0, pn, atol=1e-4)
        assert np.allclose(R0 @ wxyz_to_R(q), wxyz_to_R(qn), atol=1e-4)
        assert abs(np.linalg.norm(q) - 1) < 1e-6 and q[0] >= 0
    return R0, t0


def test_gzbridge_copy_is_what_px4_does_for_a_known_pose():
    # facing north (ENU yaw +90 deg), level: NED yaw 0, i.e. q = identity
    q = np.r_[Rotation.from_euler("z", 90, degrees=True).as_quat()[[3, 0, 1, 2]]]
    p, qn = gzbridge(np.array([1.0, 2.0, 3.0]), q)
    assert np.allclose(p, [2, 1, -3]) and np.allclose(np.abs(qn), [1, 0, 0, 0], atol=1e-4)


def test_inertial_pose_matches_gzbridge_up_to_a_heading(sp, st):
    # stereo_inertial: the node gives T_w_imu, w gravity aligned and z up
    # (ORB-SLAM3 after IMU initialisation); take w = Gazebo's ENU
    Tbs = sensor_in_base(st, "imu")
    flight = random_flight(30, 1)
    conv = sp.Converter(world="flu", T_base_sensor=Tbs)
    outs = [conv.convert(P @ Tbs) for P in flight]
    R0, _ = check_against_gzbridge(sp, [o[0] for o in outs], [o[1] for o in outs], flight)
    assert np.allclose(R0, [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-6)   # x_E = east: w's x


def test_stereo_pose_matches_gzbridge_up_to_a_heading(sp, st):
    # stereo: the node gives T_w_cam0 (optical), w = the first camera frame;
    # E is the first body FRD frame, so a level start leaves only a heading
    Tbs = sensor_in_base(st, "cam0")
    flight = random_flight(30, 2)
    Tws0 = flight[0] @ Tbs
    conv = sp.Converter(world="sensor0", T_base_sensor=Tbs)
    outs = [conv.convert(np.linalg.inv(Tws0) @ P @ Tbs) for P in flight]
    _, t0 = check_against_gzbridge(sp, [o[0] for o in outs], [o[1] for o in outs], flight)
    assert np.allclose(outs[0][0], 0, atol=1e-9) and np.allclose(outs[0][1], [1, 0, 0, 0], atol=1e-9)
    assert np.allclose(t0, gzbridge(flight[0][:3, 3], [1, 0, 0, 0])[0], atol=1e-4)   # E's origin: base_link at the start


def test_a_tilted_start_is_a_tilted_frd_frame(sp, st):
    # the converter does not pretend: E inherits the start attitude; EKF2's
    # attitude error filter (ev_control.cpp) takes the whole rotation
    Tbs = sensor_in_base(st, "cam0")
    flight = random_flight(5, 3, level_start=False)
    conv = sp.Converter(world="sensor0", T_base_sensor=Tbs)
    outs = [conv.convert(np.linalg.inv(flight[0] @ Tbs) @ P @ Tbs) for P in flight]
    ned = [gzbridge(P[:3, 3], np.r_[Rotation.from_matrix(P[:3, :3]).as_quat()[[3, 0, 1, 2]]]) for P in flight]
    R0 = wxyz_to_R(ned[0][1]) @ wxyz_to_R(outs[0][1]).T
    assert not np.allclose(R0[2], [0, 0, 1], atol=1e-3)
    for (pn, qn), (p, q) in zip(ned, outs):
        assert np.allclose(R0 @ wxyz_to_R(q), wxyz_to_R(qn), atol=1e-4)


def test_message_fields(sp):
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4))
    m = conv.message(stamp_ns=12_345_678_901, frame_id="orbslam3_world/0", T_world_sensor=np.eye(4))
    assert m["timestamp"] == 0                    # PX4 stamps it on arrival (ucdr template)
    assert m["timestamp_sample"] == 12_345_678    # us, the image's time: floor, never in the future
    assert m["pose_frame"] == sp.POSE_FRAME_FRD == 2
    assert m["velocity_frame"] == 0 and all(math.isnan(v) for v in m["velocity"])
    assert all(math.isnan(v) for v in m["angular_velocity"])
    for k in ("position_variance", "orientation_variance", "velocity_variance"):
        assert all(math.isnan(v) for v in m[k])   # not estimated: EKF2 uses its parameters
    assert m["reset_counter"] == 0 and m["quality"] == 0
    assert np.allclose(m["q"], [1, 0, 0, 0]) and np.allclose(m["position"], 0)


def test_reset_counter_follows_the_world_epoch(sp):
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4))
    ids = ["orbslam3_world/0"] * 3 + ["orbslam3_world/1"] * 2 + ["orbslam3_world/3"]
    got = [conv.message(1000 * k, f, np.eye(4))["reset_counter"] for k, f in enumerate(ids)]
    assert got == [0, 0, 0, 1, 1, 2]
    assert conv.resets == [{"stamp_ns": 3000, "frame_id": "orbslam3_world/1", "reset_counter": 1},
                           {"stamp_ns": 5000, "frame_id": "orbslam3_world/3", "reset_counter": 2}]
    conv.reset_counter = 255
    assert conv.message(9000, "orbslam3_world/4", np.eye(4))["reset_counter"] == 0   # uint8


def test_a_frame_id_without_an_epoch_is_refused(sp):
    # without the node's world_frame_epochs a world change cannot be seen;
    # sending EKF2 such a stream would hide every jump (G16)
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4))
    with pytest.raises(sp.Fail):
        conv.message(0, "orbslam3_world", np.eye(4))


def test_sensor_frames_from_the_model(sp, st):
    for mode, frame, world in (("stereo", "cam0", "sensor0"), ("stereo_inertial", "imu", "flu")):
        c = sp.Converter.for_mode(mode, MODEL)
        assert c.world == world
        assert np.allclose(c.T_base_sensor, sensor_in_base(st, frame))
    with pytest.raises(sp.Fail):
        sp.Converter.for_mode("mono", MODEL)


def test_usage(sp):
    r = run(["python3", TOOL, "--mode", "nope"])
    assert r.returncode == 2
    r = run(["python3", TOOL, "--help"])
    assert r.returncode == 0 and "vehicle_visual_odometry" in r.stdout


# ---- the node's world epochs and the converter, over ROS 2 ----
ROS2 = REPO / "third_party" / "opt" / "ros2" / "setup.bash"
PX4_MSGS = REPO / "build" / "ros2" / "px4_msgs" / "install" / "share" / "px4_msgs" / "local_setup.bash"
have_ros = ROS2.exists() and PX4_MSGS.exists()

LISTENER = r'''
import json, sys, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleOdometry
out = open(sys.argv[1], "w")
rclpy.init()
n = Node("listener")
qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=100)   # PX4's reader (uxrce_dds_client/utilities.hpp)
def cb(m):
    out.write(json.dumps({"ts": m.timestamp, "tss": m.timestamp_sample, "rc": m.reset_counter,
                          "p": [float(v) for v in m.position], "q": [float(v) for v in m.q],
                          "pf": m.pose_frame}) + "\n"); out.flush()
n.create_subscription(VehicleOdometry, "/fmu/in/vehicle_visual_odometry", cb, qos)
open(sys.argv[2], "w").close()
try:
    rclpy.spin(n)
except Exception:
    pass
'''


@pytest.mark.skipif(not have_ros, reason="needs ROS 2 and px4_msgs (setup_third_party.sh ros2, build_px4_msgs.sh)")
def test_live_chain_with_the_fake_engine(tmp_path, sp, st):
    """fake_slam_node (world_frame_epochs, a map change at frame 20) <- the
    step-16 test bag; slam_to_px4.py; a listener with PX4's QoS. Every pose
    arrives once, stamped with its image, the reset counter steps exactly at
    the map change, and the pose is the fake's, converted."""
    t16 = load("t16", REPO / "tests" / "test_run_ros2_sim_replay.py")
    b = tmp_path / "build"
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    img_t = t16.write_bag(tmp_path / "bag")
    dom = str(40 + os.getpid() % 50)
    env = dict(os.environ, ROS_DOMAIN_ID=dom, ROS_LOG_DIR=str(tmp_path / "roslog"),
               LEARN_SLAM_FAKE_MAP_CHANGE="20")
    sh = lambda cmd: ["bash", "-c", f"source {SCRIPTS / 'px4_env.sh'} && exec {cmd}"]
    (tmp_path / "listener.py").write_text(LISTENER)
    procs = []
    try:
        procs.append(subprocess.Popen(sh(f"python3 {tmp_path / 'listener.py'} {tmp_path / 'got.jsonl'} {tmp_path / 'l.ready'}"),
                                      env=env, start_new_session=True))
        procs.append(subprocess.Popen(sh(
            f"python3 {TOOL} --mode stereo --model-sdf {MODEL} --ready-file {tmp_path / 'c.ready'} "
            f"--stats {tmp_path / 'conv.json'} --csv {tmp_path / 'sent.csv'}"), env=env, start_new_session=True,
            stdout=open(tmp_path / "conv.log", "w"), stderr=subprocess.STDOUT))
        procs.append(subprocess.Popen(sh(
            f"{b / 'fake_slam_node'} --ros-args -p mode:=stereo -p vocabulary:=x -p settings:=x "
            f"-p idle_exit_s:=2.0 -p world_frame_epochs:=true -p ready_file:={tmp_path / 'n.ready'} "
            f"-p stats_file:={tmp_path / 'node.json'} -p cam0_topic:=/stereo/left/image_raw "
            f"-p cam1_topic:=/stereo/right/image_raw -p imu_topic:=/stereo/imu"), env=env, start_new_session=True,
            stdout=open(tmp_path / "node.log", "w"), stderr=subprocess.STDOUT))
        for f in ("l.ready", "c.ready", "n.ready"):
            for _ in range(240):
                if (tmp_path / f).exists():
                    break
                time.sleep(0.25)
            assert (tmp_path / f).exists(), f + "\n" + (tmp_path / "conv.log").read_text()[-2000:]
        time.sleep(1.0)
        play = subprocess.run(sh(f"ros2 bag play {tmp_path / 'bag'} --topics /stereo/left/image_raw "
                                 "/stereo/right/image_raw /stereo/imu --delay 3 --disable-keyboard-controls"),
                              env=env, capture_output=True, text=True, timeout=120)
        assert play.returncode == 0, play.stderr[-2000:]
        procs[2].wait(timeout=60)     # the node's idle exit
        time.sleep(1.5)
    finally:
        for p in procs:
            if p.poll() is None:
                os.killpg(p.pid, 2)
        for p in procs:
            try:
                p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, 9)
    node = json.loads((tmp_path / "node.json").read_text())
    assert node["rx_cam0"] == len(img_t), node
    got = [json.loads(l) for l in (tmp_path / "got.jsonl").read_text().splitlines()]
    assert node["odom_published"] == len(img_t) - 2 == len(got)          # fake: frames 0, 1 not initialised
    assert [g["tss"] for g in got] == [t // 1000 for t in img_t[2:]]
    assert all(g["ts"] == 0 and g["pf"] == 2 for g in got)              # 0: PX4 stamps it on arrival
    rc = [g["rc"] for g in got]
    k = rc.index(1)
    assert rc == [0] * k + [1] * (len(rc) - k) and img_t[2 + k] == img_t[20]
    conv = json.loads((tmp_path / "conv.json").read_text())
    assert conv["received"] == conv["sent"] == len(got) and conv["resets"][0]["stamp_ns"] == img_t[20]
    # the converted pose: the fake's T_w_c after the change (fake_engine.cpp), world = its first frame
    Tbs = sensor_in_base(st, "cam0")
    c = sp.Converter(world="sensor0", T_base_sensor=Tbs)
    s = lambda t: (t - img_t[0]) / 1e9
    for g, t in zip(got[k:], img_t[2 + k:]):
        p, q = c.convert(t16.T_w_c(s(t)))
        assert np.allclose(g["p"], p, atol=1e-5) and np.allclose(g["q"], q, atol=1e-5)


def test_a_bad_message_is_counted_not_fatal(sp):
    # review: an exception in the callback used to end rclpy.spin, and the
    # converter exited 0 with EKF2 left without vision for the rest of the flight
    from types import SimpleNamespace as NS
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4))
    stats = sp.new_stats(conv, "stereo_inertial")
    pose = lambda w: NS(position=NS(x=1.0, y=2.0, z=3.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=w))
    msg = lambda w, f="orbslam3_world/0": NS(header=NS(stamp=NS(sec=1, nanosec=0), frame_id=f), pose=NS(pose=pose(w)))
    assert sp.handle(conv, stats, msg(1.0)) is not None
    assert sp.handle(conv, stats, msg(0.0)) is None            # zero quaternion: scipy refuses it
    assert sp.handle(conv, stats, msg(1.0, "orbslam3_world")) is None   # no epoch
    assert sp.handle(conv, stats, msg(1.0)) is not None
    assert stats["received"] == 4 and stats["sent"] == 0 and stats["refused"] == 1
    assert stats["errors"] == 1 and stats["first_error"]


def test_the_model_cameras_need_no_rectification(st):
    # review: the node's stereo pose is the RECTIFIED left camera (cam0_rect);
    # the converter takes the model's left camera. They are the same only if
    # the two cameras are parallel and side by side (ORB-SLAM3 then
    # rectifies with the identity, step-16: "after rectification" = the K)
    sdf = MODEL.read_text()
    Rl, tl = st.link_pose(sdf, "left_camera_link", "stereo_link")
    Rr, tr = st.link_pose(sdf, "right_camera_link", "stereo_link")
    assert np.allclose(Rl, Rr) and np.allclose(Rl, np.eye(3))
    assert np.allclose((tl - tr)[[0, 2]], 0) and abs(tl[1] - tr[1]) == pytest.approx(0.12)
    assert np.allclose(st.sensor_pose(sdf, "left_camera_link", "left")[0],
                       st.sensor_pose(sdf, "right_camera_link", "right")[0])


# ---- step-19: fault injection (ROADMAP step-19) ------------------------------
# "時間戳偏移 +100 ms、相機外參旋轉 +2°、影像中斷 3 秒": the converter can
# add each on purpose, so the final chain's response can be measured.

def test_time_offset_moves_only_timestamp_sample(sp):
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4), fault=sp.Fault(dt_ms=100))
    m = conv.message(stamp_ns=12_345_678_901, frame_id="w/0", T_world_sensor=np.eye(4))
    assert m["timestamp_sample"] == 12_345_678 + 100_000
    assert m["timestamp"] == 0
    neg = sp.Converter(world="flu", T_base_sensor=np.eye(4), fault=sp.Fault(dt_ms=-20.5))
    assert neg.message(1_000_000_000, "w/0", np.eye(4))["timestamp_sample"] == 1_000_000 - 20_500


def test_extrinsic_rotation_is_what_the_converter_believes(sp, st):
    # the camera really sits at T_B_S; the converter is told it is turned by
    # 2 deg about the body's y axis (through the camera's centre)
    good = sp.Converter.for_mode("stereo", MODEL)
    bad = sp.Converter.for_mode("stereo", MODEL, fault=sp.Fault(rot_deg=2.0, rot_axis="y"))
    D = Rotation.from_euler("y", 2.0, degrees=True).as_matrix()
    assert np.allclose(bad.T_base_sensor[:3, :3], D @ good.T_base_sensor[:3, :3])
    assert np.allclose(bad.T_base_sensor[:3, 3], good.T_base_sensor[:3, 3])
    # the same as building the converter from that wrong extrinsic directly
    ref = sp.Converter("sensor0", bad.T_base_sensor)
    Tws = T(Rotation.from_euler("xyz", [0.1, -0.2, 0.3]).as_matrix(), [1.0, 2.0, 3.0])
    for a, b in zip(bad.convert(Tws), ref.convert(Tws)):
        assert np.allclose(a, b)
    # and it is a real change
    assert not np.allclose(bad.convert(Tws)[1], good.convert(Tws)[1])


def test_dropout_sends_nothing_in_its_window_and_keeps_the_epochs(sp):
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4), fault=sp.Fault(drop_at_s=80.0, drop_s=3.0))
    s = 1_000_000_000
    assert conv.message(79.95 * s, "w/0", np.eye(4)) is not None
    assert conv.message(80.0 * s, "w/0", np.eye(4)) is None
    assert conv.message(81.0 * s, "w/1", np.eye(4)) is None     # a world change inside the gap
    m = conv.message(83.0 * s, "w/1", np.eye(4))
    assert m is not None and m["reset_counter"] == 1             # not lost
    assert conv.dropped == 2


def test_handle_counts_the_dropped(sp):
    from types import SimpleNamespace as NS
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4), fault=sp.Fault(drop_at_s=1.0, drop_s=1.0))
    stats = sp.new_stats(conv, "stereo")
    msg = lambda sec: NS(header=NS(stamp=NS(sec=sec, nanosec=0), frame_id="w/0"),
                         pose=NS(pose=NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))))
    assert sp.handle(conv, stats, msg(0)) is not None
    assert sp.handle(conv, stats, msg(1)) is None
    assert stats["dropped"] == 1 and stats["errors"] == 0 and stats["refused"] == 0
    assert stats["fault"] == {"dt_ms": 0.0, "rot_deg": 0.0, "rot_axis": "y", "drop_at_s": 1.0, "drop_s": 1.0}


@pytest.mark.parametrize("args", [["--fault-dt-ms", "x"], ["--fault-rot-deg", "nan"],
                                  ["--fault-rot-axis", "w", "--fault-rot-deg", "2"],
                                  ["--fault-drop", "80"], ["--fault-drop", "80:0"], ["--fault-drop", "-1:3"]])
def test_fault_usage_errors(args):
    r = run(["python3", TOOL, "--mode", "stereo", *args])
    assert r.returncode == 2, r.stderr


def test_a_negative_shifted_stamp_is_refused_not_fatal(sp):
    # review: a uint64 field cannot take it, and the publish callback is
    # outside handle()'s safety net, so the converter would stop for good
    from types import SimpleNamespace as NS
    conv = sp.Converter(world="flu", T_base_sensor=np.eye(4), fault=sp.Fault(dt_ms=-5000))
    stats = sp.new_stats(conv, "stereo")
    msg = lambda sec: NS(header=NS(stamp=NS(sec=sec, nanosec=0), frame_id="w/0"),
                         pose=NS(pose=NS(position=NS(x=0.0, y=0.0, z=0.0), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))))
    assert sp.handle(conv, stats, msg(1)) is None
    assert stats["refused"] == 1
    d = sp.handle(conv, stats, msg(6))
    assert d is not None and d["timestamp_sample"] == 1_000_000


# ---- step-21: re-sync the heading once the EKF's has converged ------------------
# EKF2 rotates FRD vision into its frame with q_ekf * q_ev^-1, captured when
# the fusion starts or reset_counter changes, then low-passed slowly
# (step-17: captured 6 deg wrong on the ground, still 3.6-4.7 deg wrong at
# the end). HeadingSync watches off = EKF yaw - vision yaw; when it has
# moved more than thr_deg away from the value at the last capture and has
# been steady (spread <= tol_deg over steady_s), the converter adds 1 to
# reset_counter, so EKF2 captures the converged heading. tol 1 deg: while
# EKF2 still holds the wrong heading the offset keeps creeping (s21_ev_st:
# 0.3-0.7 deg per 2 s after the square's start), and 0.3 deg only let the
# sync through 18 s later; standing and hovering it moves 0.05-0.22 deg.

def yaw_R(deg):
    return Rotation.from_euler("z", deg, degrees=True).as_matrix()


def feed(conv, ekf_yaw_deg, n=200, t0=0.0, dt=0.05, epoch=0):
    """n vision messages, body yaw 0 in E (FRD), the EKF at ekf_yaw_deg(t)."""
    out = []
    for k in range(n):
        t = t0 + k * dt
        h = math.radians(ekf_yaw_deg(t)) / 2
        conv.ekf_attitude(t, [math.cos(h), 0.0, 0.0, math.sin(h)])
        T = np.eye(4)
        out.append(conv.message(int(t * 1e9), f"orbslam3_world/{epoch}", T))
    return out


def test_heading_sync_off_by_default(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4))
    ms = feed(conv, lambda t: 6.0 if t < 5 else 0.0, n=400)
    assert {m["reset_counter"] for m in ms} == {0}


def test_a_steady_offset_needs_no_sync(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    ms = feed(conv, lambda t: 6.0, n=400)
    assert {m["reset_counter"] for m in ms} == {0}
    assert conv.heading_syncs == []


def test_a_converged_heading_is_synced_once(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    # 6 deg on the ground, converges to 0 in 1 s at t = 5 s (the square's start, step-17)
    ms = feed(conv, lambda t: 6.0 if t < 5 else max(0.0, 6.0 - 6.0 * (t - 5)), n=600)
    rc = [m["reset_counter"] for m in ms]
    assert rc[0] == 0 and rc[-1] == 1                     # one sync
    first = rc.index(1) * 0.05
    assert 7.5 <= first <= 8.5                            # once the 2 s window is within tol of it
    (s,) = conv.heading_syncs
    assert s["offset_change_deg"] == pytest.approx(-6.0, abs=0.1)
    assert conv.resets[-1]["reason"] == "heading"


def test_no_sync_while_the_offset_still_moves(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    ms = feed(conv, lambda t: 6.0 - 1.0 * t, n=200)       # drifting 1 deg/s, never steady
    assert {m["reset_counter"] for m in ms} == {0}


def test_a_world_change_recaptures_the_heading(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    feed(conv, lambda t: 6.0, n=100)
    ms = feed(conv, lambda t: 0.0, n=200, t0=5.0, epoch=1)  # new world: EKF2 captures 0 then
    assert {m["reset_counter"] for m in ms} == {1}          # the epoch's reset only
    assert conv.heading_syncs == []


def test_a_slow_creep_after_convergence_is_steady_enough(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    # converged at 5 s to 0, then creeping 0.3 deg/s (0.6 deg per 2 s)
    ms = feed(conv, lambda t: 6.0 if t < 4 else 0.3 * (t - 5) if t >= 5 else 6.0 - 6.0 * (t - 4), n=200)
    rc = [m["reset_counter"] for m in ms]
    assert rc[-1] >= 1 and rc.index(1) * 0.05 <= 7.5


F_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def vision_T(R_E_body):
    """The odometry pose whose FRD pose in E is R_E_body (world sensor0, T_base_sensor I:
    R_E_F = F R F)."""
    T = np.eye(4)
    T[:3, :3] = F_FLU_FRD @ R_E_body @ F_FLU_FRD
    return T


def test_the_ekf_attitude_is_taken_at_the_image_time(sp):
    # review of the first flights: the newest attitude is ~90 ms later than
    # the image; a yaw turning at 30 deg/s then looks like a 2.7 deg offset
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    for k in range(200):
        t = k * 0.05
        for j in range(5):   # the EKF at 100 Hz, 90 ms ahead of the image being converted
            ta = t + 0.09 + j * 0.01
            h = math.radians(30.0 * ta) / 2
            conv.ekf_attitude(ta, [math.cos(h), 0.0, 0.0, math.sin(h)])
        conv.message(int(t * 1e9), "orbslam3_world/0",
                     vision_T(Rotation.from_euler("z", 30.0 * t, degrees=True).as_matrix()))
    assert conv.heading_syncs == []
    assert conv.hs_captured == pytest.approx(0.0, abs=0.5)


def test_tilt_does_not_look_like_heading(sp):
    # the same tilt on both sides: q_ekf * q_ev^-1 has no yaw
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    for k in range(200):
        t = k * 0.05
        R = Rotation.from_euler("zyx", [6.0, 25.0 * math.sin(t), 20.0 * math.cos(t)], degrees=True)
        x, y, z, w = R.as_quat()
        conv.ekf_attitude(t, [w, x, y, z])
        # vision: the same attitude in a world turned 6 deg (E = NED turned by -6 deg about z)
        conv.message(int(t * 1e9), "orbslam3_world/0",
                     vision_T((Rotation.from_euler("z", -6.0, degrees=True) * R).as_matrix()))
    assert conv.heading_syncs == []
    assert conv.hs_captured == pytest.approx(6.0, abs=0.1)


def test_a_second_sync_can_follow_soon(sp):
    # s21_ev_st3: a first sync on the slow drift before the square (-1 deg at
    # 17 s), then the square's -6 deg; with 10 s between syncs the second
    # came at 27 s, the EKF error 0.18-0.27 m in those runs, 0.06-0.07 m
    # where the first sync came at the convergence
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    feed(conv, lambda t: 6.0 if t < 1 else 4.8 if t < 5 else 0.0, n=200)
    assert [round(s["stamp_ns"] * 1e-9) for s in conv.heading_syncs] == [3, 7]


def test_syncs_are_at_least_min_interval_apart(sp):
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0,
                        heading_sync_min_interval_s=10.0)
    feed(conv, lambda t: 0.0 if t < 1 else 3.0 if t < 6 else 6.0, n=250)   # two steps 5 s apart, 12.5 s
    assert len(conv.heading_syncs) == 1



def test_the_reference_is_taken_when_ekf2_starts_fusing(sp):
    # review (step-21): EKF2 captures q_ekf * q_ev^-1 when its EV fusion
    # starts, not when the converter first saw an attitude. Off before it
    # fuses, captured at its start, again after it stopped and restarted.
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0)
    conv.ekf_ev_fusing(False)
    feed(conv, lambda t: 96.0, n=40)                           # the EKF before its yaw alignment
    assert conv.hs_captured is None
    conv.ekf_ev_fusing(True)
    feed(conv, lambda t: 6.0, n=100, t0=2.0)                   # aligned, fusing: captured 6
    assert conv.hs_captured == pytest.approx(6.0)
    assert conv.heading_syncs == []
    conv.ekf_ev_fusing(False)
    feed(conv, lambda t: 2.0, n=20, t0=7.0)
    conv.ekf_ev_fusing(True)                                   # restarted: EKF2 captured 2 then
    feed(conv, lambda t: 2.0, n=100, t0=8.0)
    assert conv.hs_captured == pytest.approx(2.0)
    assert conv.heading_syncs == []


def test_heading_is_compared_at_the_time_sent_under_a_time_fault(sp):
    # review: with --fault-dt-ms EKF2 fuses (and captures the heading) at the
    # shifted timestamp_sample, so the EKF attitude is taken there, not at the
    # image time
    conv = sp.Converter(world="sensor0", T_base_sensor=np.eye(4), heading_sync_deg=1.0,
                        fault=sp.Fault(dt_ms=100))
    for k in range(121):                                  # EKF yaw 10 deg/s, 0 .. 1.2 s
        t = k * 0.01
        h = math.radians(10.0 * t) / 2
        conv.ekf_attitude(t, [math.cos(h), 0.0, 0.0, math.sin(h)])
    conv.message(int(1.0e9), "orbslam3_world/0", np.eye(4))   # sent with timestamp_sample 1.1 s
    assert conv.hs_captured == pytest.approx(11.0, abs=0.2)

#!/usr/bin/env python3
"""slam_to_px4.py — ORB-SLAM3's odometry (the step-3 node) to PX4's external
vision input (ROADMAP step-17, G7, G8, G15, G16).

In:  nav_msgs/Odometry, default /learn_slam/orbslam3/odom (RELIABLE, as the
     node publishes): header.stamp = the image's time, pose = T_world_sensor
     with sensor = the rectified left camera (optical: x right, y down,
     z forward) in stereo mode or the IMU (stereo_link, x forward, y left,
     z up) in stereo_inertial mode (node.cpp). header.frame_id must end in
     "/<epoch>": the node's world_frame_epochs counts ORB-SLAM3's world
     changes (IMU initialisation and its refinements, loop closure, map
     merge, a new map; G16).
Out: px4_msgs/VehicleOdometry on /fmu/in/vehicle_visual_odometry
     (BEST_EFFORT, VOLATILE: PX4's reader, uxrce_dds_client/utilities.hpp),
     fields per msg/versioned/VehicleOdometry.msg of PX4 v1.17.0:
  pose_frame        POSE_FRAME_FRD: the SLAM world has no north. Its heading
                    is wherever the camera looked at start-up (stereo) or
                    what ORB-SLAM3 chose at IMU initialisation; "constant
                    arbitrary heading offset from True North. Z is down".
                    EKF2 (ev_pos_control.cpp) rotates FRD positions into its
                    own frame with its attitude-error filter
                    (ev_control.cpp: q_ekf * q_ev^-1), so it needs no north;
                    claiming NED would make it fuse a wrong heading.
  position, q       base_link (body FRD) in the FRD world E:
                    T_E_F = T_W_E^-1 * T_W_S * T_B_S^-1 * T_B_F,
                    T_B_S from the model file (tools/sim_truth.py, the same
                    extrinsics as the truth), T_B_F = diag(1,-1,-1) (FLU ->
                    FRD); E = the first body FRD frame in stereo mode
                    (ORB-SLAM3's stereo world is the first camera),
                    W with y and z flipped in stereo_inertial mode (W is
                    gravity aligned, z up). q: Hamilton (w,x,y,z), body ->
                    world, w >= 0.
  timestamp_sample  the image's time in us (floor). In SITL with lockstep,
                    PX4's clock IS Gazebo's (GZBridge::clockCallback sets
                    CLOCK_MONOTONIC to the sim time) and the image stamp is
                    Gazebo's too, so they match only with UXRCE_DDS_SYNCT 0:
                    with it on, uxrce_dds_client subtracts the agent-clock
                    offset (Tools/msg/templates/ucdr/msg.h.em), which tracks
                    the agent's wall clock (real-time factor ~0.4 here).
                    EKF2_EV_DELAY 0: the stamp already is the capture time.
  timestamp         0: PX4 puts its own time of arrival (msg.h.em).
  velocity*, angular_velocity, *_variance: NaN = not estimated (the node
                    gives none); EKF2 then uses EKF2_EV*_NOISE. velocity_frame
                    UNKNOWN: with NaN velocity EKF2 ignores it.
  reset_counter     +1 (uint8) whenever the world epoch changes: EKF2
                    (ev_control.cpp, ev_pos_control.cpp) then resets its EV
                    position bias (GPS fused) or its position (no GPS), and
                    its attitude-error filter, instead of fusing the jump.
  quality           0 (unused by EKF2 with EKF2_EV_QMIN 0).

Heading sync (step-21, --heading-sync-deg D, off by default): EKF2 captures
q_ekf * q_ev^-1 when the fusion starts or reset_counter changes and then
follows it only slowly, so a vision stream started before the EKF's heading
converged keeps that error (step-17: 6 deg on the ground, 3.6-4.7 deg at
the end of the flight). With D > 0 the converter subscribes to
/fmu/out/vehicle_attitude and watches off = the yaw of q_ekf * q_ev^-1 (as
EKF2's own filter), q_ekf the EKF's attitude AT THE IMAGE'S TIME (nearest
sample within 30 ms of timestamp_sample, both on PX4's clock): the newest
attitude is ~90 ms later than the image, and on step-17's 10 m/s square
that made off jump 2-8 deg per 2 s (0.2-0.7 deg with the matched time).
The reference is taken where EKF2 takes its own: at the start of its EV
position fusion (cs_ev_pos of /fmu/out/estimator_status_flags going true;
nothing is compared while it is false), and again at each world change;
when off has moved more than D deg from its value at the
last capture and has been steady (spread <= 1 deg) for 2 s, at least
3 s after the previous sync, it adds 1 to reset_counter: EKF2 captures the
converged heading (and resets its EV position bias, or with no GPS its
position to the vision's). --stats lists them under heading_syncs.

Usage: slam_to_px4.py --mode stereo|stereo_inertial [--model-sdf PATH]
           [--models-path DIRS] [--in-topic T] [--out-topic T]
           [--csv FILE] [--stats FILE] [--ready-file FILE]
           [--fault-dt-ms MS] [--fault-rot-deg A [--fault-rot-axis x|y|z]]
           [--fault-drop AT_S:DUR_S] [--heading-sync-deg D]
  --fault-*: step-19's injected faults (class Fault), off by default.
  --csv: one line per message sent (what PX4 got; timestamp_sample_us
  includes --fault-dt-ms, which PX4 then caps at its arrival); --stats: JSON written
  on exit (received, sent, resets with their stamps, refused = no world
  epoch, errors = any other bad message; neither stops the stream;
  dropped = held back by --fault-drop, and the faults themselves).
Exit: 0 (SIGINT ends it), 1 input error or the ROS executor failed, 2 usage error.
"""
import argparse
import importlib.util
import json
import math
import signal
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
POSE_FRAME_FRD = 2
VELOCITY_FRAME_UNKNOWN = 0
R_FLU_FRD = np.diag([1.0, -1.0, -1.0])     # FRD axes in FLU (and back: its own inverse)


class Fail(Exception):
    pass


def _sim_truth():
    spec = importlib.util.spec_from_file_location("sim_truth", REPO / "tools" / "sim_truth.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _T(R, t):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = R, t
    return M


def quat_wxyz(R):
    """Hamilton (w, x, y, z) of a rotation matrix, w >= 0."""
    from scipy.spatial.transform import Rotation
    x, y, z, w = Rotation.from_matrix(R).as_quat()
    q = np.array([w, x, y, z])
    return -q if q[0] < 0 else q


def epoch_of(frame_id):
    head, sep, tail = frame_id.rpartition("/")
    if not sep or not tail.isdigit():
        raise Fail(f"frame_id '{frame_id}' has no world epoch: start the node with "
                   "world_frame_epochs:=true, or a world change would go to EKF2 as motion")
    return int(tail)


class Fault:
    """Faults injected on purpose (ROADMAP step-19), all off by default:
    dt_ms     added to timestamp_sample (the pose claims to be that much later);
    rot_deg   the converter believes the sensor is turned by this much about
              the body (FLU) axis rot_axis, through the sensor's centre:
              R_B_S' = D R_B_S, p unchanged (as perturb_openvins_config.py);
    drop_at_s, drop_s  nothing is sent for image stamps in
              [drop_at_s, drop_at_s + drop_s) (simulated seconds, Gazebo's
              clock = PX4's in lockstep); world epochs are still followed."""

    def __init__(self, dt_ms=0.0, rot_deg=0.0, rot_axis="y", drop_at_s=None, drop_s=0.0):
        for name, v in (("dt_ms", dt_ms), ("rot_deg", rot_deg), ("drop_s", drop_s)):
            if not math.isfinite(float(v)):
                raise Fail(f"fault {name} must be finite")
        if rot_axis not in ("x", "y", "z"):
            raise Fail("fault rot_axis must be x, y or z")
        if drop_at_s is not None and (not math.isfinite(float(drop_at_s)) or drop_at_s < 0 or drop_s <= 0):
            raise Fail("fault drop needs a start >= 0 s and a length > 0 s")
        self.dt_ms, self.rot_deg, self.rot_axis = float(dt_ms), float(rot_deg), rot_axis
        self.drop_at_s = None if drop_at_s is None else float(drop_at_s)
        self.drop_s = float(drop_s)

    def as_dict(self):
        return {"dt_ms": self.dt_ms, "rot_deg": self.rot_deg, "rot_axis": self.rot_axis,
                "drop_at_s": self.drop_at_s, "drop_s": self.drop_s}

    def rotation(self):
        a = math.radians(self.rot_deg)
        c, s_ = math.cos(a), math.sin(a)
        return {"x": np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]]),
                "y": np.array([[c, 0, s_], [0, 1, 0], [-s_, 0, c]]),
                "z": np.array([[c, -s_, 0], [s_, c, 0], [0, 0, 1]])}[self.rot_axis]

    def dropped(self, stamp_ns):
        if self.drop_at_s is None:
            return False
        t = stamp_ns * 1e-9
        return self.drop_at_s <= t < self.drop_at_s + self.drop_s


def _wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


class Converter:
    def __init__(self, world, T_base_sensor, fault=None, heading_sync_deg=0.0, heading_sync_steady_s=2.0,
                 heading_sync_tol_deg=1.0, heading_sync_min_interval_s=3.0):
        if world not in ("flu", "sensor0"):
            raise Fail(f"unknown world convention {world}")
        self.world = world
        self.fault = fault or Fault()
        self.T_base_sensor = np.asarray(T_base_sensor, float).copy()
        if self.fault.rot_deg:
            self.T_base_sensor[:3, :3] = self.fault.rotation() @ self.T_base_sensor[:3, :3]
        self.dropped = 0
        T_BF = _T(R_FLU_FRD, np.zeros(3))
        if world == "flu":
            self.T_W_E = _T(R_FLU_FRD, np.zeros(3))
        else:   # the world is the sensor at the first frame; E = the body FRD frame then
            self.T_W_E = np.linalg.inv(self.T_base_sensor) @ T_BF
        self._post = np.linalg.inv(self.T_base_sensor) @ T_BF
        self._pre = np.linalg.inv(self.T_W_E)
        self.epoch = None
        self.reset_counter = 0
        self.resets = []
        if not (math.isfinite(heading_sync_deg) and heading_sync_deg >= 0):
            raise Fail("heading_sync_deg must be >= 0 (0 = off)")
        self.hs_deg, self.hs_steady, self.hs_tol = float(heading_sync_deg), heading_sync_steady_s, heading_sync_tol_deg
        self.hs_min_interval = heading_sync_min_interval_s
        self.ekf_att = []            # (t_s, q wxyz) of vehicle_attitude, the last 2 s
        self.ekf_fusing = None       # cs_ev_pos; None = not known (no flags subscription: assume fusing)
        self.hs_captured = None      # deg, off when EKF2 last captured
        self.hs_hist = []            # (t, off) since the last capture
        self.hs_last = -math.inf
        self.heading_syncs = []

    def ekf_attitude(self, t_s, q_wxyz):
        """One /fmu/out/vehicle_attitude sample: PX4 time [s], q (w, x, y, z) body FRD -> NED."""
        self.ekf_att.append((float(t_s), np.asarray(q_wxyz, float)))
        while self.ekf_att and self.ekf_att[0][0] < t_s - 2.0:
            self.ekf_att.pop(0)

    def ekf_ev_fusing(self, fusing):
        """cs_ev_pos from /fmu/out/estimator_status_flags: EKF2 captures its
        heading when it starts fusing, so the reference is dropped while it
        does not and taken again at the next start (review)."""
        fusing = bool(fusing)
        if not fusing:
            self.hs_captured, self.hs_hist = None, []
        self.ekf_fusing = fusing

    def _ekf_q_at(self, t):
        if not self.ekf_att:
            return None
        ts, q = min(self.ekf_att, key=lambda a: abs(a[0] - t))
        return q if abs(ts - t) <= 0.03 else None

    def _heading_sync(self, t, q):
        """True when reset_counter should step now (see the module doc)."""
        if not self.hs_deg or self.ekf_fusing is False:
            return False
        qk = self._ekf_q_at(t)
        if qk is None:
            return False
        from scipy.spatial.transform import Rotation
        D = (Rotation.from_quat([*qk[1:], qk[0]]) * Rotation.from_quat([*q[1:], q[0]]).inv()).as_matrix()
        off = math.degrees(math.atan2(D[1, 0], D[0, 0]))
        if self.hs_captured is None:
            self.hs_captured, self.hs_hist = off, []
            return False
        self.hs_hist = [(a, b) for a, b in self.hs_hist if a >= t - self.hs_steady - 1.0] + [(t, off)]
        win = [b for a, b in self.hs_hist if a >= t - self.hs_steady]
        covered = self.hs_hist[0][0] <= t - self.hs_steady
        change = _wrap_deg(off - self.hs_captured)
        spread = max(_wrap_deg(b - off) for b in win) - min(_wrap_deg(b - off) for b in win)
        if abs(change) > self.hs_deg and covered and spread <= self.hs_tol and t - self.hs_last >= self.hs_min_interval:
            self.heading_syncs.append({"stamp_ns": int(round(t * 1e9)), "offset_change_deg": round(change, 3),
                                       "offset_deg": round(off, 3)})
            self.hs_captured, self.hs_hist, self.hs_last = off, [], t
            return True
        return False

    @classmethod
    def for_mode(cls, mode, model_sdf, models_path=None, fault=None, heading_sync_deg=0.0):
        frame = {"stereo": "cam0", "stereo_inertial": "imu"}.get(mode)
        if frame is None:
            raise Fail(f"mode {mode}: only stereo and stereo_inertial (G11)")
        st = _sim_truth()
        R, t = st.frame_offset(Path(model_sdf).read_text(), frame)   # relative to base_link
        return cls("sensor0" if mode == "stereo" else "flu", _T(R, t), fault, heading_sync_deg=heading_sync_deg)

    def convert(self, T_world_sensor):
        """(position, q) of base_link FRD in E."""
        T = self._pre @ np.asarray(T_world_sensor, float) @ self._post
        return T[:3, 3].copy(), quat_wxyz(T[:3, :3])

    def message(self, stamp_ns, frame_id, T_world_sensor):
        e = epoch_of(frame_id)
        if self.epoch is not None and e != self.epoch:
            self.reset_counter = (self.reset_counter + 1) % 256
            self.resets.append({"stamp_ns": int(stamp_ns), "frame_id": frame_id,
                                "reset_counter": self.reset_counter})
            self.hs_captured = None          # EKF2 captures the heading again with that reset
        self.epoch = e
        if self.fault.dropped(stamp_ns):
            self.dropped += 1
            return None
        ts = int(stamp_ns) // 1000 + round(self.fault.dt_ms * 1000)
        if ts < 0:   # review: a uint64 field; outside handle() it would end the stream
            raise Fail(f"timestamp_sample {ts} us after the time fault: not sent")
        p, q = self.convert(T_world_sensor)
        # the EKF attitude at the time sent: EKF2 fuses (and captures the
        # heading) at timestamp_sample, which a time fault shifts (review)
        if self._heading_sync(ts * 1e-6, q):
            self.reset_counter = (self.reset_counter + 1) % 256
            self.resets.append({"stamp_ns": int(stamp_ns), "frame_id": frame_id,
                                "reset_counter": self.reset_counter, "reason": "heading"})
        nan3 = [math.nan] * 3
        return {"timestamp": 0, "timestamp_sample": ts,
                "pose_frame": POSE_FRAME_FRD, "position": [float(v) for v in p], "q": [float(v) for v in q],
                "velocity_frame": VELOCITY_FRAME_UNKNOWN, "velocity": nan3, "angular_velocity": nan3,
                "position_variance": nan3, "orientation_variance": nan3, "velocity_variance": nan3,
                "reset_counter": self.reset_counter, "quality": 0}


def new_stats(conv, mode):
    return {"mode": mode, "world": conv.world, "received": 0, "sent": 0, "refused": 0, "errors": 0,
            "dropped": 0, "fault": conv.fault.as_dict(), "first_error": None, "resets": conv.resets,
            "heading_syncs": conv.heading_syncs}


def handle(conv, stats, m):
    """One odometry message -> the VehicleOdometry fields, or None. Nothing
    raises out of here: a bad message is counted (refused: no world epoch;
    errors: anything else) and the stream goes on (review: an exception used
    to end the spin, and EKF2 lost vision for the rest of the flight)."""
    stats["received"] += 1
    try:
        stamp = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        before = conv.dropped
        d = conv.message(stamp, m.header.frame_id, T_from_pose(m.pose.pose))
        stats["dropped"] += conv.dropped - before
        return d
    except Fail as e:
        stats["refused"] += 1
        stats["first_error"] = stats["first_error"] or str(e)
    except Exception as e:   # noqa: BLE001 - keep the vision stream alive, but say so
        stats["errors"] += 1
        stats["first_error"] = stats["first_error"] or f"{type(e).__name__}: {e}"
    return None


def T_from_pose(pose):
    from scipy.spatial.transform import Rotation
    o, p = pose.orientation, pose.position
    return _T(Rotation.from_quat([o.x, o.y, o.z, o.w]).as_matrix(), [p.x, p.y, p.z])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0] + " Publishes px4_msgs/VehicleOdometry "
                                 "on /fmu/in/vehicle_visual_odometry.")
    ap.add_argument("--mode", required=True, choices=["stereo", "stereo_inertial"])
    ap.add_argument("--model-sdf", default=str(REPO / "sim/models/x500_stereo/model.sdf"))
    ap.add_argument("--in-topic", default="/learn_slam/orbslam3/odom")
    ap.add_argument("--out-topic", default="/fmu/in/vehicle_visual_odometry")
    ap.add_argument("--csv")
    ap.add_argument("--stats")
    ap.add_argument("--ready-file")
    ap.add_argument("--fault-dt-ms", type=float, default=0.0, help="step-19: added to timestamp_sample [ms]")
    ap.add_argument("--fault-rot-deg", type=float, default=0.0, help="step-19: extrinsic rotation error [deg]")
    ap.add_argument("--fault-rot-axis", choices=["x", "y", "z"], default="y", help="body (FLU) axis of that rotation")
    ap.add_argument("--fault-drop", metavar="AT_S:DUR_S", help="step-19: send nothing for image stamps in [AT, AT+DUR) s")
    ap.add_argument("--heading-sync-deg", type=float, default=0.0,
                    help="step-21: step reset_counter when EKF yaw - vision yaw moved this much and is steady (0 = off)")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    try:
        drop_at, drop_s = None, 0.0
        if a.fault_drop is not None:
            at, sep, dur = a.fault_drop.partition(":")
            if not sep:
                raise ValueError(a.fault_drop)
            drop_at, drop_s = float(at), float(dur)
        fault = Fault(a.fault_dt_ms, a.fault_rot_deg, a.fault_rot_axis, drop_at, drop_s)
    except (ValueError, Fail) as e:
        print(f"usage error: bad fault: {e}", file=sys.stderr)
        return 2
    try:
        conv = Converter.for_mode(a.mode, a.model_sdf, fault=fault, heading_sync_deg=a.heading_sync_deg)
    except (Fail, OSError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1

    import rclpy
    from nav_msgs.msg import Odometry
    from px4_msgs.msg import EstimatorStatusFlags, VehicleAttitude, VehicleOdometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    stats = new_stats(conv, a.mode)
    csv = open(a.csv, "w") if a.csv else None
    if csv:
        csv.write("stamp_ns,timestamp_sample_us,reset_counter,x,y,z,qw,qx,qy,qz,frame_id\n")
    rclpy.init(args=None)
    node = Node("slam_to_px4")
    reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                          history=HistoryPolicy.KEEP_LAST, depth=100)
    px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=10)
    pub = node.create_publisher(VehicleOdometry, a.out_topic, px4)

    def cb(m):
        d = handle(conv, stats, m)
        if d is None:
            return
        o = VehicleOdometry()
        for k, v in d.items():
            setattr(o, k, v)
        pub.publish(o)
        stats["sent"] += 1
        if csv:
            p, q = d["position"], d["q"]
            csv.write(f"{m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec},{d['timestamp_sample']},{d['reset_counter']},{p[0]:.6f},{p[1]:.6f},{p[2]:.6f},"
                      f"{q[0]:.8f},{q[1]:.8f},{q[2]:.8f},{q[3]:.8f},{m.header.frame_id}\n")

    node.create_subscription(Odometry, a.in_topic, cb, reliable)
    if conv.hs_deg:
        v = getattr(VehicleAttitude, "MESSAGE_VERSION", 0)
        att_topic = "/fmu/out/vehicle_attitude" + (f"_v{v}" if v else "")

        def att(m):
            conv.ekf_attitude(m.timestamp_sample * 1e-6 if m.timestamp_sample else m.timestamp * 1e-6,
                              [float(c) for c in m.q])

        node.create_subscription(VehicleAttitude, att_topic, att, px4)
        fv = getattr(EstimatorStatusFlags, "MESSAGE_VERSION", 0)
        flags_topic = "/fmu/out/estimator_status_flags" + (f"_v{fv}" if fv else "")
        conv.ekf_ev_fusing(False)   # nothing to compare until EKF2 says it fuses (and captured)
        node.create_subscription(EstimatorStatusFlags, flags_topic,
                                 lambda m: conv.ekf_ev_fusing(m.cs_ev_pos), px4)
        stats["heading_sync"] = {"deg": conv.hs_deg, "topic": att_topic, "flags_topic": flags_topic}
    if a.ready_file:
        Path(a.ready_file).write_text("ready\n")
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    rc = 0
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:   # noqa: BLE001 - the executor itself failed: say so, exit 1
        stats["first_error"] = stats["first_error"] or f"spin: {type(e).__name__}: {e}"
        print(f"error: {e}", file=sys.stderr)
        rc = 1
    finally:
        if csv:
            csv.close()
        if a.stats:
            Path(a.stats).write_text(json.dumps(stats, indent=2) + "\n")
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass
    return rc


if __name__ == "__main__":
    sys.exit(main())

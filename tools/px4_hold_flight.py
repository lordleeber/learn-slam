#!/usr/bin/env python3
"""px4_hold_flight.py — ROS 2 node that flies step-5's Position-mode hold.

Run with the ROS 2 Jazzy Python (source scripts/px4_env.sh first). Feeds
tools/px4_hold_mission.py and carries out what it returns:
  in : /fmu/out/vehicle_local_position_v1, /fmu/out/vehicle_status_v1,
       /fmu/out/vehicle_land_detected, /clock (Gazebo's, bridged by ros_gz)
  out: /fmu/in/offboard_control_mode + /fmu/in/trajectory_setpoint (take-off),
       /fmu/in/vehicle_command, /fmu/in/manual_control_input (centred sticks)
The node runs on the simulation's clock (use_sim_time, Gazebo's /clock), so
--hold 60 is 60 simulated seconds whatever the real-time factor; step-4's
node used the wall clock because it only needed "long enough".

Manual control: Position mode flies on the sticks, and commander will not
enter it without a manual-control source (COM_RC_IN_MODE 3: RC or MAVLink,
whichever comes first). The node streams centred sticks (roll = pitch = yaw
= throttle = 0, i.e. hold) as data_source SOURCE_MAVLINK_0 from the start;
during a --move or --square (step-21) pitch (forward +) and roll (right +)
are what the mission says, so Position mode flies them as a velocity.

An action is a PX4 shell command ("param set EKF2_EV_CTRL 0", "failure gps
off"); it runs in its own thread (the sticks keep streaming) as <px4-bin>/px4-<first word> <rest> in --px4-cwd (PX4's
working directory, where its client socket is), and its exit code and output
go into flight.json.

Writes --out JSON: result ("done" or the failure), phase start times and the
hold window (simulated seconds), the events with their outcome, and whether
PX4 left Position mode during the hold. Exit 0 = landed and disarmed.
"""
import argparse
import importlib.util
import json
import math
import subprocess
import sys
import threading
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import (ManualControlSetpoint, OffboardControlMode, TrajectorySetpoint,
                          VehicleCommand, VehicleLandDetected, VehicleLocalPosition, VehicleStatus)

_spec = importlib.util.spec_from_file_location(
    "px4_hold_mission", Path(__file__).with_name("px4_hold_mission.py"))
mission = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mission)

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=5)


def topic(base, cls):
    return mission.px4_topic(base, getattr(cls, "MESSAGE_VERSION", 0))


def _floats(text, n, what):
    parts = text.split(":")
    try:
        vals = [float(v) for v in parts]
    except ValueError:
        vals = []
    if len(vals) != n:
        raise argparse.ArgumentTypeError(f"{what} '{text}' is not {n} numbers separated by ':'")
    return vals


def parse_move(text):
    """'40:3:0.3:0' -> (40.0, 3.0, 0.3, 0.0): AT:DUR:PITCH:ROLL"""
    return tuple(_floats(text, 4, "move AT:DUR:PITCH:ROLL"))


def parse_square(text):
    """'40:3:0.3' -> the four moves of px4_hold_mission.square(40, 3, 0.3)"""
    return mission.square(*_floats(text, 3, "square AT:LEG:STICK"))


def parse_event(text):
    """'20:param set EKF2_EV_CTRL 0' -> (20.0, 'param set EKF2_EV_CTRL 0')"""
    at, sep, action = text.partition(":")
    if not sep or not action.strip():
        raise argparse.ArgumentTypeError(f"event '{text}' is not SECONDS:COMMAND")
    try:
        t = float(at)
    except ValueError:
        raise argparse.ArgumentTypeError(f"event '{text}': '{at}' is not a number of seconds")
    if not math.isfinite(t) or t < 0:
        raise argparse.ArgumentTypeError(f"event '{text}': time must be >= 0")
    return (t, action.strip())


class HoldFlight(Node):
    def __init__(self, args):
        super().__init__("px4_hold_flight", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.args = args
        self.ms = mission.HoldMission(alt_m=args.alt, hold_s=args.hold, events=args.event,
                                      moves=args.move + [m for sq in args.square for m in sq],
                                      timeout_s=args.timeout)
        self.stick = (0.0, 0.0)     # (pitch, roll) of the newest mission output
        self.pos = self.status = None
        self.landed = None
        self.phases = {}
        self.event_log = []
        self.lock = threading.Lock()
        self.threads = []
        self.result = None
        self.create_subscription(VehicleLocalPosition,
                                 topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                 lambda m: setattr(self, "pos", m), QOS)
        self.create_subscription(VehicleStatus, topic("/fmu/out/vehicle_status", VehicleStatus),
                                 lambda m: setattr(self, "status", m), QOS)
        self.create_subscription(VehicleLandDetected,
                                 topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                                 lambda m: setattr(self, "landed", bool(m.landed)), QOS)
        self.pub_mode = self.create_publisher(
            OffboardControlMode, topic("/fmu/in/offboard_control_mode", OffboardControlMode), QOS)
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint, topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint), QOS)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, topic("/fmu/in/vehicle_command", VehicleCommand), QOS)
        self.pub_man = self.create_publisher(
            ManualControlSetpoint, topic("/fmu/in/manual_control_input", ManualControlSetpoint), QOS)
        self.create_timer(1.0 / args.rate, self.tick)

    def sim_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def stamp_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def sticks(self):
        mc = ManualControlSetpoint()
        mc.timestamp = mc.timestamp_sample = self.stamp_us()
        mc.valid = True
        mc.data_source = ManualControlSetpoint.SOURCE_MAVLINK_0
        mc.pitch, mc.roll = self.stick
        mc.yaw = mc.throttle = 0.0
        mc.flaps = mc.aux1 = mc.aux2 = mc.aux3 = mc.aux4 = mc.aux5 = mc.aux6 = 0.0
        mc.sticks_moving = False
        self.pub_man.publish(mc)

    def run_action(self, now, action):
        """In a thread: `failure` waits up to 1 s for an acknowledgement
        (systemcmds/failure/failure.cpp), and the sticks must not stop that
        long, or commander sees the manual control lost (COM_RC_LOSS_T 0.5 s)
        and fails safe; that happened in the first try, 2026-12-26."""
        t = threading.Thread(target=self._action, args=(now, action), daemon=True)
        self.threads.append(t)
        t.start()

    def _action(self, now, action):
        words = action.split()
        cmd = [str(Path(self.args.px4_bin) / f"px4-{words[0]}"), *words[1:]]
        try:
            p = subprocess.run(cmd, cwd=self.args.px4_cwd, capture_output=True, text=True, timeout=20)
            rc, text = p.returncode, (p.stdout + p.stderr)[-400:]
        except (OSError, subprocess.TimeoutExpired) as e:
            rc, text = -1, str(e)[:400]
        done = self.sim_s()
        with self.lock:
            self.event_log.append({"sim_s": now, "done_sim_s": done, "action": action, "rc": rc,
                                   "output": text})
        self.get_logger().info(f"action '{action}' -> rc {rc}")

    def tick(self):
        now = self.sim_s()
        if now <= 0.0:          # no /clock yet
            return
        self.sticks()
        if self.result is not None or self.pos is None or self.status is None:
            return
        p = self.pos
        out = self.ms.step(
            now,
            mission.Position(p.x, p.y, p.z, p.vx, p.vy, p.vz, bool(p.xy_valid), bool(p.z_valid)),
            mission.Status(self.status.nav_state, self.status.arming_state,
                           bool(self.status.pre_flight_checks_pass)),
            landed=bool(self.landed))
        self.stick = out.sticks
        if out.phase not in self.phases:
            self.phases[out.phase] = now
            self.get_logger().info(f"phase {out.phase} at sim t={now:.2f} s")
        if out.setpoint is not None:
            hb = OffboardControlMode()
            hb.timestamp = self.stamp_us()
            hb.position = True
            self.pub_mode.publish(hb)
            sp = TrajectorySetpoint()
            sp.timestamp = hb.timestamp
            sp.position = [float(v) for v in out.setpoint.position]
            sp.velocity = sp.acceleration = sp.jerk = [math.nan] * 3
            sp.yaw = float(out.setpoint.yaw)
            sp.yawspeed = math.nan
            self.pub_sp.publish(sp)
        for c in out.commands:
            vc = VehicleCommand()
            vc.timestamp = self.stamp_us()
            vc.command = c.command
            vc.param1, vc.param2 = float(c.param1), float(c.param2)
            vc.target_system = vc.target_component = 1
            vc.source_system = vc.source_component = 1
            vc.from_external = True
            self.pub_cmd.publish(vc)
            self.get_logger().info(f"command {c.command} ({c.param1}, {c.param2})")
        for a in out.actions:
            self.run_action(now, a)
        if out.done:
            self.result = out.failed or "done"
            self.get_logger().info(f"result: {self.result}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", required=True, type=Path, help="JSON result file")
    ap.add_argument("--alt", type=float, default=2.5, help="hold height above take-off [m]")
    ap.add_argument("--hold", type=float, default=60.0, help="hold length [simulated s]")
    ap.add_argument("--event", type=parse_event, action="append", default=[],
                    help="SECONDS:COMMAND, a PX4 shell command run SECONDS into the hold (repeatable)")
    ap.add_argument("--move", type=parse_move, action="append", default=[],
                    help="AT:DUR:PITCH:ROLL, sticks deflected DUR s from AT s into the hold (repeatable)")
    ap.add_argument("--square", type=parse_square, action="append", default=[],
                    help="AT:LEG:STICK, four stick legs (forward, right, back, left) from AT s into the hold")
    ap.add_argument("--px4-bin", default=".", help="directory with PX4's px4-<command> clients")
    ap.add_argument("--px4-cwd", default=".", help="PX4's working directory")
    ap.add_argument("--rate", type=float, default=20.0, help="setpoint and stick rate [Hz]")
    ap.add_argument("--timeout", type=float, default=300.0, help="mission limit [simulated s]")
    args = ap.parse_args(argv)
    try:
        mission.check_moves(args.move + [m for sq in args.square for m in sq])
    except ValueError as e:
        ap.error(str(e))
    rclpy.init()
    node = HoldFlight(args)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.result = node.result or "interrupted"
    for t in node.threads:
        t.join(timeout=25)
    ms = node.ms
    res = {"result": node.result, "clock": "simulation (Gazebo /clock)", "phases_s": node.phases,
           "hold_window_s": ms.hold_window, "hold_s": args.hold, "alt_m": args.alt,
           "home": list(ms.home) if ms.home else None,
           "events": node.event_log, "moves": ms.moves,
           "left_posctl": ({"into_hold_s": ms.left_posctl[0], "nav_state": ms.left_posctl[1]}
                           if ms.left_posctl else None)}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(res, indent=2) + "\n")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if node.result == "done" else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""px4_square_flight.py — ROS 2 node that flies the step-4 GPS square.

Run with the ROS 2 Jazzy Python (source scripts/ros2_env.sh and px4_msgs'
local_setup.bash first). Feeds tools/px4_square_mission.py with what PX4
publishes over uXRCE-DDS and publishes what it returns:
  in : /fmu/out/vehicle_local_position_v1, /fmu/out/vehicle_status_v1,
       /fmu/out/vehicle_land_detected   (names from px4_topic(): PX4 v1.17
       adds _v<N> for MESSAGE_VERSION N > 0)
  out: /fmu/in/offboard_control_mode (position control heartbeat),
       /fmu/in/trajectory_setpoint, /fmu/in/vehicle_command
QoS (PX4 v1.17 uxrce_dds_client/utilities.hpp): PX4's writers are
BEST_EFFORT + TRANSIENT_LOCAL, its readers BEST_EFFORT + VOLATILE, so this
node uses BEST_EFFORT + VOLATILE both ways (compatible with both).
The mission runs on this machine's monotonic clock, not on the timestamps
PX4 sends: over uXRCE-DDS those are converted to the agent's clock, a few
early ones are not converted at all (PX4's own boot time, ~20 s), and they
drift when Gazebo runs slower than real time (seen 2026-12-26). A settle
time in wall seconds is longer in simulated seconds, never shorter.

Writes --out JSON: result ("done" or the failure), phase start times
(monotonic wall seconds since the node started) and the take-off point. Exit 0 = landed and disarmed, 1 = failed.
"""
import argparse
import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)

_spec = importlib.util.spec_from_file_location(
    "px4_square_mission", Path(__file__).with_name("px4_square_mission.py"))
mission = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(mission)

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=5)


def topic(base, cls):
    return mission.px4_topic(base, getattr(cls, "MESSAGE_VERSION", 0))


class SquareFlight(Node):
    def __init__(self, args):
        super().__init__("px4_square_flight")
        self.args = args
        self.ms = mission.SquareMission(side_m=args.side, alt_m=args.alt, tol_m=args.tol,
                                        timeout_s=args.timeout)
        self.pos = self.status = None
        self.landed = None
        self.phases = {}
        self.result = None
        self.t_start = time.monotonic()
        self.create_subscription(VehicleLocalPosition,
                                 topic("/fmu/out/vehicle_local_position", VehicleLocalPosition),
                                 self.on_pos, QOS)
        self.create_subscription(VehicleStatus, topic("/fmu/out/vehicle_status", VehicleStatus),
                                 self.on_status, QOS)
        self.create_subscription(VehicleLandDetected,
                                 topic("/fmu/out/vehicle_land_detected", VehicleLandDetected),
                                 self.on_land, QOS)
        self.pub_mode = self.create_publisher(
            OffboardControlMode, topic("/fmu/in/offboard_control_mode", OffboardControlMode), QOS)
        self.pub_sp = self.create_publisher(
            TrajectorySetpoint, topic("/fmu/in/trajectory_setpoint", TrajectorySetpoint), QOS)
        self.pub_cmd = self.create_publisher(
            VehicleCommand, topic("/fmu/in/vehicle_command", VehicleCommand), QOS)
        self.create_timer(1.0 / args.rate, self.tick)

    def on_pos(self, m):
        self.pos = m

    def on_status(self, m):
        self.status = m

    def on_land(self, m):
        self.landed = bool(m.landed)

    def stamp_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def tick(self):
        if self.result is not None or self.pos is None or self.status is None:
            return
        p = self.pos
        now = time.monotonic() - self.t_start
        out = self.ms.step(
            now,
            mission.Position(p.x, p.y, p.z, p.vx, p.vy, p.vz, bool(p.xy_valid), bool(p.z_valid)),
            mission.Status(self.status.nav_state, self.status.arming_state,
                           bool(self.status.pre_flight_checks_pass)),
            landed=bool(self.landed))
        if out.phase not in self.phases:
            self.phases[out.phase] = now
            self.get_logger().info(f"phase {out.phase} at t={now:.2f} s")
        if out.setpoint is not None:
            hb = OffboardControlMode()
            hb.timestamp = self.stamp_us()
            hb.position = True
            self.pub_mode.publish(hb)
            sp = TrajectorySetpoint()
            sp.timestamp = hb.timestamp
            sp.position = [float(v) for v in out.setpoint.position]
            sp.velocity = [math.nan] * 3
            sp.acceleration = [math.nan] * 3
            sp.jerk = [math.nan] * 3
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
        if out.done:
            self.result = out.failed or "done"
            self.get_logger().info(f"result: {self.result}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", required=True, type=Path, help="JSON result file")
    ap.add_argument("--side", type=float, default=20.0, help="square side [m]")
    ap.add_argument("--alt", type=float, default=5.0, help="height above take-off [m]")
    ap.add_argument("--tol", type=float, default=0.5, help="corner reached within [m]")
    ap.add_argument("--rate", type=float, default=20.0, help="setpoint rate [Hz]")
    ap.add_argument("--timeout", type=float, default=300.0, help="mission limit [s, wall]")
    args = ap.parse_args(argv)
    rclpy.init()
    node = SquareFlight(args)
    try:
        while rclpy.ok() and node.result is None:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.result = node.result or "interrupted"
    res = {"result": node.result, "phases_s": node.phases,
           "home": list(node.ms.home) if node.ms.home else None,
           "side_m": args.side, "alt_m": args.alt}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(res, indent=2) + "\n")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if node.result == "done" else 1


if __name__ == "__main__":
    sys.exit(main())

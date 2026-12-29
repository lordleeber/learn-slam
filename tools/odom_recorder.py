#!/usr/bin/env python3
"""Independent subscriber for the SLAM odometry (ROADMAP step-3, rule 4, G5).

Run it in the ROS 2 environment (source scripts/ros2_env.sh): it uses
rclpy from the Jazzy archive, so python3 must be 3.12.

It records every nav_msgs/Odometry it RECEIVES on --topic, one CSV row each,
flushed at once (a killed recorder keeps what it got):
  odom.csv:   stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id
and, with --images-csv, the receive time of every cam0 image, so that
tools/odom_stats.py can compute the latency with one clock:
  images.csv: stamp_ns,recv_ns
stamp_ns is header.stamp in ns, recv_ns is time.time_ns() in the callback.
With --clock-topic (step-16, live Gazebo) it also subscribes to that
rosgraph_msgs/Clock (best effort) and adds a column recv_sim_ns to odom.csv:
the newest simulated time it had seen when the pose arrived (empty before
the first clock message), so tools/odom_stats.py can give the latency in
the simulator's clock too.

QoS of the odometry subscription (G5), all explicit, default RELIABLE /
VOLATILE / KEEP_LAST 100, the same as the node offers. --durability
transient_local is INCOMPATIBLE with a volatile publisher: DDS then never
matches the two and nothing arrives, with no error on either side unless
someone listens for the "incompatible QoS" event, which this recorder does
and counts. The image subscription is best effort (it only needs arrival
times; best effort is compatible with any publisher).
On SIGINT/SIGTERM it writes --stats (JSON): counts, the QoS it asked for,
incompatible-QoS events, and the QoS of every publisher it saw on the topic.
--ready-file is written once the subscriptions exist.
"""
import argparse
import json
import signal
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.event_handler import SubscriptionEventCallbacks
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import Image


def qos_dict(q):
    return {"reliability": q.reliability.name.lower(), "durability": q.durability.name.lower(),
            "history": q.history.name.lower(), "depth": q.depth}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--topic", default="/learn_slam/orbslam3/odom")
    ap.add_argument("--csv", required=True)
    ap.add_argument("--images-topic", default="/cam0/image_raw")
    ap.add_argument("--images-csv")
    ap.add_argument("--stats", required=True)
    ap.add_argument("--ready-file")
    ap.add_argument("--reliability", choices=["reliable", "best_effort"], default="reliable")
    ap.add_argument("--durability", choices=["volatile", "transient_local"], default="volatile")
    ap.add_argument("--depth", type=int, default=100)
    ap.add_argument("--clock-topic")
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("learn_slam_odom_recorder")
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST, depth=a.depth,
        reliability=ReliabilityPolicy.RELIABLE if a.reliability == "reliable" else ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE if a.durability == "volatile" else DurabilityPolicy.TRANSIENT_LOCAL)
    st = {"received": 0, "images": 0, "incompatible_qos_events": 0, "incompatible_policy": None}
    f = open(a.csv, "w", buffering=1)
    f.write("stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id"
            + (",recv_sim_ns" if a.clock_topic else "") + "\n")
    sim_now = {"ns": None}

    def on_odom(m):
        t = time.time_ns()
        s = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        p, q = m.pose.pose.position, m.pose.pose.orientation
        extra = ""
        if a.clock_topic:
            extra = "," + ("" if sim_now["ns"] is None else str(sim_now["ns"]))
        f.write(f"{s},{t},{p.x!r},{p.y!r},{p.z!r},{q.x!r},{q.y!r},{q.z!r},{q.w!r},"
                f"{m.header.frame_id},{m.child_frame_id}{extra}\n")
        st["received"] += 1

    if a.clock_topic:
        from rosgraph_msgs.msg import Clock

        def on_clock(m):
            sim_now["ns"] = m.clock.sec * 1_000_000_000 + m.clock.nanosec

        node.create_subscription(Clock, a.clock_topic, on_clock, qos_profile_sensor_data)

    def on_incompatible(info):
        st["incompatible_qos_events"] += 1
        st["incompatible_policy"] = str(info.last_policy_kind)

    node.create_subscription(Odometry, a.topic, on_odom, qos,
                             event_callbacks=SubscriptionEventCallbacks(incompatible_qos=on_incompatible))
    fi = None
    if a.images_csv:
        fi = open(a.images_csv, "w", buffering=1)
        fi.write("stamp_ns,recv_ns\n")

        def on_image(m):
            fi.write(f"{m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec},{time.time_ns()}\n")
            st["images"] += 1

        node.create_subscription(Image, a.images_topic, on_image, qos_profile_sensor_data)

    publishers = {}

    def look():  # remember every publisher's offered QoS (G5 evidence)
        for i in node.get_publishers_info_by_topic(a.topic):
            publishers[f"{i.node_namespace.rstrip('/')}/{i.node_name}"] = qos_dict(i.qos_profile)

    node.create_timer(0.5, look)
    if a.ready_file:
        with open(a.ready_file, "w") as r:
            r.write("ready\n")

    stop = {"now": False}

    def on_signal(*_):
        stop["now"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    while not stop["now"]:
        rclpy.spin_once(node, timeout_sec=0.1)
    look()
    out = dict(st, topic=a.topic, qos=qos_dict(qos), publishers=publishers)
    with open(a.stats, "w") as s:
        json.dump(out, s, indent=2)
    f.close()
    if fi:
        fi.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

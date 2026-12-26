#!/usr/bin/env python3
"""sitl_gps_report.py — the step-4 numbers from a run_sitl_gps_square.sh batch.

ROADMAP step-4 acceptance, per run (bags from --sim gz):
- PX4's horizontal error against the Gazebo truth in GPS mode (median,
  max), over the flight: from lift-off (after the switch to offboard) to
  the switch to AUTO_LAND, from vehicle_status in PX4's own log (ULog). Estimate
  and truth both from that ULog: vehicle_local_position and
  vehicle_local_position_groundtruth (GZBridge's copy of the Gazebo pose,
  NED around the world origin given as its ref_lat/lon/alt), on PX4's own
  clock, which in lockstep SITL is Gazebo's; frames as
  tools/gps_truth_error.py. Not from the bag: what PX4 sends over uXRCE-DDS
  carries timestamps converted to the agent's clock, which drift from
  Gazebo's time when Gazebo runs slower than real time, and a few early
  ones are not converted yet. A second figure uses the bag's truth
  (/model/<name>/pose) and the bag's estimate, aligned by when the recorder
  received them;
- the stereo images' and the IMU's real rate from their header stamps
  (Gazebo time): count, rate, median step, largest gap, strictly increasing;
- the stamps against Gazebo's time: each message's stamp against the /clock
  value when the recorder got it (lag, simulated seconds), and the real-time
  factor (simulated / wall seconds, from /clock);
- how far PX4's DDS timestamps drift from the recording clock.
Reads the bags with rosbags (types from the MCAP's own schemas, px4_msgs
included) and the ULog with pyulog's ulog2csv from the px4py venv. Writes
<run>/report.json, the CSVs it compared (est.csv, truth.csv), and
<batch>/report.json with every run and the per-run figures.

Usage: tools/sitl_gps_report.py <batch dir> [--world-origin lat,lon,alt]
  --world-origin (default: meta.json's world_origin) is the origin of the
  bag's truth (/model/<name>/pose, ENU) and so only moves the second, bag
  figure; the ULog figure uses the origin GZBridge wrote with its truth
  (vehicle_local_position_groundtruth.ref_lat/lon/alt).
The flight window starts at the later of the switch to OFFBOARD and the
truth being 0.5 m above where it started (OFFBOARD comes before the arming
and the spin-up), and ends at the switch to AUTO_LAND.
"""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

_spec = importlib.util.spec_from_file_location(
    "gps_truth_error", Path(__file__).with_name("gps_truth_error.py"))
gte = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gte)

SENSORS = ["/stereo/left/image_raw", "/stereo/right/image_raw", "/stereo/imu"]
EST = "/fmu/out/vehicle_local_position_v1"


def rate_stats(stamps):
    t = np.asarray(stamps, float)
    if len(t) < 2:
        return {"n": int(len(t))}
    dt = np.diff(t)
    return {"n": int(len(t)), "duration_s": float(t[-1] - t[0]),
            "rate_hz": float((len(t) - 1) / (t[-1] - t[0])),
            "median_dt_s": float(np.median(dt)), "max_gap_s": float(dt.max()),
            "strictly_increasing": bool((dt > 0).all())}


def stamp_vs_clock(recv, stamps, clock_recv, clock_vals):
    """recv / clock_recv: recording times (any one clock, s); clock_vals:
    /clock values (s). Lag = /clock at the message's recording - its stamp."""
    c = np.interp(np.asarray(recv, float), np.asarray(clock_recv, float), np.asarray(clock_vals, float))
    lag = c - np.asarray(stamps, float)
    return {"lag_s": gte.stats(lag)}


def real_time_factor(clock_recv, clock_vals):
    w, c = np.asarray(clock_recv, float), np.asarray(clock_vals, float)
    return float((c[-1] - c[0]) / (w[-1] - w[0]))


NAV_OFFBOARD, NAV_AUTO_LAND = 14, 18


def flight_window_from_status(t, nav_state):
    """(first OFFBOARD time, first AUTO_LAND time after it) from vehicle_status."""
    t, nav = np.asarray(t, float), np.asarray(nav_state)
    off = np.flatnonzero(nav == NAV_OFFBOARD)
    if len(off) == 0:
        raise ValueError("vehicle_status never shows OFFBOARD")
    land = np.flatnonzero((nav == NAV_AUTO_LAND) & (np.arange(len(nav)) > off[0]))
    if len(land) == 0:
        raise ValueError("vehicle_status never shows AUTO_LAND after OFFBOARD")
    return float(t[off[0]]), float(t[land[0]])


def liftoff_time(t_truth, z_truth_ned, after, up_m=0.5):
    """First truth time at or after `after` with the vehicle up_m above where
    the truth started (NED: up is -z); `after` if it is already up then."""
    t, z = np.asarray(t_truth, float), np.asarray(z_truth_ned, float)
    up = np.flatnonzero((t >= after) & (z <= z[0] - up_m))
    if len(up) == 0:
        raise ValueError("the truth never leaves the ground")
    return float(max(after, t[up[0]]))


PX4_VENV = Path(__file__).resolve().parent.parent / "third_party" / "opt" / "px4-venv"


def read_ulog(ulg, tmp):
    """vehicle_local_position, ..._groundtruth, vehicle_status from a ULog,
    through pyulog's ulog2csv (px4py venv). Times in s (PX4 clock)."""
    import subprocess
    tmp.mkdir(parents=True, exist_ok=True)
    subprocess.run([str(PX4_VENV / "bin" / "ulog2csv"), "-m",
                    "vehicle_local_position,vehicle_local_position_groundtruth,vehicle_status",
                    "-o", str(tmp), str(ulg)], check=True, capture_output=True)
    def load(topic):
        f = next(tmp.glob(f"*_{topic}_0.csv"))
        return np.genfromtxt(f, delimiter=",", names=True)
    return load("vehicle_local_position"), load("vehicle_local_position_groundtruth"), load("vehicle_status")


def ulog_gps_error(ulg, tmp):
    est, gt, st = read_ulog(ulg, tmp)
    t0, t1 = flight_window_from_status(st["timestamp"] * 1e-6, st["nav_state"])
    # OFFBOARD comes before the arming and the spin-up: start at lift-off
    t0 = liftoff_time(gt["timestamp"] * 1e-6, gt["z"], after=t0)
    te = est["timestamp"] * 1e-6
    w = (te >= t0) & (te <= t1) & (est["xy_valid"] > 0) & (est["z_valid"] > 0)
    refs = np.unique(np.c_[est["ref_lat"][w], est["ref_lon"][w], est["ref_alt"][w]], axis=0)
    if len(refs) != 1:
        raise ValueError(f"the EKF origin changes inside the flight ({len(refs)} origins)")
    world = (gt["ref_lat"][-1], gt["ref_lon"][-1], gt["ref_alt"][-1])
    ned = gte.truth_ned_in_ekf_frame(np.c_[gt["x"], gt["y"], gt["z"]], world, tuple(refs[0]))
    tg = gt["timestamp"] * 1e-6
    h = gte.horizontal_error(te[w], np.c_[est["x"][w], est["y"][w]], tg, ned[:, :2], max_gap_s=0.1)
    keep, z = gte._interp(te[w], tg, ned[:, 2:3], 0.1)
    v = np.abs(est["z"][w] - z[:, 0])[keep]
    np.savetxt(tmp.parent / "est.csv", np.c_[te[w], est["x"][w], est["y"][w], est["z"][w]],
               delimiter=",", header="t_s,x,y,z", comments="")
    np.savetxt(tmp.parent / "truth.csv", np.c_[tg, ned], delimiter=",",
               header="t_s,x_ekf,y_ekf,z_ekf", comments="")
    return {"horizontal": gte.stats(h["errors"]), "vertical": gte.stats(v), "dropped": h["dropped"],
            "window_px4_s": [t0, t1], "ekf_origin": list(refs[0]), "world_origin": list(world)}


def read_bag(bag):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    want = SENSORS + [EST, "/clock", "/fmu/out/vehicle_status_v1"]
    out = {k: {"recv": [], "stamp": []} for k in want}
    est, truth = [], []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        conns = [c for c in r.connections if c.topic in want or c.topic.endswith("/pose")]
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            recv = t * 1e-9
            if c.topic == "/clock":
                out["/clock"]["recv"].append(recv)
                out["/clock"]["stamp"].append(m.clock.sec + m.clock.nanosec * 1e-9)
            elif c.topic == EST:
                ts = m.timestamp * 1e-6
                out[EST]["recv"].append(recv)
                out[EST]["stamp"].append(ts)
                if m.xy_valid and m.z_valid:
                    est.append((recv, m.x, m.y, m.z, m.ref_lat, m.ref_lon, m.ref_alt))
            elif c.topic == "/fmu/out/vehicle_status_v1":
                out[c.topic]["recv"].append(recv)
                out[c.topic]["stamp"].append(m.nav_state)   # nav_state, not a time
            elif c.topic.endswith("/pose"):
                p = m.pose.position
                truth.append((recv, p.x, p.y, p.z))
            else:
                out[c.topic]["recv"].append(recv)
                out[c.topic]["stamp"].append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    return out, np.array(est), np.array(truth)


def report_run(run_dir, world):
    run_dir = Path(run_dir)
    rj = json.loads((run_dir / "run.json").read_text())
    rep = {"run": rj.get("run"), "status": rj.get("status")}
    if rj.get("status") != "ok":
        return rep
    ulgs = sorted((run_dir / "px4").glob("log/*/*.ulg"))
    if ulgs:
        rep["gps_error"] = ulog_gps_error(ulgs[-1], run_dir / "ulog_csv")
    series, est, truth = read_bag(run_dir / "bag")
    clk = series["/clock"]
    rep["real_time_factor"] = real_time_factor(clk["recv"], clk["stamp"]) if len(clk["recv"]) > 1 else None
    rep["sensors"] = {}
    for t in SENSORS:
        d = series[t]
        e = rate_stats(d["stamp"])
        if d["recv"] and len(clk["recv"]) > 1:
            e.update(stamp_vs_clock(d["recv"], d["stamp"], clk["recv"], clk["stamp"]))
        rep["sensors"][t] = e
    d = series[EST]
    conv = np.asarray(d["stamp"]) > 1e9          # converted to the agent's (epoch) clock
    if conv.any():
        drift = np.asarray(d["stamp"])[conv] - np.asarray(d["recv"])[conv]
        rep["px4_dds_stamp_minus_recording_s"] = {"first": float(drift[0]), "last": float(drift[-1]),
                                                   "not_converted": int((~conv).sum())}
    st = series["/fmu/out/vehicle_status_v1"]
    if len(est) and len(truth) and st["recv"]:
        # the bag's figure: estimate and truth aligned by recording time, over
        # the flight as the bag's own vehicle_status shows it (recording time)
        r0, r1 = flight_window_from_status(st["recv"], st["stamp"])
        r0 = liftoff_time(truth[:, 0], -truth[:, 3], after=r0)   # ENU z up -> NED
        we = (est[:, 0] >= r0) & (est[:, 0] <= r1)
        refs = np.unique(est[we, 4:7], axis=0)
        if len(refs) != 1:
            raise ValueError(f"the EKF origin changes inside the flight ({len(refs)} origins, bag)")
        ne = gte.truth_in_ekf_frame(truth[:, 1:4], world, tuple(refs[0]))
        h = gte.horizontal_error(est[we, 0], est[we, 1:3], truth[:, 0], ne[:, :2], max_gap_s=0.2)
        rep["gps_error_bag_recv_aligned"] = {"horizontal": gte.stats(h["errors"]), "dropped": h["dropped"],
                                             "flight_wall_s": float(r1 - r0)}
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("batch", type=Path)
    ap.add_argument("--world-origin")
    a = ap.parse_args(argv)
    meta = json.loads((a.batch / "meta.json").read_text())
    world = [float(v) for v in a.world_origin.split(",")] if a.world_origin else meta["world_origin"]
    runs = []
    for d in sorted(a.batch.glob("run*/"), key=lambda p: int(p.name[3:])):
        rep = report_run(d, world)
        (d / "report.json").write_text(json.dumps(rep, indent=2) + "\n")
        runs.append(rep)
    ok = [r for r in runs if "gps_error" in r]
    summary = {"runs": runs, "ok": len([r for r in runs if r["status"] == "ok"]), "of": len(runs)}
    if ok:
        summary["horizontal_median_m"] = [r["gps_error"]["horizontal"]["median"] for r in ok]
        summary["horizontal_max_m"] = [r["gps_error"]["horizontal"]["max"] for r in ok]
    (a.batch / "report.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps({k: v for k, v in summary.items() if k != "runs"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())

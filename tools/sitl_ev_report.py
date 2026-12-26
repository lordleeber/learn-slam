#!/usr/bin/env python3
"""sitl_ev_report.py — the step-5 numbers from a run_sitl_perfect_ev_hold.sh batch.

Everything comes from PX4's own log (ULog, through pyulog's ulog2csv in the
px4py venv), on PX4's clock, which in lockstep SITL is Gazebo's:
- the hold window: the first stretch of nav_state POSCTL (2) in vehicle_status
  after OFFBOARD (14), the take-off;
- estimator_status_flags (published on change: a value holds until the next
  sample): per flag, the share of the window it was true. EV_FLAGS must be
  true and GPS_FLAGS false (ROADMAP step-5, read on the PX4 side). With
  --gps flight-off the window is split at the run's events (flight.json,
  seconds into the hold): before the GPS cut, between, after;
- drift: how far the truth (vehicle_local_position_groundtruth, GZBridge's
  copy of the Gazebo pose, NED around the world origin) moved from where it
  was at the start of the hold, horizontally: median, max, at the end;
- estimate error: vehicle_local_position against that truth, horizontal and
  vertical. If the EKF has a global origin (GPS was fused at some point) the
  truth is moved into the EKF's frame as in tools/gps_truth_error.py;
  without one, EKF2's local frame is the vision frame, which GZBridge fills
  with the world's NED, so they are compared as they are. No time lag here:
  a vehicle holding still gives tools/time_lag.py nothing to line up.
- negative test (an event `param set EKF2_EV_CTRL 0`): when each EV flag went
  false after it, whether and when PX4 left Position mode, and to what.
Writes <run>/report.json, <run>/est.csv and truth.csv (the hold window), and
<batch>/report.json; prints the batch summary.

Usage: tools/sitl_ev_report.py <batch dir>
"""
import argparse
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import numpy as np


def _load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


gte = _load("gps_truth_error")

NAV_POSCTL = 2
NAV_OFFBOARD = 14
EV_FLAGS = ("cs_ev_pos", "cs_ev_vel", "cs_ev_hgt", "cs_ev_yaw")
GPS_FLAGS = ("cs_gnss_pos", "cs_gnss_vel", "cs_gps_hgt")
PX4_VENV = Path(__file__).resolve().parent.parent / "third_party" / "opt" / "px4-venv"
TOPICS = ("vehicle_local_position", "vehicle_local_position_groundtruth", "vehicle_status",
          "estimator_status_flags")


def hold_window(t, nav):
    """First POSCTL stretch after the offboard take-off: with the centred
    sticks streaming, commander already shows POSCTL on the ground."""
    t, nav = np.asarray(t, float), np.asarray(nav)
    off = np.flatnonzero(nav == NAV_OFFBOARD)
    if len(off) == 0:
        raise ValueError("vehicle_status never shows OFFBOARD (the take-off)")
    on = np.flatnonzero((nav == NAV_POSCTL) & (np.arange(len(nav)) > off[0]))
    if len(on) == 0:
        raise ValueError("vehicle_status never shows POSCTL")
    after = np.flatnonzero((nav != NAV_POSCTL) & (np.arange(len(nav)) > on[0]))
    return float(t[on[0]]), float(t[after[0]] if len(after) else t[-1])


def true_share(t, v, t0, t1):
    """Share of [t0, t1] during which the sample-and-hold signal (t, v) is true."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    if len(t) == 0 or t[0] > t0:
        raise ValueError("the signal has no sample at or before the window's start")
    edges = np.r_[np.clip(t, t0, t1), t1]
    dur = np.diff(edges)
    return float(np.sum(dur * (v > 0.5)) / (t1 - t0))


def first_false_after(t, v, after):
    t, v = np.asarray(t, float), np.asarray(v, float)
    i = np.flatnonzero((t >= after) & (v < 0.5))
    return float(t[i[0]]) if len(i) else None


def posctl_exit_after(nav_t, nav, after, planned_end):
    """(time, nav_state) of the first exit from POSCTL after `after` and before
    the hold's planned end, or None. An exit at or after planned_end is the
    node's own NAV_LAND, not PX4 failing to hold (self-review)."""
    nav_t, nav = np.asarray(nav_t, float), np.asarray(nav)
    i = np.flatnonzero((nav_t > after) & (nav != NAV_POSCTL))
    if len(i) == 0 or nav_t[i[0]] >= planned_end:
        return None
    return float(nav_t[i[0]]), int(nav[i[0]])


def flag_summary(reps):
    """(lowest EV-flag share, highest GPS-flag share) over the runs, from each
    run's last flag stretch, or, in a run with an ev_off event, from the
    stretch before it (after it the EV flags are meant to be false)."""
    segs = [x["flags"][0 if "ev_off" in x else -1]["share_true"] for x in reps]
    return (min(min(f[k] for k in EV_FLAGS) for f in segs),
            max(max(f[k] for k in GPS_FLAGS) for f in segs))


def drift(t, xy, t0, t1):
    t, xy = np.asarray(t, float), np.asarray(xy, float)
    w = (t >= t0) & (t <= t1)
    d = np.linalg.norm(xy[w] - xy[w][0], axis=1)
    return {"median": float(np.median(d)), "max": float(d.max()), "end": float(d[-1]), "n": int(w.sum())}


def read_ulog(ulg, tmp):
    tmp.mkdir(parents=True, exist_ok=True)
    subprocess.run([str(PX4_VENV / "bin" / "ulog2csv"), "-m", ",".join(TOPICS), "-o", str(tmp), str(ulg)],
                   check=True, capture_output=True)
    out = {}
    for name in TOPICS:
        f = next(tmp.glob(f"*_{name}_0.csv"), None)
        if f is None:
            raise ValueError(f"the ULog has no {name}")
        out[name] = np.genfromtxt(f, delimiter=",", names=True)
    return out


def flags_in(fl, t0, t1):
    tf = fl["timestamp"] * 1e-6
    return {f: round(true_share(tf, fl[f], t0, t1), 4) for f in EV_FLAGS + GPS_FLAGS}


def report_run(run_dir):
    run_dir = Path(run_dir)
    rj = json.loads((run_dir / "run.json").read_text())
    rep = {"run": rj.get("run"), "status": rj.get("status"), "gps": rj.get("gps"),
           "params": rj.get("params")}
    flight = rj.get("flight") or {}
    rep["flight_result"] = flight.get("result")
    ulgs = sorted((run_dir / "px4").glob("log/*/*.ulg"))
    if rj.get("status") != "ok" or not ulgs:
        return rep
    u = read_ulog(ulgs[-1], run_dir / "ulog_csv")
    st, est, gt, fl = (u["vehicle_status"], u["vehicle_local_position"],
                       u["vehicle_local_position_groundtruth"], u["estimator_status_flags"])
    t0, t1 = hold_window(st["timestamp"] * 1e-6, st["nav_state"])
    rep["hold_window_px4_s"] = [t0, t1]
    hw = flight.get("hold_window_s") or [None, None]
    if hw[0] is not None:
        rep["hold_start_px4_minus_node_s"] = round(t0 - hw[0], 3)   # both Gazebo time
    # an event is placed where its PX4 command had finished (the node records
    # both; `failure` can take up to 1 s), in PX4 time: node time - hold start + t0
    events = [(e.get("done_sim_s", e["sim_s"]) - (hw[0] or 0.0) + t0, e["action"], e.get("rc"))
              for e in flight.get("events", [])]
    rep["events"] = [{"px4_s": round(a, 3), "action": b, "rc": c} for a, b, c in events]
    # flags: the whole window, and split at the events
    cuts = [t0] + [a for a, _, _ in events if t0 < a < t1] + [t1]
    rep["flags"] = [{"from_s": round(a - t0, 2), "to_s": round(b - t0, 2), "share_true": flags_in(fl, a, b)}
                    for a, b in zip(cuts[:-1], cuts[1:]) if b > a]
    # drift of the vehicle itself (truth only)
    tg = gt["timestamp"] * 1e-6
    rep["drift_truth"] = drift(tg, np.c_[gt["x"], gt["y"]], t0, t1)
    # estimate against truth
    te = est["timestamp"] * 1e-6
    w = (te >= t0) & (te <= t1)
    ned = np.c_[gt["x"], gt["y"], gt["z"]]
    has_ref = bool(np.any(est["xy_global"][w] > 0)) and np.all(np.isfinite(est["ref_lat"][w]))
    if has_ref:
        refs = np.unique(np.c_[est["ref_lat"][w], est["ref_lon"][w], est["ref_alt"][w]], axis=0)
        if len(refs) != 1:
            raise ValueError(f"the EKF origin changes inside the hold ({len(refs)} origins)")
        world = (gt["ref_lat"][-1], gt["ref_lon"][-1], gt["ref_alt"][-1])
        moved = gte.truth_ned_in_ekf_frame(ned, world, tuple(refs[0]))
        # horizontally the EKF's frame hangs on its GPS origin; vertically,
        # with vision as the height reference (EKF2_HGT_REF 3), it follows
        # the vision frame (the world's NED), not ref_alt (seen 2026-12-26:
        # 0.23 m off with the GPS shift applied)
        hgt_vision = (rep.get("params") or {}).get("EKF2_HGT_REF") == 3
        ned = np.c_[moved[:, :2], ned[:, 2] if hgt_vision else moved[:, 2]]
        rep["frame"] = ("EKF global origin (truth moved into it horizontally"
                        + (", height in the vision frame)" if hgt_vision else " and vertically)"))
    else:
        rep["frame"] = "no EKF global origin: local frame = vision frame = world NED"
    h = gte.horizontal_error(te[w], np.c_[est["x"][w], est["y"][w]], tg, ned[:, :2], max_gap_s=0.1)
    keep, z = gte._interp(te[w], tg, ned[:, 2:3], 0.1)
    rep["est_error"] = {"horizontal": gte.stats(h["errors"]),
                        "vertical": gte.stats(np.abs(est["z"][w] - z[:, 0])[keep]),
                        "dropped": h["dropped"],
                        "xy_valid_share": float(np.mean(est["xy_valid"][w] > 0))}
    np.savetxt(run_dir / "est.csv", np.c_[te[w], est["x"][w], est["y"][w], est["z"][w]], delimiter=",",
               header="t_s,x,y,z", comments="")
    tw = (tg >= t0 - 1) & (tg <= t1 + 1)
    np.savetxt(run_dir / "truth.csv", np.c_[tg[tw], ned[tw]], delimiter=",",
               header="t_s,x_ekf,y_ekf,z_ekf", comments="")
    # negative test
    ev_off = [a for a, act, _ in events if act.startswith("param set EKF2_EV_CTRL 0")]
    if ev_off:
        a = ev_off[0]
        tf = fl["timestamp"] * 1e-6
        nav_t, nav = st["timestamp"] * 1e-6, st["nav_state"]
        left = posctl_exit_after(nav_t, nav, a, t0 + float(flight.get("hold_s") or np.inf))
        rep["ev_off"] = {
            "at_px4_s": round(a, 3),
            "flag_false_after_s": {f: (None if (x := first_false_after(tf, fl[f], a)) is None else round(x - a, 3))
                                   for f in EV_FLAGS},
            "left_posctl_after_s": round(left[0] - a, 3) if left else None,
            "nav_state_after": left[1] if left else None,
            "node_saw_left_posctl": flight.get("left_posctl"),
            "xy_valid_false_after_s": (None if (x := first_false_after(te, est["xy_valid"], a)) is None
                                       else round(x - a, 3)),
        }
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("batch", type=Path)
    a = ap.parse_args(argv)
    runs = []
    for d in sorted(a.batch.glob("run*/"), key=lambda p: int(p.name[3:])):
        rep = report_run(d)
        (d / "report.json").write_text(json.dumps(rep, indent=2) + "\n")
        runs.append(rep)
    done = [x for x in runs if "drift_truth" in x]
    s = {"runs": runs, "ok": sum(x["status"] == "ok" for x in runs), "of": len(runs)}
    if done:
        s["hold_s"] = [round(x["hold_window_px4_s"][1] - x["hold_window_px4_s"][0], 2) for x in done]
        s["drift_truth_median_m"] = [round(x["drift_truth"]["median"], 4) for x in done]
        s["drift_truth_max_m"] = [round(x["drift_truth"]["max"], 4) for x in done]
        s["est_error_median_m"] = [round(x["est_error"]["horizontal"]["median"], 4) for x in done]
        s["est_error_max_m"] = [round(x["est_error"]["horizontal"]["max"], 4) for x in done]
        s["ev_flags_true_share_min"], s["gps_flags_true_share_max"] = flag_summary(done)
    (a.batch / "report.json").write_text(json.dumps(s, indent=2) + "\n")
    print(json.dumps({k: v for k, v in s.items() if k != "runs"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())

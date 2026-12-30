#!/usr/bin/env python3
"""sitl_slam_hold_report.py — the step-18 numbers from a
run_sitl_slam_ev_hold.sh batch: the Position-mode hold on the live SLAM
after the GPS fusion was cut in flight (ROADMAP step-18, §0).

Everything comes from PX4's own log (ULog, through pyulog's ulog2csv in the
px4py venv, as tools/sitl_slam_ev_report.py reads it), on PX4's clock,
which in lockstep SITL is Gazebo's:
- the hold: the first stretch of POSCTL after the offboard take-off
  (tools/sitl_ev_report.py); the cut: the flight's `param set
  EKF2_GPS_CTRL 0` event where its command had finished, moved into PX4 time
  (node time - the node's hold start + the hold's start in the log);
- the window: from the cut to the end of the hold; the stretch before it
  (GPS and SLAM fused together) is reported as "before";
- drift: how far the truth at base_link (vehicle_local_position_groundtruth
  moved there as in sitl_slam_ev_report.py) moved horizontally from where
  it was at the cut: median, max, at the end — the ROADMAP's figure;
- the estimate: vehicle_local_position with its own resets taken out
  (delta_xy at each xy_reset_counter step; the cut itself resets EKF2's
  position to the vision's, ev_pos_control.cpp), its displacement since the
  cut against the truth's (how far PX4 believed it moved versus how far it
  did), the resets in the window and their size;
- flags (estimator_status_flags, sample-and-hold): share of the window each
  EV / GNSS flag was true, how long cs_gnss_pos took to go false after the
  cut; whether PX4 left POSCTL before the planned end; xy_valid share;
- vision in the window: vehicle_visual_odometry samples and reset_counter
  steps, latency (PX4's arrival - timestamp_sample), the EV position
  innovations (|innovation|, test ratio, fused and rejected shares);
- step-19, per gap over 0.5 s between vision samples in the window: when
  cs_ev_pos went false and came back, the truth's drift during the gap and
  5 s past it, xy_valid's lowest value, EKF resets after it; the batch's
  injected faults (meta.json's ev_faults).
- step-21: the share of vision samples with latency <= 0 ("capped"):
  uXRCE-DDS caps timestamp_sample at its arrival (step-19), so a time offset
  larger than the latency shows up on PX4's side only as latency 0; a run
  with more than CAPPED_WARN_SHARE of them gets a WARNING in the summary.
Writes <run>/hold_report.json and hold_drift.csv (truth and estimate
displacement since the cut, 10 Hz), <batch>/hold_report.json and hold_summary.md
(with the verdict against --threshold, §0's 0.5 m); prints the summary.

Usage: tools/sitl_slam_hold_report.py <batch dir> [--threshold M]
Exit: 0, 1 when no run could be reported, 2 usage error.
"""
import argparse
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
GPS_CUT = "param set EKF2_GPS_CTRL 0"
EV_FLAGS = ("cs_ev_pos", "cs_ev_hgt")
GNSS_FLAGS = ("cs_gnss_pos", "cs_gnss_vel", "cs_gps_hgt")
CAPPED_WARN_SHARE = 0.1
OTHER_FLAGS = ("cs_baro_hgt", "cs_mag_hdg", "cs_mag_3d", "cs_inertial_dead_reckoning")   # which height and heading EKF2 fell back on


def _load(name):
    spec = importlib.util.spec_from_file_location(name, HERE / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def gps_cut_px4_s(events, node_hold_start, px4_hold_start):
    """PX4 time of the GPS cut: where its command had finished (node time)."""
    for e in events:
        if e.get("action", "").startswith(GPS_CUT):
            if e.get("rc") not in (0, None):
                raise ValueError(f"the GPS cut failed (rc {e.get('rc')})")
            return float(e.get("done_sim_s", e["sim_s"])) - node_hold_start + px4_hold_start
    raise ValueError(f"the flight has no '{GPS_CUT}' event")


def moves_after_cut(moves, events, node_hold_start):
    """How many of flight.json's stick moves ([at_s into the hold, dur_s,
    pitch, roll], step-21) end after the GPS cut: such a flight moved on
    purpose on the SLAM alone, so its drift is not a hold (review)."""
    for e in events:
        if e.get("action", "").startswith(GPS_CUT):
            cut = float(e.get("done_sim_s", e["sim_s"])) - node_hold_start
            return sum(1 for m in moves if m[0] + m[1] > cut)
    return 0


def without_resets(xy, reset_counter, delta_xy):
    """The estimate with its own resets taken out: at each step of the
    (8-bit, wrapping) reset counter, PX4 reports the jump in delta_xy, which
    holds until the next reset; subtract the jumps so far."""
    xy = np.asarray(xy, float)
    rc = np.asarray(reset_counter).astype(int)
    dxy = np.asarray(delta_xy, float)
    jump = np.zeros_like(xy)
    steps = np.flatnonzero(np.diff(rc) != 0) + 1
    for i in steps:
        jump[i:] += dxy[i]
    return xy - jump


def missed_resets(reset_counter):
    """Logged counter steps over one (mod 256): resets between two samples,
    whose earlier jumps delta_xy no longer shows (review)."""
    d = np.diff(np.asarray(reset_counter).astype(int)) % 256
    return int(np.sum(d > 1))


def drift_or_none(t, xy, t0, t1, min_s=0.5):
    """drift_from, or None for a stretch under min_s (--settle 0: no
    'before' stretch to speak of, review)."""
    if t1 - t0 < min_s:
        return None
    try:
        return drift_from(t, xy, t0, t1)
    except ValueError:
        return None


def drift_from(t, xy, t0, t1):
    """Horizontal distance from the first sample at or after t0, over [t0, t1]."""
    t, xy = np.asarray(t, float), np.asarray(xy, float)
    w = (t >= t0) & (t <= t1)
    if not w.any():
        raise ValueError("no sample in the window")
    d = np.linalg.norm(xy[w] - xy[w][0], axis=1)
    return {"median": float(np.median(d)), "max": float(d.max()), "end": float(d[-1]), "n": int(w.sum())}


def estimate_drift_error(te, est_xy, tg, truth_xy, t0, t1):
    """|(est(t) - est(t0)) - (truth(t) - truth(t0))| over [t0, t1], the truth
    interpolated onto the estimate's samples: how far the believed motion
    since t0 was from the real one (a constant offset cancels)."""
    te, est_xy = np.asarray(te, float), np.asarray(est_xy, float)
    tg, truth_xy = np.asarray(tg, float), np.asarray(truth_xy, float)
    w = (te >= t0) & (te <= t1) & (te >= tg[0]) & (te <= tg[-1])
    if not w.any():
        raise ValueError("no estimate sample in the window")
    tr = np.c_[np.interp(te[w], tg, truth_xy[:, 0]), np.interp(te[w], tg, truth_xy[:, 1])]
    e = est_xy[w] - est_xy[w][0] - (tr - tr[0])
    d = np.linalg.norm(e, axis=1)
    return {"median": float(np.median(d)), "max": float(d.max()), "end": float(d[-1]), "n": int(w.sum())}


def first_false_after(t, v, after):
    t, v = np.asarray(t, float), np.asarray(v, float)
    i = np.flatnonzero((t >= after) & (v < 0.5))
    return float(t[i[0]]) if len(i) else None


def first_true_after(t, v, after):
    t, v = np.asarray(t, float), np.asarray(v, float)
    i = np.flatnonzero((t >= after) & (v > 0.5))
    return float(t[i[0]]) if len(i) else None


def vision_gaps(t, min_gap, after, before):
    """Gaps over min_gap s between vision samples (timestamp_sample, PX4
    time) that overlap [after, before]: start = the last sample before the
    gap (review: the samples are no longer cut to the window first, which
    hid a gap across its edge)."""
    t = np.sort(np.asarray(t, float))
    d = np.diff(t)
    return [{"start_s": float(t[i]), "length_s": float(d[i])} for i in np.flatnonzero(d > min_gap)
            if t[i] + d[i] >= after and t[i] <= before]


def main_gap(gaps):
    """The longest gap of a run: every gap figure of the summary comes from
    this one (review)."""
    return max(gaps, key=lambda g: g["length_s"]) if gaps else None


def gap_response(gap, tf, ev_pos, tg, xy, after_s=5.0):
    """EKF2 and the vehicle around one vision gap (step-19): when cs_ev_pos
    went false after the gap began, when it came back after the gap ended,
    and how far the truth moved from the gap's start, during the gap and up
    to after_s past it."""
    a, b = gap["start_s"], gap["start_s"] + gap["length_s"]
    off = first_false_after(tf, ev_pos, a)
    if off is not None and off > b:   # review: a later drop is not this gap's
        off = None
    back = None if off is None else first_true_after(tf, ev_pos, off)
    tg, xy = np.asarray(tg, float), np.asarray(xy, float)
    p0 = np.r_[np.interp(a, tg, xy[:, 0]), np.interp(a, tg, xy[:, 1])]

    def d(t1):   # None when no truth sample falls inside (review)
        w = (tg >= a) & (tg <= t1)
        return float(np.max(np.linalg.norm(xy[w] - p0, axis=1))) if w.any() else None
    return {"ev_pos_false_after_s": None if off is None else round(off - a, 3),
            "ev_pos_back_after_end_s": None if back is None else round(back - b, 3),
            "drift_in_gap_m": d(b), "drift_gap_and_after_m": d(b + after_s)}


def verdict(max_drifts, threshold):
    m = float(max(max_drifts))
    return {"threshold_m": threshold, "max_m": m, "below": m < threshold}


def latency_stats(lat_ms):
    """PX4-side latency (arrival - timestamp_sample) [ms]: median, min, max
    and the share capped at the arrival (<= 0; step-19)."""
    lat_ms = np.asarray(lat_ms, float)
    if not len(lat_ms):
        return None
    return {"median": float(np.median(lat_ms)), "min": float(lat_ms.min()), "max": float(lat_ms.max()),
            "capped_share": float(np.mean(lat_ms <= 0))}


def warnings(s):
    """The summary's WARNING lines (step-21: capped timestamps; step-18:
    resets between logged samples)."""
    w = []
    if s.get("vision_latency_capped_runs"):
        runs = ", ".join(f"run {r}" for r in s["vision_latency_capped_runs"])
        w.append(f"WARNING: {runs}: over {CAPPED_WARN_SHARE:.0%} of the vision samples arrived with latency <= 0; "
                 "PX4 caps timestamp_sample at its arrival, so the poses claim a later time than they "
                 "were taken (a time offset larger than the latency, step-19): check the timestamps")
    if s.get("est_missed_resets"):
        w.append(f"WARNING: {s['est_missed_resets']} EKF reset(s) fell between two logged samples; "
                 "the est_drift_error figures leave their jumps in")
    return w


def batch_verdict(reps, threshold, hold_s=None, slack_s=0.5):
    """The ROADMAP's reading: every run reported, none left Position mode,
    each window as long as the hold asked for, and the largest drift under
    the threshold. why_not lists what failed (review: a verdict from the
    reported runs alone said 'below' for a batch with failed runs)."""
    ok = [r for r in reps if "drift_truth" in r]
    v = verdict([r["drift_truth"]["max"] for r in ok], threshold) if ok else {"threshold_m": threshold, "max_m": None, "below": False}
    why = []
    if len(ok) < len(reps):
        why.append(f"{len(reps) - len(ok)} of {len(reps)} runs not reported")
    if any(r.get("left_posctl") for r in ok):
        why.append("left Position mode early")
    if hold_s is not None and any((r.get("window_s") or 0) < hold_s - slack_s for r in ok):
        why.append(f"a window shorter than {hold_s} s")
    if any(r.get("moves_after_cut") for r in ok):
        why.append("moved after the GPS cut (--square): not a hold")
    if ok and not v["below"]:
        why.append("drift over the threshold")
    v["below"] = bool(ok) and not why
    v["why_not"] = "; ".join(why) or None
    return v


def report_run(run_dir):
    sev = _load("sitl_ev_report")
    sse = _load("sitl_slam_ev_report")
    run_dir = Path(run_dir)
    rj = json.loads((run_dir / "run.json").read_text())
    rep = {"run": rj.get("run"), "status": rj.get("status")}
    ulgs = sorted((run_dir / "px4").glob("log/*/*.ulg"))
    if rj.get("status") != "ok" or not ulgs:
        return rep
    flight = rj.get("flight") or {}
    u = sse.read_ulog(ulgs[-1], run_dir / "ulog_csv")
    st, est, gt, att, fl = (u["vehicle_status"], u["vehicle_local_position"],
                            u["vehicle_local_position_groundtruth"], u["vehicle_attitude_groundtruth"],
                            u["estimator_status_flags"])
    h0, h1 = sev.hold_window(st["timestamp"] * 1e-6, st["nav_state"])
    hw = flight.get("hold_window_s") or [None, None]
    if hw[0] is None:
        raise ValueError("flight.json has no hold window")
    cut = gps_cut_px4_s(flight.get("events", []), hw[0], h0)
    planned_end = h0 + float(flight.get("hold_s") or np.inf)
    rep["planned_window_s"] = round(planned_end - cut, 2) if np.isfinite(planned_end) else None
    rep["hold_px4_s"] = [h0, h1]
    rep["gps_cut_px4_s"] = cut
    rep["window_s"] = round(h1 - cut, 2)
    rep["moves_after_cut"] = moves_after_cut(flight.get("moves") or [], flight.get("events", []), hw[0])
    # truth at base_link
    tg = gt["timestamp"] * 1e-6
    _, q = sse.interp(tg, att["timestamp"] * 1e-6, np.c_[[sse.col(att, "q", i) for i in range(4)]].T, max_gap_s=1.0)
    truth = sse.base_link_truth(np.c_[gt["x"], gt["y"], gt["z"]], q, sse.base_link_in_model_frd())
    rep["drift_truth"] = drift_from(tg, truth[:, :2], cut, h1)
    rep["drift_truth_before"] = drift_or_none(tg, truth[:, :2], h0, cut)
    # the estimate, its resets taken out
    te = est["timestamp"] * 1e-6
    rc = est["xy_reset_counter"]
    rep["est_missed_resets"] = missed_resets(rc[(te >= cut - 1.0) & (te <= h1)])
    dxy = np.c_[sse.col(est, "delta_xy", 0), sse.col(est, "delta_xy", 1)]
    cont = without_resets(np.c_[est["x"], est["y"]], rc, dxy)
    rep["est_drift_error"] = estimate_drift_error(te, cont, tg, truth[:, :2], cut, h1)
    # for plots: truth and estimate (resets taken out) since the cut, 10 Hz
    grid = np.arange(cut, h1, 0.1)
    tr = np.c_[np.interp(grid, tg, truth[:, 0]), np.interp(grid, tg, truth[:, 1])]
    es = np.c_[np.interp(grid, te, cont[:, 0]), np.interp(grid, te, cont[:, 1])]
    np.savetxt(run_dir / "hold_drift.csv", np.c_[grid - cut, tr - tr[0], es - es[0]], delimiter=",",
               fmt="%.4f", header="t_since_cut_s,truth_dx,truth_dy,est_dx,est_dy", comments="")
    steps = np.flatnonzero(np.diff(rc.astype(int)) != 0) + 1
    rep["est_resets"] = [{"after_cut_s": round(float(te[i] - cut), 3), "dxy_m": round(float(np.linalg.norm(dxy[i])), 4)}
                         for i in steps if cut - 1.0 <= te[i] <= h1]
    w = (te >= cut) & (te <= h1)
    rep["xy_valid_share"] = float(np.mean(est["xy_valid"][w] > 0))
    # flags
    tf = fl["timestamp"] * 1e-6
    rep["flags_share"] = {f: round(sse.share_true(tf, fl[f], cut, h1), 4) for f in EV_FLAGS + GNSS_FLAGS + OTHER_FLAGS}
    rep["flags_share_before"] = (None if cut - h0 < 0.5 else
                                 {f: round(sse.share_true(tf, fl[f], h0, cut), 4)
                                  for f in EV_FLAGS + GNSS_FLAGS + OTHER_FLAGS})
    off = first_false_after(tf, fl["cs_gnss_pos"], cut)
    rep["gnss_pos_false_after_s"] = None if off is None else round(off - cut, 3)
    left = sev.posctl_exit_after(st["timestamp"] * 1e-6, st["nav_state"], cut, planned_end)
    rep["left_posctl"] = None if left is None else {"after_cut_s": round(left[0] - cut, 3), "nav_state": left[1]}
    # vision in the window
    vo = u["vehicle_visual_odometry"]
    if vo is not None:
        ev_t = vo["timestamp_sample"] * 1e-6
        vrc = vo["reset_counter"].astype(int)
        vw = (ev_t >= cut) & (ev_t <= h1)
        vsteps = np.flatnonzero(np.diff(vrc) != 0) + 1
        lat = (vo["timestamp"] - vo["timestamp_sample"]) * 1e-3
        rep["vision_latency_ms"] = latency_stats(lat[vw])
        rep["vision_gaps"] = []
        for gp in vision_gaps(ev_t, 0.5, cut, h1):
            gp.update(gap_response(gp, tf, fl["cs_ev_pos"], tg, truth[:, :2]))
            gp["after_cut_s"] = round(gp["start_s"] - cut, 3)
            gp["est_resets_after_end_s"] = [round(float(te[i] - gp["start_s"] - gp["length_s"]), 3)
                                            for i in steps if gp["start_s"] <= te[i] <= gp["start_s"] + gp["length_s"] + 5]
            xv = est["xy_valid"][(te >= gp["start_s"]) & (te <= gp["start_s"] + gp["length_s"])]
            gp["xy_valid_min"] = float(np.min(xv)) if len(xv) else None
            rep["vision_gaps"].append(gp)
        rep["vision"] = {"n": int(vw.sum()),
                         "resets_after_cut_s": [round(float(ev_t[i] - cut), 3) for i in vsteps if cut <= ev_t[i] <= h1],
                         "resets_before_cut": int(sum(1 for i in vsteps if ev_t[i] < cut))}
    a = u.get("estimator_aid_src_ev_pos")
    if a is not None:
        rep["ev_pos_innovation"] = sse.innovation_stats(a, cut, h1, 2)
    return rep


def med(xs):
    xs = [x for x in xs if x is not None]
    return {"median": float(np.median(xs)), "min": float(min(xs)), "max": float(max(xs)), "n": len(xs)} if xs else None


def summarize(reps, threshold):
    ok = [r for r in reps if "drift_truth" in r]
    g = lambda f: med([f(r) for r in ok])
    s = {"runs": len(reps), "reported": len(ok),
         "window_s": g(lambda r: r.get("window_s")),
         "drift_truth_median_m": g(lambda r: r["drift_truth"]["median"]),
         "drift_truth_max_m": g(lambda r: r["drift_truth"]["max"]),
         "drift_truth_end_m": g(lambda r: r["drift_truth"]["end"]),
         "drift_truth_before_cut_max_m": g(lambda r: (r.get("drift_truth_before") or {}).get("max")),
         "est_missed_resets": sum(r.get("est_missed_resets") or 0 for r in ok),
         "est_drift_error_median_m": g(lambda r: r["est_drift_error"]["median"]),
         "est_drift_error_max_m": g(lambda r: r["est_drift_error"]["max"]),
         "cs_ev_pos_share": g(lambda r: (r.get("flags_share") or {}).get("cs_ev_pos")),
         "cs_gnss_pos_share": g(lambda r: (r.get("flags_share") or {}).get("cs_gnss_pos")),
         "gnss_pos_false_after_s": g(lambda r: r.get("gnss_pos_false_after_s")),
         "xy_valid_share": g(lambda r: r.get("xy_valid_share")),
         "vision_resets_in_window": g(lambda r: None if "vision" not in r else len(r["vision"]["resets_after_cut_s"])),
         "ev_pos_innovation_median_m": g(lambda r: (r.get("ev_pos_innovation") or {}).get("norm", {}).get("median")),
         "ev_pos_fused_share": g(lambda r: (r.get("ev_pos_innovation") or {}).get("fused_share")),
         "ev_pos_rejected_share": g(lambda r: (r.get("ev_pos_innovation") or {}).get("rejected_share")),
         "ev_pos_test_ratio_max": g(lambda r: (r.get("ev_pos_innovation") or {}).get("test_ratio_max")),
         "vision_latency_ms_median": g(lambda r: (r.get("vision_latency_ms") or {}).get("median")),
         "vision_gaps": g(lambda r: None if "vision_gaps" not in r else len(r["vision_gaps"])),
         "gap_length_s": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("length_s")),
         "gap_ev_pos_false_after_s": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("ev_pos_false_after_s")),
         "gap_ev_pos_back_after_end_s": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("ev_pos_back_after_end_s")),
         "gap_drift_in_gap_m": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("drift_in_gap_m")),
         "gap_drift_and_5s_after_m": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("drift_gap_and_after_m")),
         "gap_xy_valid_min": g(lambda r: (main_gap(r.get("vision_gaps") or []) or {}).get("xy_valid_min")),
         "vision_latency_capped_runs": [r["run"] for r in ok
                                        if ((r.get("vision_latency_ms") or {}).get("capped_share") or 0) > CAPPED_WARN_SHARE],
         "left_posctl": sum(1 for r in ok if r.get("left_posctl"))}
    planned = [r.get("planned_window_s") for r in ok if r.get("planned_window_s")]
    s["verdict"] = batch_verdict(reps, threshold, hold_s=min(planned) if planned else None)
    return s


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("batch", type=Path)
    ap.add_argument("--threshold", type=float, default=0.5, help="§0's provisional drift limit [m]")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    reps = []
    for rj in sorted(Path(a.batch).glob("run*/run.json"),
                     key=lambda p: int(p.parent.name[3:]) if p.parent.name[3:].isdigit() else 0):
        try:
            rep = report_run(rj.parent)
            (rj.parent / "hold_report.json").write_text(json.dumps(rep, indent=2) + "\n")
        except Exception as e:   # noqa: BLE001 - one odd run must not sink the batch
            rep = {"run": rj.parent.name, "error": f"{type(e).__name__}: {e}"}
        reps.append(rep)
    s = summarize(reps, a.threshold)
    try:
        s["ev_faults"] = json.loads((a.batch / "meta.json").read_text()).get("ev_faults")
    except (OSError, ValueError):
        s["ev_faults"] = None
    (a.batch / "hold_report.json").write_text(json.dumps({"summary": s, "runs": reps}, indent=2) + "\n")
    if not s["reported"]:
        print(f"error: no run in {a.batch} could be reported", file=sys.stderr)
        return 1
    f = lambda x: f"{x['median']:.4f} ({x['min']:.4f}–{x['max']:.4f})"
    lines = [f"# Position hold on the SLAM, GPS cut: {a.batch.name}", "",
             f"{s['reported']}/{s['runs']} runs reported; median (min–max) over runs."
             + (f" Injected faults: {', '.join(s['ev_faults'])}." if s.get("ev_faults") else ""), "",
             "| quantity | value |", "|---|---|"]
    for k, v in s.items():
        if isinstance(v, dict) and "median" in v:
            lines.append(f"| {k} | {f(v)} |")
    lines += ["", f"left Position mode early: {s['left_posctl']} run(s)",
              f"largest drift {s['verdict']['max_m']:.3f} m against {a.threshold} m: "
              + ("below, every run held the whole window" if s["verdict"]["below"]
                 else f"NOT accepted ({s['verdict']['why_not']})")]
    lines += warnings(s)
    (a.batch / "hold_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())

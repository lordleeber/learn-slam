#!/usr/bin/env python3
"""sitl_slam_ev_report.py — the step-17 numbers from a
run_sitl_gps_square.sh --slam MODE --ev batch: EKF2 fusing the live SLAM
as external vision with GPS on (ROADMAP step-17, G8, G12, G16).

Everything comes from PX4's own log (ULog, through pyulog's ulog2csv in the
px4py venv), on PX4's clock, which in lockstep SITL is Gazebo's:
- the flight window: from lift-off (the truth 0.5 m up after OFFBOARD) to
  AUTO_LAND, as tools/sitl_gps_report.py;
- the truth at base_link: vehicle_local_position_groundtruth is GZBridge's
  copy of the Gazebo MODEL pose (NED around the world origin), and base_link
  sits above it by x500_base's <pose> (step-16), so it is moved there with
  vehicle_attitude_groundtruth and that offset (tools/sim_truth.py, from the
  model files): the EKF, the GPS antenna (x500_base's navsat sensor is on
  base_link) and tools/slam_to_px4.py all mean base_link;
- estimator_status_flags (published on change, sample-and-hold): share of
  the window each flag was true, and of the window after the first vision
  sample PX4 got (stereo_inertial sends nothing before ORB-SLAM3 tracks);
- innovations of estimator_aid_src_ev_pos (2-D) and _ev_hgt (1-D) in the
  window: |innovation| statistics, test ratio, fused and rejected shares;
- vision input: vehicle_visual_odometry (logged with SDLOG_PROFILE 3):
  count, interval, latency = timestamp (PX4's arrival) - timestamp_sample
  (the image's time), reset_counter steps, and against <run>/slam/ev_sent.csv
  (what tools/slam_to_px4.py sent) how many were lost inside the span the
  log covers (the logger starts after the first samples, stops at disarm);
- three ways against the base_link truth, horizontal error statistics:
  GPS (vehicle_gps_position, projected around the world origin), SLAM (the
  vision samples at timestamp_sample, SE(3)-aligned to the truth per reset
  segment: each reset is a new SLAM world; segments under --min-samples
  left out) and the EKF (vehicle_local_position, the truth moved into the
  EKF's frame as tools/gps_truth_error.py); vertical too for the EKF;
- the SLAM's time lag: the lag (grid -100..+100 ms by 4 ms, the image
  interval's grid) minimising the aligned error on the longest segment;
- at each reset inside the window: how much the EKF's horizontal error
  changed from 0.5 s before to 0.5 s after (a fused jump would show here);
- headings: the EKF's yaw error (vehicle_attitude against
  vehicle_attitude_groundtruth) at lift-off, at the end and its largest in
  the window; and the heading of the rotation EKF2 applied to the vision
  positions (ev_pos_control.cpp, FRD frame: measurement = R_ev_to_ekf * p_ev,
  observation = measurement - bias, so it comes back from observation +
  estimator_ev_pos_bias against the vision sample, positions over 3 m from
  the vision origin) against the true one (the SE(3) alignment of the
  longest segment), in the window.
Writes <run>/ev_report.json, <batch>/ev_report.json and ev_summary.md; prints
the summary.

Usage: tools/sitl_slam_ev_report.py <batch dir> [--min-samples N]
Exit: 0, 1 when no run could be reported, 2 usage error.
"""
import argparse
import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
PX4_VENV = REPO / "third_party" / "opt" / "px4-venv"
TOPICS = ("vehicle_status", "vehicle_local_position", "vehicle_local_position_groundtruth",
          "vehicle_attitude_groundtruth", "estimator_status_flags", "estimator_aid_src_ev_pos",
          "estimator_aid_src_ev_hgt", "vehicle_visual_odometry", "vehicle_gps_position",
          "vehicle_attitude", "estimator_ev_pos_bias")
FLAGS = ("cs_ev_pos", "cs_ev_hgt", "cs_ev_yaw", "cs_ev_vel", "cs_gnss_pos", "cs_gps_hgt", "cs_baro_hgt")


def _load(name):
    spec = importlib.util.spec_from_file_location(name, HERE / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def base_link_in_model_frd():
    """base_link's origin in the model frame, FRD (x500_base's <pose>, through
    the merged includes; tools/sim_truth.py)."""
    st = _load("sim_truth")
    model = REPO / "sim/models/x500_stereo/model.sdf"
    _, t = st.base_link_in_model(model, [REPO / "sim/models", REPO / "third_party/src/px4/Tools/simulation/gz/models"])
    return np.array([t[0], -t[1], -t[2]])


def quat_to_R(q):
    """(N,4) Hamilton w,x,y,z (body FRD -> NED) -> (N,3,3)."""
    q = np.asarray(q, float)
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    w, x, y, z = q.T
    return np.stack([np.c_[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     np.c_[2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     np.c_[2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]], axis=1)


def base_link_truth(p_model_ned, q_wxyz, lever_frd):
    return np.asarray(p_model_ned, float) + quat_to_R(q_wxyz) @ np.asarray(lever_frd, float)


def share_true(t, v, t0, t1):
    """Share of [t0, t1] the sample-and-hold signal (t, v) was true."""
    t, v = np.asarray(t, float), np.asarray(v, float)
    if len(t) == 0 or t[0] > t0:
        raise ValueError("the signal has no sample at or before the window's start")
    if t1 <= t0:
        return None
    edges = np.r_[np.clip(t, t0, t1), t1]
    return float(np.sum(np.diff(edges) * (v > 0.5)) / (t1 - t0))


def stats(err):
    err = np.asarray(err, float)
    if len(err) == 0:
        return {"n": 0}
    return {"n": int(len(err)), "median": float(np.median(err)), "p95": float(np.percentile(err, 95)),
            "max": float(err.max()), "rmse": float(math.sqrt(np.mean(err ** 2)))}


def col(a, base, i=None):
    """a column of a ulog2csv table (np.genfromtxt turns q[0] into q0) or of a dict."""
    names = a.dtype.names if hasattr(a, "dtype") else list(a.keys())
    for n in ((f"{base}[{i}]", f"{base}{i}") if i is not None else (base,)):
        if n in names:
            return np.asarray(a[n], float)
    raise KeyError(f"no column {base}" + ("" if i is None else f"[{i}]"))


def interp(t_q, t, v, max_gap_s=0.1):
    t, t_q, v = np.asarray(t, float), np.asarray(t_q, float), np.asarray(v, float)
    inside = (t_q >= t[0]) & (t_q <= t[-1])
    j = np.clip(np.searchsorted(t, t_q), 1, len(t) - 1)
    keep = inside & ((t[j] - t[j - 1]) <= max_gap_s)
    return keep, np.column_stack([np.interp(t_q, t, c) for c in v.T])


def umeyama_se3(a, b):
    """R, t minimising |R a + t - b| (rows are points)."""
    ma, mb = a.mean(0), b.mean(0)
    U, _, Vt = np.linalg.svd((b - mb).T @ (a - ma))
    S = np.eye(3)
    S[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ S @ Vt
    return R, mb - R @ ma


def aligned_errors(ev_p, truth_p):
    R, t = umeyama_se3(ev_p, truth_p)
    d = ev_p @ R.T + t - truth_p
    return np.linalg.norm(d[:, :2], axis=1), np.abs(d[:, 2])


def last_segment(segs, min_samples=20):
    """The last segment with at least min_samples samples (review: a heading
    sync just before the end leaves a stub whose alignment is noise)."""
    ok = [s for s in segs if s["n"] >= min_samples]
    return ok[-1] if ok else None


def slam_error(ev_t, ev_p, rc, truth_t, truth_p, min_samples=20):
    keep, tp = interp(ev_t, truth_t, truth_p)
    ev_t, ev_p, rc, tp = np.asarray(ev_t)[keep], np.asarray(ev_p, float)[keep], np.asarray(rc)[keep], tp[keep]
    h, v, used, segs = [], [], 0, []
    starts = np.r_[0, np.flatnonzero(np.diff(rc) != 0) + 1, len(rc)]
    for a, b in zip(starts[:-1], starts[1:]):
        segs.append({"reset_counter": int(rc[a]), "n": int(b - a), "from_s": float(ev_t[a]), "to_s": float(ev_t[b - 1])})
        if b - a < min_samples:
            continue
        eh, ez = aligned_errors(ev_p[a:b], tp[a:b])
        h.append(eh)
        v.append(ez)
        used += 1
    h = np.concatenate(h) if h else np.zeros(0)
    v = np.concatenate(v) if v else np.zeros(0)
    return {"segments": used, "segment_list": segs, "samples_used": int(len(h)), "samples": int(len(rc)),
            "horizontal": stats(h), "vertical": stats(v)}


def best_lag(ev_t, ev_p, truth_t, truth_p, lags):
    best = None
    for lag in lags:
        keep, tp = interp(np.asarray(ev_t, float) + lag, truth_t, truth_p)
        if keep.sum() < 10:
            continue
        eh, ez = aligned_errors(np.asarray(ev_p, float)[keep], tp[keep])
        r = float(np.sqrt(np.mean(eh ** 2 + ez ** 2)))
        if best is None or r < best[1]:
            best = (float(lag), r)
    if best is None:
        raise ValueError("no lag leaves samples inside the truth")
    return round(best[0], 6)


def yaw_error_deg(ekf_deg, true_deg):
    return (np.asarray(ekf_deg, float) - np.asarray(true_deg, float) + 180.0) % 360.0 - 180.0


def yaw_deg(q_wxyz):
    q = np.asarray(q_wxyz, float)
    w, x, y, z = q.T
    return np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def applied_heading_deg(obs_xy, bias_xy, ev_xy, min_r=3.0):
    """Median heading [deg] of the rotation taking ev_xy to observation + bias."""
    m = np.asarray(obs_xy, float) + np.asarray(bias_xy, float)
    p = np.asarray(ev_xy, float)
    ok = np.hypot(p[:, 0], p[:, 1]) > min_r
    if not ok.any():
        return None
    a = np.degrees(np.arctan2(m[ok, 1], m[ok, 0]) - np.arctan2(p[ok, 1], p[ok, 0]))
    a = (a + 180.0) % 360.0 - 180.0
    ref = np.median(a)
    return float(ref + np.median((a - ref + 180.0) % 360.0 - 180.0))


def transport(sent_us, logged_us):
    """What tools/slam_to_px4.py sent against what PX4 logged, by
    timestamp_sample, inside the span the log covers."""
    sent = np.unique(np.asarray(sent_us, np.int64))
    logged = np.unique(np.asarray(logged_us, np.int64))
    inside = sent[(sent >= logged.min()) & (sent <= logged.max())]
    return {"sent": int(len(sent)), "inside_logged_span": int(len(inside)),
            "lost_inside": int(len(np.setdiff1d(inside, logged))), "logged": int(len(logged))}


def transport_comparable(ev_stats):
    """False when tools/slam_to_px4.py ran with a time fault (step-19): the
    sent timestamp_sample carries the offset and PX4 caps it at arrival, so
    sent and logged cannot be matched (review)."""
    return not ((ev_stats.get("fault") or {}).get("dt_ms") or 0)


def jump_across(t, err_xy, at, half_s):
    t, err_xy = np.asarray(t, float), np.asarray(err_xy, float)
    b, a = np.flatnonzero(t <= at - half_s), np.flatnonzero(t >= at + half_s)
    if len(b) == 0 or len(a) == 0:
        return None
    return float(np.linalg.norm(err_xy[a[0]] - err_xy[b[-1]]))


def innovation_stats(a, t0, t1, dims, skip_samples_s=()):
    """In [t0, t1] by timestamp; skip_samples_s: vision sample times (s) whose
    fusion step is left out (within 10 ms of timestamp_sample: EKF2 dates a
    sample dt/2 earlier)."""
    t = np.asarray(a["timestamp"], float) * 1e-6
    w = (t >= t0) & (t <= t1)
    skipped = 0
    if len(skip_samples_s):
        ts = np.asarray(a["timestamp_sample"], float) * 1e-6
        near = np.min(np.abs(ts[:, None] - np.asarray(skip_samples_s, float)[None, :]), axis=1) < 0.010
        skipped = int((w & near).sum())
        w &= ~near
    if not w.any():
        return {"n": 0}
    inn = np.column_stack([col(a, "innovation", i)[w] for i in range(dims)]) if dims > 1 \
        else col(a, "innovation")[w][:, None]
    tr = np.column_stack([col(a, "test_ratio", i)[w] for i in range(dims)]) if dims > 1 \
        else col(a, "test_ratio")[w][:, None]
    return {"n": int(w.sum()), "norm": stats(np.linalg.norm(inn, axis=1)),
            "per_axis_abs_median": [float(np.median(np.abs(c))) for c in inn.T],
            "test_ratio_median": float(np.median(tr.max(axis=1))), "test_ratio_max": float(tr.max()),
            "fused_share": float(np.mean(np.asarray(a["fused"])[w] > 0)),
            "rejected_share": float(np.mean(np.asarray(a["innovation_rejected"])[w] > 0)), "skipped": skipped}


def read_ulog(ulg, tmp):
    tmp.mkdir(parents=True, exist_ok=True)
    subprocess.run([str(PX4_VENV / "bin" / "ulog2csv"), "-m", ",".join(TOPICS), "-o", str(tmp), str(ulg)],
                   check=True, capture_output=True)
    out = {}
    for name in TOPICS:
        f = next(tmp.glob(f"*_{name}_0.csv"), None)
        # atleast_1d: a one-row table is a 0-d array otherwise (review)
        out[name] = np.atleast_1d(np.genfromtxt(f, delimiter=",", names=True)) if f else None
    return out


def report_run(run_dir, min_samples):
    gte = _load("gps_truth_error")
    sgr = _load("sitl_gps_report")
    run_dir = Path(run_dir)
    rj = json.loads((run_dir / "run.json").read_text())
    rep = {"run": rj.get("run"), "status": rj.get("status")}
    ulgs = sorted((run_dir / "px4").glob("log/*/*.ulg"))
    if rj.get("status") != "ok" or not ulgs:
        return rep
    try:
        rep["params"] = json.loads((run_dir / "px4_params.json").read_text())
    except (OSError, ValueError):
        rep["params"] = None
    u = read_ulog(ulgs[-1], run_dir / "ulog_csv")
    st, est, gt, att = (u["vehicle_status"], u["vehicle_local_position"],
                        u["vehicle_local_position_groundtruth"], u["vehicle_attitude_groundtruth"])
    t0, t1 = sgr.flight_window_from_status(st["timestamp"] * 1e-6, st["nav_state"])
    t0 = sgr.liftoff_time(gt["timestamp"] * 1e-6, gt["z"], after=t0)
    rep["window_px4_s"] = [t0, t1]
    # truth at base_link (attitude truth interpolated onto the position truth)
    tg = gt["timestamp"] * 1e-6
    ta = att["timestamp"] * 1e-6
    _, q = interp(tg, ta, np.c_[[col(att, "q", i) for i in range(4)]].T, max_gap_s=1.0)
    lever = base_link_in_model_frd()
    truth = base_link_truth(np.c_[gt["x"], gt["y"], gt["z"]], q, lever)
    rep["truth"] = {"frame": "base_link (model pose + attitude x model files' offset)", "lever_frd_m": lever.tolist()}
    world = (gt["ref_lat"][-1], gt["ref_lon"][-1], gt["ref_alt"][-1])
    # vision input
    vo = u["vehicle_visual_odometry"]
    ev = None
    if vo is not None and len(np.atleast_1d(vo["timestamp"])):
        ev_t = vo["timestamp_sample"] * 1e-6
        lat_ms = (vo["timestamp"] - vo["timestamp_sample"]) * 1e-3
        rc = vo["reset_counter"].astype(int)
        steps = np.flatnonzero(np.diff(rc) != 0) + 1
        ev = {"n": int(len(ev_t)), "interval_ms_median": float(np.median(np.diff(ev_t)) * 1e3),
              "latency_ms": stats(lat_ms), "resets": [{"px4_s": float(ev_t[i]), "reset_counter": int(rc[i])} for i in steps],
              "first_px4_s": float(ev_t[0])}
        sent_csv = run_dir / "slam" / "ev_sent.csv"
        try:
            ev_stats = json.loads((run_dir / "slam" / "ev_stats.json").read_text())
        except (OSError, ValueError):
            ev_stats = {}
        if sent_csv.is_file() and transport_comparable(ev_stats):
            sent = np.genfromtxt(sent_csv, delimiter=",", names=True, dtype=None, encoding=None)
            ev["transport"] = transport(np.atleast_1d(sent["timestamp_sample_us"]), vo["timestamp_sample"])
        elif sent_csv.is_file():
            ev["transport"] = {"not_compared": "time fault: PX4 caps the shifted timestamp_sample"}
    rep["vision_input"] = ev or {"n": 0}
    # flags
    fl = u["estimator_status_flags"]
    tf = fl["timestamp"] * 1e-6
    rep["flags_share"] = {f: share_true(tf, fl[f], t0, t1) for f in FLAGS}
    if ev:
        a = max(t0, ev["first_px4_s"])
        rep["flags_share_after_first_vision"] = {f: share_true(tf, fl[f], a, t1) for f in FLAGS}
        on = np.flatnonzero((tf >= t0) & (fl["cs_ev_pos"] > 0.5))
        rep["cs_ev_pos_first_true_after_liftoff_s"] = float(tf[on[0]] - t0) if len(on) else None
    # innovations
    rep["innovations"] = {
        "ev_pos": innovation_stats(u["estimator_aid_src_ev_pos"], t0, t1, 2) if u["estimator_aid_src_ev_pos"] is not None else {"n": 0},
        "ev_hgt": innovation_stats(u["estimator_aid_src_ev_hgt"], t0, t1, 1) if u["estimator_aid_src_ev_hgt"] is not None else {"n": 0}}
    rs = [r["px4_s"] for r in (ev or {}).get("resets", [])]
    if rs and u["estimator_aid_src_ev_pos"] is not None:
        rep["innovations"]["ev_pos_without_reset_samples"] = innovation_stats(u["estimator_aid_src_ev_pos"], t0, t1, 2, rs)
    # three ways, in the window
    tw = (tg >= t0 - 1) & (tg <= t1 + 1)
    gp = u["vehicle_gps_position"]
    tgp = gp["timestamp_sample"] * 1e-6 if "timestamp_sample" in gp.dtype.names else gp["timestamp"] * 1e-6
    w = (tgp >= t0) & (tgp <= t1)
    ne = np.array([gte.project(world[0], world[1], la, lo) for la, lo in zip(gp["latitude_deg"][w], gp["longitude_deg"][w])])
    keep, tr = interp(tgp[w], tg[tw], truth[tw])
    rep["gps"] = {"horizontal": stats(np.linalg.norm(ne[keep] - tr[keep, :2], axis=1)) if len(ne) else {"n": 0}}
    if ev:
        we = (ev_t >= t0) & (ev_t <= t1)
        p = np.c_[[col(vo, "position", i) for i in range(3)]].T[we]
        rep["slam"] = slam_error(ev_t[we], p, rc[we], tg[tw], truth[tw], min_samples)
        seg = max(rep["slam"]["segment_list"], key=lambda s: s["n"]) if rep["slam"]["segment_list"] else None
        if seg and seg["n"] >= min_samples:
            s = we & (rc == seg["reset_counter"])
            ps = np.c_[[col(vo, "position", i) for i in range(3)]].T[s]
            rep["slam"]["lag_s"] = best_lag(ev_t[s], ps, tg[tw], truth[tw], np.round(np.arange(-0.1, 0.1001, 0.004), 3))
    te = est["timestamp"] * 1e-6
    w = (te >= t0) & (te <= t1) & (est["xy_valid"] > 0)
    refs = np.unique(np.c_[est["ref_lat"][w], est["ref_lon"][w], est["ref_alt"][w]], axis=0)
    if len(refs) != 1:
        raise ValueError(f"the EKF origin changes inside the flight ({len(refs)} origins)")
    ned = gte.truth_ned_in_ekf_frame(truth, world, tuple(refs[0]))
    keep, tr = interp(te[w], tg, ned)
    exy = np.c_[est["x"][w], est["y"][w]][keep] - tr[keep, :2]
    rep["ekf"] = {"horizontal": stats(np.linalg.norm(exy, axis=1)),
                  "vertical": stats(np.abs(est["z"][w][keep] - tr[keep, 2]))}
    if ev:
        rep["ekf"]["jump_across_resets_m"] = [jump_across(te[w][keep], exy, r["px4_s"], 0.5)
                                              for r in ev["resets"] if t0 + 0.5 < r["px4_s"] < t1 - 0.5]
    # headings
    va = u["vehicle_attitude"]
    tq = va["timestamp"] * 1e-6
    _, qt = interp(tq, ta, np.c_[[col(att, "q", i) for i in range(4)]].T, max_gap_s=1.0)
    ye = yaw_error_deg(yaw_deg(np.c_[[col(va, "q", i) for i in range(4)]].T), yaw_deg(qt))
    ww = (tq >= t0) & (tq <= t1)
    rep["ekf_yaw_error_deg"] = {"at_liftoff": float(ye[ww][0]), "at_end": float(ye[ww][-1]),
                                "max_abs": float(np.abs(ye[ww]).max())}
    aid, bias = u["estimator_aid_src_ev_pos"], u["estimator_ev_pos_bias"]
    if ev and aid is not None and bias is not None and rep.get("slam", {}).get("segment_list"):
        ts = aid["timestamp_sample"] * 1e-6
        wa = (ts >= t0) & (ts <= t1)
        bx = np.interp(ts[wa], bias["timestamp"] * 1e-6, col(bias, "bias", 0))
        by = np.interp(ts[wa], bias["timestamp"] * 1e-6, col(bias, "bias", 1))
        # the vision sample each fusion used: EKF2 dates it timestamp_sample - dt/2 (estimator_interface.cpp)
        j = np.clip(np.searchsorted(ev_t, ts[wa]), 1, len(ev_t) - 1)
        j = np.where(np.abs(ev_t[j - 1] - ts[wa]) < np.abs(ev_t[j] - ts[wa]), j - 1, j)
        pv = np.c_[col(vo, "position", 0), col(vo, "position", 1)]
        def heading_of(seg):
            same = rc[j] == seg["reset_counter"]
            used = applied_heading_deg(np.c_[col(aid, "observation", 0)[wa], col(aid, "observation", 1)[wa]][same],
                                       np.c_[bx, by][same], pv[j][same])
            s = (rc == seg["reset_counter"]) & (ev_t >= t0) & (ev_t <= t1)
            keep, tp = interp(ev_t[s], tg[tw], truth[tw])
            Rt, _ = umeyama_se3(np.c_[[col(vo, "position", i) for i in range(3)]].T[s][keep], tp[keep])
            true = float(np.degrees(np.arctan2(Rt[1, 0], Rt[0, 0])))
            return {"segment": seg["reset_counter"], "applied_by_ekf2": used, "true": true,
                    "error": None if used is None else float(yaw_error_deg(used, true))}

        segs = rep["slam"]["segment_list"]
        rep["ev_heading_deg"] = heading_of(max(segs, key=lambda s: s["n"]))
        # step-21: the heading sync splits the flight; the last segment is where it ended up
        last = last_segment(segs)
        rep["ev_heading_deg_last"] = heading_of(last) if last else None
    (run_dir / "ev_report.json").write_text(json.dumps(rep, indent=2) + "\n")
    return rep


def med(xs):
    xs = [x for x in xs if x is not None]
    return {"median": float(np.median(xs)), "min": float(min(xs)), "max": float(max(xs)), "n": len(xs)} if xs else None


def summarize(reps):
    ok = [r for r in reps if "ekf" in r]
    g = lambda f: med([f(r) for r in ok])
    return {
        "runs": len(reps), "reported": len(ok),
        "cs_ev_pos_share": g(lambda r: r["flags_share"]["cs_ev_pos"]),
        "cs_ev_pos_share_after_first_vision": g(lambda r: (r.get("flags_share_after_first_vision") or {}).get("cs_ev_pos")),
        "cs_gnss_pos_share": g(lambda r: r["flags_share"]["cs_gnss_pos"]),
        "ev_pos_innovation_median_m": g(lambda r: r["innovations"]["ev_pos"].get("norm", {}).get("median")),
        "ev_pos_innovation_p95_m": g(lambda r: r["innovations"]["ev_pos"].get("norm", {}).get("p95")),
        "ev_pos_innovation_max_m": g(lambda r: r["innovations"]["ev_pos"].get("norm", {}).get("max")),
        "ev_pos_test_ratio_max": g(lambda r: r["innovations"]["ev_pos"].get("test_ratio_max")),
        "ev_pos_innovation_max_without_resets_m": g(lambda r: (r["innovations"].get("ev_pos_without_reset_samples") or r["innovations"]["ev_pos"]).get("norm", {}).get("max")),
        "ev_pos_test_ratio_max_without_resets": g(lambda r: (r["innovations"].get("ev_pos_without_reset_samples") or r["innovations"]["ev_pos"]).get("test_ratio_max")),
        "ev_pos_rejected_share_without_resets": g(lambda r: (r["innovations"].get("ev_pos_without_reset_samples") or r["innovations"]["ev_pos"]).get("rejected_share")),
        "ev_pos_fused_share": g(lambda r: r["innovations"]["ev_pos"].get("fused_share")),
        "ev_pos_rejected_share": g(lambda r: r["innovations"]["ev_pos"].get("rejected_share")),
        "ev_hgt_innovation_median_m": g(lambda r: r["innovations"]["ev_hgt"].get("norm", {}).get("median")),
        "ev_hgt_fused_share": g(lambda r: r["innovations"]["ev_hgt"].get("fused_share")),
        "vision_latency_ms_median": g(lambda r: r["vision_input"].get("latency_ms", {}).get("median")),
        "vision_latency_ms_p95": g(lambda r: r["vision_input"].get("latency_ms", {}).get("p95")),
        "vision_lost_inside_log": g(lambda r: (r["vision_input"].get("transport") or {}).get("lost_inside")),
        "vision_resets": g(lambda r: len(r["vision_input"].get("resets", []))),
        "gps_h_median_m": g(lambda r: r["gps"]["horizontal"].get("median")),
        "gps_h_p95_m": g(lambda r: r["gps"]["horizontal"].get("p95")),
        "slam_h_median_m": g(lambda r: (r.get("slam") or {}).get("horizontal", {}).get("median")),
        "slam_h_p95_m": g(lambda r: (r.get("slam") or {}).get("horizontal", {}).get("p95")),
        "slam_lag_ms": g(lambda r: None if (r.get("slam") or {}).get("lag_s") is None else 1e3 * r["slam"]["lag_s"]),
        "ekf_h_median_m": g(lambda r: r["ekf"]["horizontal"]["median"]),
        "ekf_h_p95_m": g(lambda r: r["ekf"]["horizontal"]["p95"]),
        "ekf_h_max_m": g(lambda r: r["ekf"]["horizontal"]["max"]),
        "ekf_v_median_m": g(lambda r: r["ekf"]["vertical"]["median"]),
        "ekf_yaw_error_at_liftoff_deg": g(lambda r: r.get("ekf_yaw_error_deg", {}).get("at_liftoff")),
        "ekf_yaw_error_at_end_deg": g(lambda r: r.get("ekf_yaw_error_deg", {}).get("at_end")),
        "ev_heading_error_deg": g(lambda r: (r.get("ev_heading_deg") or {}).get("error")),
        "ev_heading_error_last_deg": g(lambda r: (r.get("ev_heading_deg_last") or {}).get("error")),
        "ekf_jump_across_resets_max_m": g(lambda r: max([j for j in r["ekf"].get("jump_across_resets_m", []) if j is not None], default=None)),
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0] + " Reports cs_ev_pos, the EV innovations, "
                                 "and GPS / SLAM / EKF against the truth.")
    ap.add_argument("batch", type=Path)
    ap.add_argument("--min-samples", type=int, default=20)
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    reps = []
    for rj in sorted(Path(a.batch).glob("run*/run.json"), key=lambda p: int(p.parent.name[3:]) if p.parent.name[3:].isdigit() else 0):
        try:
            reps.append(report_run(rj.parent, a.min_samples))
        except Exception as e:   # noqa: BLE001 - one odd run must not sink the batch (review)
            reps.append({"run": rj.parent.name, "error": f"{type(e).__name__}: {e}"})
    s = summarize(reps)
    if not s["reported"]:
        print(f"error: no run in {a.batch} could be reported", file=sys.stderr)
        return 1
    (a.batch / "ev_report.json").write_text(json.dumps({"summary": s, "runs": reps}, indent=2) + "\n")
    f = lambda x, k=3: "—" if x is None else f"{x['median']:.{k}f} ({x['min']:.{k}f}–{x['max']:.{k}f})"
    lines = [f"# EKF2 with the SLAM as external vision: {a.batch.name}", "",
             f"{s['reported']}/{s['runs']} runs reported; median (min–max) over runs.", "", "| quantity | value |", "|---|---|"]
    for k, v in s.items():
        if isinstance(v, dict):
            lines.append(f"| {k} | {f(v, 1 if 'ms' in k else 3)} |")
    (a.batch / "ev_summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())

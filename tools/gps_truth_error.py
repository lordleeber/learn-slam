#!/usr/bin/env python3
"""gps_truth_error.py — PX4's position estimate against the Gazebo truth.

ROADMAP step-4 acceptance: the horizontal error of vehicle_local_position in
GPS mode against the Gazebo truth (median, max) becomes the baseline.

Frames (PX4 v1.17.0 source):
- Gazebo world: ENU; GZBridge.cpp turns it into NED as (y, x, -z).
- The world origin is at the latitude/longitude/altitude given to Gazebo's
  set_spherical_coordinates (px4-rc.gzsim: PX4_HOME_LAT/LON/ALT).
- vehicle_local_position: NED around the EKF's own origin (ref_lat,
  ref_lon, ref_alt), set from the first GPS fixes, i.e. NOT the world
  origin. PX4 projects with MapProjection (src/lib/geo/geo.cpp): azimuthal
  equidistant on a sphere of radius 6371000 m.
The truth is moved into the EKF frame, interpolated linearly at each
estimate's time; an estimate outside the truth's time span or next to a
truth gap longer than --max-gap is left out and counted.

Input CSVs (header line, comma-separated; both on the same clock, seconds):
  --est    t_s,x,y,z,ref_lat,ref_lon,ref_alt   (vehicle_local_position)
  --truth  t_s,x_enu,y_enu,z_enu               (Gazebo model pose)
Output JSON: horizontal and vertical error stats (n, median, p95, max,
rmse), the window, how many estimates were left out, the EKF origin used.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

EARTH_R = 6371000.0   # CONSTANTS_RADIUS_OF_EARTH (src/lib/geo/geo.h)


def project(ref_lat, ref_lon, lat, lon):
    """PX4 MapProjection::project: (north, east) of lat/lon around ref, m."""
    rl, rn = math.radians(ref_lat), math.radians(ref_lon)
    la, lo = math.radians(lat), math.radians(lon)
    sin_r, cos_r = math.sin(rl), math.cos(rl)
    sin_l, cos_l = math.sin(la), math.cos(la)
    cos_d = math.cos(lo - rn)
    c = math.acos(max(-1.0, min(1.0, sin_r * sin_l + cos_r * cos_l * cos_d)))
    k = c / math.sin(c) if abs(c) > 0 else 1.0
    x = k * (cos_r * sin_l - sin_r * cos_l * cos_d) * EARTH_R
    y = k * cos_l * math.sin(lo - rn) * EARTH_R
    return x, y


def truth_ned_in_ekf_frame(ned, world, ekf_ref):
    """Truth in NED around the world origin (N,3) -> NED in the EKF's frame.
    world, ekf_ref: (lat, lon, alt) of the world origin / the EKF origin.
    (PX4's ULog topic vehicle_local_position_groundtruth is such a NED
    truth: GZBridge's Gazebo pose, with the world origin as ref_lat/lon/alt.)"""
    ned = np.asarray(ned, float).reshape(-1, 3)
    on, oe = project(ekf_ref[0], ekf_ref[1], world[0], world[1])
    # world origin in the EKF frame: (on, oe), and world_alt - ref_alt up
    return ned + np.array([on, oe, -(world[2] - ekf_ref[2])])


def truth_in_ekf_frame(enu, world, ekf_ref):
    """Gazebo ENU positions (N,3) -> NED in the EKF's frame."""
    enu = np.asarray(enu, float).reshape(-1, 3)
    return truth_ned_in_ekf_frame(np.c_[enu[:, 1], enu[:, 0], -enu[:, 2]], world, ekf_ref)


def _interp(t_est, t_truth, v_truth, max_gap_s):
    t_truth = np.asarray(t_truth, float)
    t_est = np.asarray(t_est, float)
    inside = (t_est >= t_truth[0]) & (t_est <= t_truth[-1])
    j = np.clip(np.searchsorted(t_truth, t_est), 1, len(t_truth) - 1)
    gap = t_truth[j] - t_truth[j - 1]
    keep = inside & (gap <= max_gap_s)
    v = np.column_stack([np.interp(t_est, t_truth, col) for col in np.asarray(v_truth, float).T])
    return keep, v


def horizontal_error(t_est, xy_est, t_truth, xy_truth, max_gap_s=0.1):
    keep, xy = _interp(t_est, t_truth, xy_truth, max_gap_s)
    d = np.linalg.norm(np.asarray(xy_est, float) - xy, axis=1)
    return {"t": np.asarray(t_est, float)[keep], "errors": d[keep], "dropped": int((~keep).sum())}


def stats(err):
    err = np.asarray(err, float)
    if len(err) == 0:
        return {"n": 0}
    return {"n": int(len(err)), "median": float(np.median(err)),
            "p95": float(np.percentile(err, 95)), "max": float(err.max()),
            "rmse": float(math.sqrt(np.mean(err ** 2)))}


def load_csv(path, cols):
    a = np.genfromtxt(path, delimiter=",", names=True)
    missing = [c for c in cols if c not in a.dtype.names]
    if missing:
        raise SystemExit(f"{path}: missing columns {missing} (has {list(a.dtype.names)})")
    return a


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--est", required=True, type=Path)
    ap.add_argument("--truth", required=True, type=Path)
    ap.add_argument("--world-origin", required=True, help="lat,lon,alt of the Gazebo world origin")
    ap.add_argument("--from", dest="t_from", type=float, default=-math.inf, help="window start [s]")
    ap.add_argument("--to", dest="t_to", type=float, default=math.inf, help="window end [s]")
    ap.add_argument("--max-gap", type=float, default=0.1, help="largest truth gap to interpolate over [s]")
    ap.add_argument("--out", required=True, type=Path)
    a = ap.parse_args(argv)
    world = tuple(float(v) for v in a.world_origin.split(","))
    if len(world) != 3:
        ap.error("--world-origin needs lat,lon,alt")
    est = load_csv(a.est, ["t_s", "x", "y", "z", "ref_lat", "ref_lon", "ref_alt"])
    tru = load_csv(a.truth, ["t_s", "x_enu", "y_enu", "z_enu"])
    w = (est["t_s"] >= a.t_from) & (est["t_s"] <= a.t_to)
    est = est[w]
    if len(est) == 0:
        raise SystemExit("no estimate inside the window")
    refs = np.unique(np.c_[est["ref_lat"], est["ref_lon"], est["ref_alt"]], axis=0)
    if len(refs) != 1:
        # an EKF origin reset inside the window would mix two frames
        raise SystemExit(f"the EKF origin changes inside the window ({len(refs)} origins)")
    ref = tuple(refs[0])
    ned = truth_in_ekf_frame(np.c_[tru["x_enu"], tru["y_enu"], tru["z_enu"]], world, ref)
    h = horizontal_error(est["t_s"], np.c_[est["x"], est["y"]], tru["t_s"], ned[:, :2], a.max_gap)
    keep, z = _interp(est["t_s"], tru["t_s"], ned[:, 2:3], a.max_gap)
    v = np.abs(est["z"] - z[:, 0])[keep]
    res = {"horizontal": stats(h["errors"]), "vertical": stats(v), "dropped": h["dropped"],
           "window_s": [float(est["t_s"][0]) if a.t_from == -math.inf else a.t_from,
                        float(est["t_s"][-1]) if a.t_to == math.inf else a.t_to],
           "ekf_origin": list(ref), "world_origin": list(world)}
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(res, indent=2) + "\n")
    print(json.dumps(res["horizontal"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())

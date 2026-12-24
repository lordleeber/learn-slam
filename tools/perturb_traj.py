#!/usr/bin/env python3
"""Make a perturbed copy of a trajectory, to characterise tools/eval_traj.py.

Two kinds of perturbation (ROADMAP step-1 acceptance):
  --noise-sigma S --seed N   add N(0, S^2) to x, y and z of every position
                             independently (orientation untouched);
  --rotate-deg D --scale K   apply one similarity transform to the whole
                             trajectory: p' = K * R p, R' = R * R_i, where R
                             rotates D degrees about --rotate-axis (default z)
                             through the origin of the reference frame.
Both can be combined; the similarity is applied first, then the noise.

Output is always TUM, with the input's timestamps copied verbatim.
Exit codes: 0 ok, 2 usage error, 3 input error.
"""
import argparse
import sys

import numpy as np
from scipy.spatial.transform import Rotation

import trajio

AXES = {"x": (1, 0, 0), "y": (0, 1, 0), "z": (0, 0, 1)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ref", required=True, help="input trajectory")
    ap.add_argument("--ref-format", required=True, choices=trajio.FORMATS)
    ap.add_argument("--out", required=True, help="output TUM file")
    ap.add_argument("--noise-sigma", type=float, default=0.0,
                    help="per-axis position noise std dev [m]")
    ap.add_argument("--seed", type=int,
                    help="RNG seed; required with --noise-sigma so runs are reproducible")
    ap.add_argument("--rotate-deg", type=float, default=0.0)
    ap.add_argument("--rotate-axis", choices=sorted(AXES), default="z")
    ap.add_argument("--scale", type=float, default=1.0)
    a = ap.parse_args(argv)
    if a.noise_sigma < 0 or a.scale <= 0:
        ap.error("--noise-sigma must be >= 0 and --scale > 0")
    if a.noise_sigma > 0 and a.seed is None:
        ap.error("--noise-sigma needs --seed (a fixed seed keeps the baseline reproducible)")

    try:
        traj, stamps = trajio.read(a.ref, a.ref_format)
    except trajio.TrajectoryInputError as e:
        print(f"perturb_traj: {e}", file=sys.stderr)
        return 3

    xyz = np.array(traj.positions_xyz)
    rot = Rotation.from_quat(np.array(traj.orientations_quat_wxyz), scalar_first=True)
    if a.rotate_deg or a.scale != 1.0:
        g = Rotation.from_rotvec(np.deg2rad(a.rotate_deg) * np.array(AXES[a.rotate_axis]))
        xyz = a.scale * g.apply(xyz)
        rot = g * rot  # rotate each body orientation by the same world rotation
    if a.noise_sigma > 0:
        rng = np.random.default_rng(a.seed)
        xyz = xyz + rng.normal(0.0, a.noise_sigma, size=xyz.shape)

    trajio.write_tum(a.out, stamps, xyz, rot.as_quat(scalar_first=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())

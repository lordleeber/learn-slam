"""Shared fixtures for the learn-slam test suite.

Run with the repo's venv (created by scripts/setup_third_party.sh):
    .venv/bin/python -m pytest
"""
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parent.parent
TOOLS = REPO / "tools"
SCRIPTS = REPO / "scripts"


def run(cmd, env=None, cwd=None, timeout=600):
    """Run a command, never through a shell, and return CompletedProcess.

    stdout/stderr are captured as text so assertions can quote them.
    """
    full_env = dict(os.environ)
    if env:
        full_env.update(env)
    return subprocess.run(
        [str(c) for c in cmd],
        env=full_env,
        cwd=cwd,
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def run_tool(name, *args, **kw):
    """Run tools/<name> with the same interpreter that runs pytest."""
    return run([sys.executable, TOOLS / name, *args], **kw)


def helix(n=2000, rate_hz=200.0, t0_ns=1403636579763555584):
    """A smooth 3D helix with orientations that follow the path.

    Returns (stamps_ns: int64[n], xyz: float[n,3], quat_wxyz: float[n,4]).
    The start stamp is taken from the shape of EuRoC MH_01 stamps (ns since
    epoch) so float precision issues show up the same way they would there.
    """
    dt_ns = int(round(1e9 / rate_hz))
    stamps = t0_ns + dt_ns * np.arange(n, dtype=np.int64)
    s = np.arange(n) / rate_hz  # seconds since start
    xyz = np.stack([3.0 * np.cos(0.3 * s), 3.0 * np.sin(0.3 * s), 0.2 * s], axis=1)
    yaw = 0.3 * s + math.pi / 2  # tangent direction of the helix in xy
    quat = np.stack(
        [np.cos(yaw / 2), np.zeros(n), np.zeros(n), np.sin(yaw / 2)], axis=1
    )
    return stamps, xyz, quat


def write_euroc_gt(path, stamps, xyz, quat):
    """Write mav0/state_groundtruth_estimate0/data.csv in EuRoC's column order.

    EuRoC columns: timestamp[ns], p_RS_R_{x,y,z}[m], q_RS_{w,x,y,z},
    v_RS_R_{x,y,z}, b_w_RS_S_{x,y,z}, b_a_RS_S_{x,y,z} (17 columns).
    """
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as f:
        f.write(
            "#timestamp, p_RS_R_x [m], p_RS_R_y [m], p_RS_R_z [m], q_RS_w [], "
            "q_RS_x [], q_RS_y [], q_RS_z [], v_RS_R_x [m s^-1], "
            "v_RS_R_y [m s^-1], v_RS_R_z [m s^-1], b_w_RS_S_x [rad s^-1], "
            "b_w_RS_S_y [rad s^-1], b_w_RS_S_z [rad s^-1], b_a_RS_S_x [m s^-2], "
            "b_a_RS_S_y [m s^-2], b_a_RS_S_z [m s^-2]\n"
        )
        for t, p, q in zip(stamps, xyz, quat):
            f.write(
                f"{int(t)},{p[0]:.9f},{p[1]:.9f},{p[2]:.9f},"
                f"{q[0]:.9f},{q[1]:.9f},{q[2]:.9f},{q[3]:.9f},"
                "0,0,0,0,0,0,0,0,0\n"
            )
    return path


def write_tum(path, stamps_ns, xyz, quat_wxyz):
    """Write a TUM file: 'timestamp[s] tx ty tz qx qy qz qw' (note qw last)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as f:
        for t, p, q in zip(stamps_ns, xyz, quat_wxyz):
            sec, nsec = divmod(int(t), 1_000_000_000)
            f.write(
                f"{sec}.{nsec:09d} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                f"{q[1]:.9f} {q[2]:.9f} {q[3]:.9f} {q[0]:.9f}\n"
            )
    return path


@pytest.fixture
def gt_csv(tmp_path):
    stamps, xyz, quat = helix()
    return write_euroc_gt(tmp_path / "gt" / "data.csv", stamps, xyz, quat)

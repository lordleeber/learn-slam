#!/usr/bin/env python3
"""Copy an OpenVINS config directory with a deliberate camera-IMU calibration
error (ROADMAP step-15: "time offset +20 ms, extrinsic rotation +2 deg").

--dt-s DT: every camera's timeshift_cam_imu (OpenVINS: t_imu = t_cam + dt) is
  made DT larger than the config has it (0 when it has none). Without --dt-s
  the offset is left exactly as it is.
--rot-deg A --rot-axis x|y|z: the camera rig turns by A degrees about that
  axis of the IMU frame, through cam0's centre: R_CtoI' = D R_CtoI and
  p_CinI' = p_cam0 + D (p_CinI - p_cam0), D = R(axis, A). cam0 keeps its
  position and the stereo pair keeps its own relative pose: the error is the
  rig's orientation relative to the IMU.
--online-calib off: estimator_config.yaml gets calib_cam_extrinsics: false and
  calib_cam_timeoffset: false (OpenVINS then keeps the given extrinsics and
  time offset fixed); intrinsics calibration is left as it is.
The other files are copied byte for byte. perturbation.json records what was
done. The imu-camera file is the one estimator_config.yaml names in
relative_config_imucam (default kalibr_imucam_chain.yaml).

Usage: perturb_openvins_config.py --src DIR --out DIR [--dt-s DT] [--rot-deg A] [--rot-axis x|y|z]
                                  [--online-calib on|off]
Exit: 0 written, 1 bad input (missing src, existing out, no T_imu_cam), 2 usage.
"""
import argparse
import json
import math
import re
import shutil
import sys
from pathlib import Path

import numpy as np


class Fail(Exception):
    pass


def finite(s):
    v = float(s)
    if not math.isfinite(v):
        raise argparse.ArgumentTypeError(f"not a finite number: {s}")
    return v


def axis_rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    return {"x": np.array([[1, 0, 0], [0, c, -s], [0, s, c]]),
            "y": np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]]),
            "z": np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])}[axis]


ROW = re.compile(r"^(\s*-\s*)\[([^\]]*)\](.*)$")


def edit(text, dt, D):
    lines = text.splitlines(keepends=True)
    out, i, cams = [], 0, 0
    p0 = None  # cam0's position: the rig turns about it
    while i < len(lines):
        l = lines[i]
        m = re.match(r"^(cam\d+):\s*$", l)
        if not m:
            out.append(l)
            i += 1
            continue
        cams += 1
        out.append(l)
        i += 1
        body = []
        while i < len(lines) and (lines[i].startswith((" ", "\t")) or not lines[i].strip()):
            body.append(lines[i])
            i += 1
        indent = next((re.match(r"^(\s+)", b).group(1) for b in body if b.strip()), "  ")
        ts = [n for n, b in enumerate(body) if re.match(r"^\s+timeshift_cam_imu\s*:", b)]
        if len(ts) > 1:
            raise Fail(f"{m.group(1)} has more than one timeshift_cam_imu")
        k = next((n for n, b in enumerate(body) if re.match(r"^\s+T_imu_cam\s*:", b)), None)
        if k is None:
            raise Fail(f"{m.group(1)} has no T_imu_cam")
        rows = body[k + 1:k + 5]
        ms = [ROW.match(r) for r in rows]
        if len(ms) != 4 or not all(ms):
            raise Fail(f"{m.group(1)}: T_imu_cam is not 4 rows of [a, b, c, d]")
        T = np.array([[float(x) for x in mm.group(2).split(",")] for mm in ms])
        if T.shape != (4, 4):
            raise Fail(f"{m.group(1)}: T_imu_cam is not 4x4")
        if p0 is None:
            if m.group(1) != "cam0":
                raise Fail(f"the first camera block is {m.group(1)}, not cam0")
            p0 = T[:3, 3].copy()
        if D is not None:
            T[:3, :3] = D @ T[:3, :3]
            T[:3, 3] = p0 + D @ (T[:3, 3] - p0)
            for n in range(3):
                mm = ms[n]
                body[k + 1 + n] = f"{mm.group(1)}[{', '.join(repr(float(x)) for x in T[n])}]{mm.group(3)}\n"
        if dt is not None:  # the error adds to the offset the config has (0 if none)
            if ts:
                old = body[ts[0]].split(":", 1)[1].split("#")[0].strip()
                try:
                    v = float(old) + dt
                except ValueError:
                    raise Fail(f"{m.group(1)}: timeshift_cam_imu '{old}' is not a number")
                body[ts[0]] = re.sub(r"(:\s*)[^#\n]*", lambda mm: f"{mm.group(1)}{v!r}" + (" " if "#" in body[ts[0]] else ""),
                                     body[ts[0]], count=1)
            else:
                # trailing blank lines of the block stay after the new key
                end = len(body)
                while end > 0 and not body[end - 1].strip():
                    end -= 1
                body.insert(end, f"{indent}timeshift_cam_imu: {dt!r}\n")
        out.extend(body)
    if cams == 0:
        raise Fail("no cam<N>: block")
    return "".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--src", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--dt-s", type=finite, default=None)
    ap.add_argument("--rot-deg", type=finite, default=None)
    ap.add_argument("--rot-axis", choices=["x", "y", "z"], default="x")
    ap.add_argument("--online-calib", choices=["on", "off"], default="on")
    a = ap.parse_args(argv)
    try:
        if not (a.src / "estimator_config.yaml").is_file():
            raise Fail(f"{a.src}: no estimator_config.yaml")
        if a.out.exists():
            raise Fail(f"{a.out} exists; give a new directory")
        cfg = (a.src / "estimator_config.yaml").read_text()
        m = re.search(r'^relative_config_imucam:\s*"?([^"\s#]+)"?', cfg, re.M)
        name = m.group(1) if m else "kalibr_imucam_chain.yaml"
        if not (a.src / name).is_file():
            raise Fail(f"{a.src}: no {name}")
        D = axis_rot(a.rot_axis, a.rot_deg) if a.rot_deg else None
        src_imucam = (a.src / name).read_text()
        new = edit(src_imucam, a.dt_s, D) if (D is not None or a.dt_s is not None) else src_imucam
        new_cfg = cfg
        if a.online_calib == "off":
            for key in ("calib_cam_extrinsics", "calib_cam_timeoffset"):
                new_cfg, n = re.subn(rf"^({key}:\s*)true\b", r"\1false", new_cfg, flags=re.M)
                if n != 1 and not re.search(rf"^{key}:\s*false\b", new_cfg, re.M):
                    raise Fail(f"{a.src}/estimator_config.yaml has no '{key}: true' line to switch off")
        tmp = a.out.with_name(a.out.name + ".partial")
        if tmp.exists():
            shutil.rmtree(tmp)
        shutil.copytree(a.src, tmp)
        (tmp / name).write_text(new)
        (tmp / "estimator_config.yaml").write_text(new_cfg)
        (tmp / "perturbation.json").write_text(json.dumps(
            {"tool": "perturb_openvins_config", "src": str(a.src), "imucam_file": name, "dt_s": a.dt_s or 0,
             "rot_deg": a.rot_deg or 0, "rot_axis": a.rot_axis,
             "online_calib": a.online_calib}, indent=1) + "\n")
        tmp.rename(a.out)
    except Fail as e:
        print(f"perturb_openvins_config: {e}", file=sys.stderr)
        return 1
    print(f"wrote {a.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

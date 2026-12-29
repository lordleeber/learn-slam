"""Spec for step-15 (OpenVINS on EuRoC, no ROS) from the outside:
vio/'s build and GoogleTest suite, openvins_euroc's command line and a short
real run on V1_01 when it is downloaded, tools/perturb_openvins_config.py
(the +20 ms and +2 deg calibration errors), and scripts/run_openvins_euroc.sh
with a fake runner (tools/summarize_vio.py through it).
"""
import json
import math
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from conftest import REPO, SCRIPTS, TOOLS, helix, run, write_euroc_gt

BUILD = REPO / "build" / "vio"
OV = REPO / "third_party" / "opt" / "openvins"
OV_CONFIG = REPO / "third_party" / "src" / "openvins" / "config" / "euroc_mav"
V101 = REPO / "datasets" / "euroc" / "V1_01_easy"
SCRIPT = SCRIPTS / "run_openvins_euroc.sh"
PERTURB = TOOLS / "perturb_openvins_config.py"
need_build = pytest.mark.skipif(not (OV / "lib" / "libov_msckf_lib.so").is_file(),
                                reason="OpenVINS not built (scripts/setup_third_party.sh openvins)")
need_data = pytest.mark.skipif(not (V101 / "mav0").is_dir(), reason="V1_01_easy not downloaded (scripts/fetch_euroc.sh)")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_vio.sh"], timeout=1800)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


@need_build
def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "g.xml"
    p = run([built / "vio_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    assert p.returncode == 0, p.stdout[-3000:]
    assert len(list(ET.parse(xml).getroot().iter("testcase"))) == 4


@need_build
@pytest.mark.parametrize("args", [[], ["--config", "c"], ["--config", "c", "--seq", "s", "--out-dir", "o", "--max-seconds", "0"],
                                  ["--config", "c", "--seq", "s", "--out-dir", "o", "--verbosity", "LOUD"],
                                  ["--config", "c", "--seq", "s", "--out-dir", "o", "--bogus", "1"]])
def test_runner_usage_errors_exit_2(built, args):
    p = run([built / "openvins_euroc", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
def test_runner_missing_inputs_exit_1(built, tmp_path):
    cfg = OV_CONFIG / "estimator_config.yaml"
    p = run([built / "openvins_euroc", "--config", tmp_path / "none.yaml", "--seq", V101, "--out-dir", tmp_path / "o"])
    assert p.returncode == 1, p.stderr
    p = run([built / "openvins_euroc", "--config", cfg, "--seq", tmp_path / "noseq", "--out-dir", tmp_path / "o"])
    assert p.returncode == 1, p.stderr


@need_build
@need_data
def test_a_bad_true_config_fails_before_the_run(built, tmp_path):
    # review: --true-config was parsed only after the whole sequence had run
    bad = tmp_path / "bad"
    shutil.copytree(OV_CONFIG, bad)
    (bad / "kalibr_imucam_chain.yaml").write_text("%YAML:1.0\ncam0:\n  camera_model: pinhole\n")
    out = tmp_path / "o"
    p = run([built / "openvins_euroc", "--config", OV_CONFIG / "estimator_config.yaml", "--true-config",
             bad / "estimator_config.yaml", "--seq", V101, "--out-dir", out, "--max-seconds", "20"], timeout=600)
    assert p.returncode == 1, p.stderr[-2000:]
    assert not (out / "traj.tum").exists()


@need_build
@need_data
def test_a_short_run_on_v1_01_tracks_and_stamps_every_pose(built, tmp_path):
    out = tmp_path / "o"
    p = run([built / "openvins_euroc", "--config", OV_CONFIG / "estimator_config.yaml", "--true-config",
             OV_CONFIG / "estimator_config.yaml", "--seq", V101, "--out-dir", out, "--max-seconds", "25"], timeout=600)
    assert p.returncode == 0, p.stderr[-2000:]
    r = json.loads((out / "openvins.json").read_text())
    assert r["initialized"] and r["poses"] > 300 and r["fed"] >= r["poses"]
    assert r["vs_true"]["dt_config_err_s"] == 0 and r["vs_true"]["cam0_rot_config_err_deg"] < 1e-6
    est = np.loadtxt(out / "traj.tum")
    # every pose carries its own frame's time (a writer at default precision
    # rounded 1.4e9-second stamps to 10 s steps: found by hand, see baseline)
    frames = np.loadtxt(V101 / "mav0" / "cam0" / "data.csv", delimiter=",", comments="#", usecols=0) * 1e-9
    d = np.abs(est[:, 0][:, None] - frames[None, :]).min(axis=1)
    assert d.max() < 1e-3, d.max()
    assert np.all(np.diff(est[:, 0]) > 0)
    p = run([sys.executable, TOOLS / "eval_traj.py", "--est", out / "traj.tum", "--est-format", "tum", "--ref",
             V101 / "mav0" / "state_groundtruth_estimate0" / "data.csv", "--ref-format", "euroc", "--align", "se3",
             "--out-dir", tmp_path / "e"])
    assert p.returncode == 0, p.stderr
    assert json.loads((tmp_path / "e" / "metrics.json").read_text())["ate"]["rmse"] < 0.2


# ---- perturb_openvins_config.py ---------------------------------------------
IMUCAM = """%YAML:1.0

cam0:
  T_imu_cam: #rotation from camera to IMU R_CtoI, position of camera in IMU p_CinI
    - [0.0148655429818, -0.999880929698, 0.00414029679422, -0.0216401454975]
    - [0.999557249008, 0.0149672133247, 0.025715529948, -0.064676986768]
    - [-0.0257744366974, 0.00375618835797, 0.999660727178, 0.00981073058949]
    - [0.0, 0.0, 0.0, 1.0]
  cam_overlaps: [1]
  camera_model: pinhole
cam1:
  T_imu_cam: #rotation from camera to IMU R_CtoI, position of camera in IMU p_CinI
    - [0.0125552670891, -0.999755099723, 0.0182237714554, -0.0198435579556]
    - [0.999598781151, 0.0130119051815, 0.0251588363115, 0.0453689425024]
    - [-0.0253898008918, 0.0179005838253, 0.999517347078, 0.00786212447038]
    - [0.0, 0.0, 0.0, 1.0]
  cam_overlaps: [0]
  camera_model: pinhole
"""


def read_T(text, cam):
    block = text.split(cam + ":")[1]
    rows = [l.strip().lstrip("- ").strip("[]") for l in block.splitlines() if l.strip().startswith("- [")][:4]
    return np.array([[float(x) for x in r.split(",")] for r in rows])


def read_dt(text, cam):
    block = text.split(cam + ":")[1].split("\ncam")[0]
    lines = [l for l in block.splitlines() if "timeshift_cam_imu" in l]
    return float(lines[0].split(":")[1]) if lines else None


@pytest.fixture
def cfg(tmp_path):
    d = tmp_path / "cfg"
    d.mkdir()
    (d / "estimator_config.yaml").write_text('%YAML:1.0\nmax_cameras: 2\nrelative_config_imu: "kalibr_imu_chain.yaml"\n'
                                             'relative_config_imucam: "kalibr_imucam_chain.yaml"\n')
    (d / "kalibr_imu_chain.yaml").write_text("%YAML:1.0\nimu0:\n  rostopic: /imu0\n")
    (d / "kalibr_imucam_chain.yaml").write_text(IMUCAM)
    return d


def perturb(*args):
    return run([sys.executable, PERTURB, *map(str, args)])


def angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def test_rotation_turns_both_cameras_by_the_same_angle_about_the_imu_axis(cfg, tmp_path):
    out = tmp_path / "out"
    p = perturb("--src", cfg, "--out", out, "--rot-deg", 2, "--rot-axis", "x")
    assert p.returncode == 0, p.stderr
    new = (out / "kalibr_imucam_chain.yaml").read_text()
    for cam in ("cam0", "cam1"):
        T0, T1 = read_T(IMUCAM, cam), read_T(new, cam)
        D = T1[:3, :3] @ T0[:3, :3].T  # R_CtoI' = D R_CtoI
        assert abs(angle_deg(D) - 2.0) < 1e-9
        axis = np.array([D[2, 1] - D[1, 2], D[0, 2] - D[2, 0], D[1, 0] - D[0, 1]])
        assert np.allclose(axis / np.linalg.norm(axis), [1, 0, 0], atol=1e-9)
        assert np.allclose(T1[3], [0, 0, 0, 1])
        assert np.allclose(T1[:3, :3] @ T1[:3, :3].T, np.eye(3), atol=1e-12)
    # the rig turns about cam0's centre: cam0 stays where it is, and the
    # stereo pair moves as one, so cam1 seen from cam0 is unchanged
    assert np.allclose(read_T(new, "cam0")[:3, 3], read_T(IMUCAM, "cam0")[:3, 3], atol=1e-12)
    rel = lambda t: np.linalg.inv(read_T(t, "cam0")) @ read_T(t, "cam1")
    assert np.allclose(rel(new), rel(IMUCAM), atol=1e-9)
    assert (out / "estimator_config.yaml").read_bytes() == (cfg / "estimator_config.yaml").read_bytes()
    assert (out / "kalibr_imu_chain.yaml").read_bytes() == (cfg / "kalibr_imu_chain.yaml").read_bytes()
    j = json.loads((out / "perturbation.json").read_text())
    assert j["rot_deg"] == 2 and j["rot_axis"] == "x" and j["dt_s"] == 0


def test_time_offset_is_written_for_every_camera(cfg, tmp_path):
    out = tmp_path / "out"
    assert perturb("--src", cfg, "--out", out, "--dt-s", 0.02).returncode == 0
    new = (out / "kalibr_imucam_chain.yaml").read_text()
    assert read_dt(new, "cam0") == 0.02 and read_dt(new, "cam1") == 0.02
    for cam in ("cam0", "cam1"):
        assert np.array_equal(read_T(new, cam), read_T(IMUCAM, cam))
    # an existing timeshift gets the error added, not a second line
    out2 = tmp_path / "out2"
    assert perturb("--src", out, "--out", out2, "--dt-s", -0.01).returncode == 0
    t = (out2 / "kalibr_imucam_chain.yaml").read_text()
    assert t.count("timeshift_cam_imu") == 2 and abs(read_dt(t, "cam0") - 0.01) < 1e-12


def test_the_real_euroc_config_can_be_perturbed(tmp_path):
    if not OV_CONFIG.is_dir():
        pytest.skip("OpenVINS source not fetched")
    out = tmp_path / "out"
    assert perturb("--src", OV_CONFIG, "--out", out, "--dt-s", 0.02, "--rot-deg", 2).returncode == 0
    t = (out / "kalibr_imucam_chain.yaml").read_text()
    assert read_dt(t, "cam0") == 0.02
    D = read_T(t, "cam0")[:3, :3] @ read_T((OV_CONFIG / "kalibr_imucam_chain.yaml").read_text(), "cam0")[:3, :3].T
    assert abs(angle_deg(D) - 2.0) < 1e-6


def test_a_rotation_keeps_the_time_offset_and_a_dt_adds_to_it(cfg, tmp_path):
    # review: edit() dropped every timeshift_cam_imu even when no dt was asked
    # for, and --dt-s replaced the offset instead of adding to it
    t = IMUCAM.replace("  cam_overlaps: [1]\n", "  cam_overlaps: [1]\n  timeshift_cam_imu: 0.005\n").replace(
        "  cam_overlaps: [0]\n", "  cam_overlaps: [0]\n  timeshift_cam_imu: 0.005\n")
    (cfg / "kalibr_imucam_chain.yaml").write_text(t)
    (cfg / "estimator_config.yaml").write_text((cfg / "estimator_config.yaml").read_text()
                                              + "calib_cam_extrinsics: true\ncalib_cam_timeoffset: true\n")
    assert perturb("--src", cfg, "--out", tmp_path / "r", "--rot-deg", 2).returncode == 0
    r = (tmp_path / "r" / "kalibr_imucam_chain.yaml").read_text()
    assert read_dt(r, "cam0") == 0.005 and read_dt(r, "cam1") == 0.005
    assert perturb("--src", cfg, "--out", tmp_path / "o", "--online-calib", "off").returncode == 0
    assert (tmp_path / "o" / "kalibr_imucam_chain.yaml").read_text() == t
    assert perturb("--src", cfg, "--out", tmp_path / "d", "--dt-s", 0.02).returncode == 0
    d = (tmp_path / "d" / "kalibr_imucam_chain.yaml").read_text()
    assert abs(read_dt(d, "cam0") - 0.025) < 1e-12 and abs(read_dt(d, "cam1") - 0.025) < 1e-12
    # without a timeshift line a rotation writes none
    (cfg / "kalibr_imucam_chain.yaml").write_text(IMUCAM)
    assert perturb("--src", cfg, "--out", tmp_path / "r2", "--rot-deg", 2).returncode == 0
    assert "timeshift_cam_imu" not in (tmp_path / "r2" / "kalibr_imucam_chain.yaml").read_text()


def test_online_calibration_can_be_switched_off(cfg, tmp_path):
    (cfg / "estimator_config.yaml").write_text((cfg / "estimator_config.yaml").read_text()
                                              + "calib_cam_extrinsics: true # comment kept\ncalib_cam_intrinsics: true\n"
                                              + "calib_cam_timeoffset: true\n")
    out = tmp_path / "out"
    assert perturb("--src", cfg, "--out", out, "--online-calib", "off").returncode == 0
    t = (out / "estimator_config.yaml").read_text()
    assert "calib_cam_extrinsics: false # comment kept" in t and "calib_cam_timeoffset: false" in t
    assert "calib_cam_intrinsics: true" in t  # intrinsics stay as they were
    assert (out / "kalibr_imucam_chain.yaml").read_text() == IMUCAM  # nothing else asked
    assert json.loads((out / "perturbation.json").read_text())["online_calib"] == "off"
    # a config that does not say it cannot be switched off
    cfg2 = tmp_path / "cfg2"
    shutil.copytree(cfg, cfg2)
    (cfg2 / "estimator_config.yaml").write_text('%YAML:1.0\nrelative_config_imucam: "kalibr_imucam_chain.yaml"\n')
    assert perturb("--src", cfg2, "--out", tmp_path / "o2", "--online-calib", "off").returncode == 1


@pytest.mark.parametrize("args,code", [((), 2), (("--rot-axis", "w"), 2), (("--rot-deg", "x"), 2), (("--dt-s", "nan"), 2), (("--online-calib", "maybe"), 2)])
def test_perturb_usage_errors(cfg, tmp_path, args, code):
    base = () if not args else ("--src", cfg, "--out", tmp_path / "o")
    assert perturb(*base, *args).returncode == code


def test_perturb_refuses_an_existing_out_and_a_missing_src(cfg, tmp_path):
    (tmp_path / "o").mkdir()
    assert perturb("--src", cfg, "--out", tmp_path / "o", "--dt-s", 0.02).returncode == 1
    assert perturb("--src", tmp_path / "none", "--out", tmp_path / "o2", "--dt-s", 0.02).returncode == 1
    (cfg / "kalibr_imucam_chain.yaml").write_text("%YAML:1.0\ncam0:\n  camera_model: pinhole\n")
    assert perturb("--src", cfg, "--out", tmp_path / "o3", "--rot-deg", 2).returncode == 1  # no T_imu_cam


# ---- run_openvins_euroc.sh with a fake runner ------------------------------------
FAKE_RUNNER = r"""#!/usr/bin/env python3
# fake openvins_euroc: the ground truth as the estimate (every pose 2 cm off in
# x, alternately + and -, on the config of a perturbed batch: no alignment
# removes that), with the openvins.json fields the real one writes
import json, os, sys, pathlib
a = dict(zip(sys.argv[1::2], sys.argv[2::2]))
out = pathlib.Path(a["--out-dir"]); out.mkdir(parents=True, exist_ok=True)
mode = os.environ.get("FAKE_MODE", "")
runs = pathlib.Path(os.environ["FAKE_COUNT"]); n = int(runs.read_text()) + 1 if runs.exists() else 1; runs.write_text(str(n))
if mode == "crash1" and n == 1:
    sys.exit(139)
if mode == "kill9":
    os.kill(os.getpid(), 9)
if mode == "noinit":
    print("never initialised", file=sys.stderr); sys.exit(3)
perturbed = "perturbed" in a["--config"]
gt = pathlib.Path(a["--seq"]) / "mav0" / "state_groundtruth_estimate0" / "data.csv"
lines = []
for k, l in enumerate(gt.read_text().splitlines()):
    if l.startswith("#"): continue
    f = l.split(",")
    t = int(f[0]) * 1e-9
    x = float(f[1]) + ((0.02 if k % 2 else -0.02) if perturbed else 0.0)
    lines.append(f"{t:.9f} {x} {f[2]} {f[3]} {f[5]} {f[6]} {f[7]} {f[4]}")
(out / "traj.tum").write_text("\n".join(lines) + "\n")
r = {"tool": "openvins_euroc", "config": a["--config"], "frames": len(lines), "fed": len(lines), "poses": len(lines),
     "initialized": True, "init_after_s": 1.5, "ms_per_frame": {"median": 10.0, "mean": 12.0, "max": 30.0},
     "ms_per_frame_initialized": {"median": 11.0, "mean": 13.0, "max": 30.0},
     "calib": {"dt_config_s": 0.02 if perturbed else 0.0, "dt_end_s": 0.001},
     "vs_true": {"dt_config_err_s": 0.02 if perturbed else 0.0, "dt_end_err_s": 0.001,
                 "cam0_rot_config_err_deg": 2.0 if perturbed else 0.0, "cam0_rot_end_err_deg": 0.1,
                 "cam1_rot_config_err_deg": 2.0 if perturbed else 0.0, "cam1_rot_end_err_deg": 0.1},
     "total_s": 3.0}
(out / "openvins.json").write_text(json.dumps(r)); print("OpenVINS-like chatter on stdout")
"""


@pytest.fixture
def bench(tmp_path):
    euroc = tmp_path / "euroc"
    for seq, t0 in (("V1_01_easy", 1403715273262142976), ("V2_03_difficult", 1413394881555760384)):
        mav0 = euroc / seq / "mav0"
        stamps, xyz, quat = helix(n=400, rate_hz=20.0, t0_ns=t0)
        write_euroc_gt(mav0 / "state_groundtruth_estimate0" / "data.csv", stamps, xyz, quat)
        for c in ("cam0", "cam1"):
            (mav0 / c).mkdir(parents=True)
            (mav0 / c / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(f"{int(t)},{int(t)}.png\n" for t in stamps))
        (mav0 / "imu0").mkdir()
        (mav0 / "imu0" / "data.csv").write_text("#timestamp\n" + "".join(f"{int(t)},0,0,0,0,0,9.81\n" for t in stamps))
    build = tmp_path / "build"
    build.mkdir()
    (build / "openvins_euroc").write_text(FAKE_RUNNER)
    (build / "openvins_euroc").chmod(0o755)
    cfg = tmp_path / "cfg"
    cfg.mkdir()
    (cfg / "estimator_config.yaml").write_text('%YAML:1.0\nrelative_config_imucam: "kalibr_imucam_chain.yaml"\n'
                                             'calib_cam_extrinsics: true\ncalib_cam_timeoffset: true\n')
    (cfg / "kalibr_imucam_chain.yaml").write_text(IMUCAM)
    (cfg / "kalibr_imu_chain.yaml").write_text("%YAML:1.0\n")
    env = {"VIO_BUILD": str(build), "EUROC_DIR": str(euroc), "OPENVINS_CONFIG": str(cfg),
           "LEARN_SLAM_EVAL_PYTHON": sys.executable, "FAKE_COUNT": str(tmp_path / "count")}
    return {"env": env, "out": tmp_path / "out", "tmp": tmp_path}


def go(bench, *args, mode=None, out=None):
    env = dict(bench["env"])
    if mode:
        env["FAKE_MODE"] = mode
    return run(["bash", SCRIPT, "--out", out or bench["out"], *args], env=env, timeout=600)


def test_batch_runs_evaluates_with_se3_and_summarises(bench):
    p = go(bench, "--runs", "2", "--seqs", "V1_01_easy V2_03_difficult")
    assert p.returncode == 0, p.stdout + p.stderr
    s = json.loads((bench["out"] / "summary.json").read_text())
    assert s["meta"]["align"] == "se3" and s["meta"]["dt_s"] == 0 and s["meta"]["rot_deg"] == 0
    combos = {c["seq"]: c for c in s["combos"]}
    assert set(combos) == {"V1_01_easy", "V2_03_difficult"}
    c = combos["V1_01_easy"]
    assert c["runs"] == 2 and c["ok"] == 2 and c["ate_m"]["max"] < 1e-6
    assert c["ms_per_frame_median"]["median"] == 10.0 and c["ms_per_frame_mean"]["median"] == 12.0
    assert c["init_after_s"]["median"] == 1.5
    # review: the time of frames after initialisation is reported too
    assert c["ms_per_frame_initialized_median"]["median"] == 11.0 and c["ms_per_frame_initialized_mean"]["median"] == 13.0
    r = json.loads((bench["out"] / "V1_01_easy" / "run2" / "run.json").read_text())
    assert r["status"] == "ok" and r["ate_m"] < 1e-6 and r["align"] == "se3"
    md = (bench["out"] / "summary.md").read_text()
    assert "| V1_01_easy | 2/2 |" in md and "SE(3)" in md


def test_a_perturbed_batch_uses_its_own_config_and_reports_the_calibration(bench):
    p = go(bench, "--runs", "1", "--seqs", "V1_01_easy", "--dt-s", "0.02", "--rot-deg", "2")
    assert p.returncode == 0, p.stdout + p.stderr
    cfg = bench["out"] / "config_perturbed"
    assert (cfg / "perturbation.json").is_file()
    t = (cfg / "kalibr_imucam_chain.yaml").read_text()
    assert t.count("timeshift_cam_imu: 0.02") == 2
    [c] = json.loads((bench["out"] / "summary.json").read_text())["combos"]
    assert abs(c["ate_m"]["median"] - 0.02) < 1e-4  # the fake moves a perturbed run's poses 2 cm
    assert c["dt_end_err_s"]["median"] == 0.001 and c["rot_end_err_deg"]["max"] == 0.1
    meta = json.loads((bench["out"] / "meta.json").read_text())
    assert meta["dt_s"] == 0.02 and meta["rot_deg"] == 2 and meta["rot_axis"] == "x"


def test_a_batch_without_online_calibration(bench):
    p = go(bench, "--runs", "1", "--seqs", "V1_01_easy", "--online-calib", "off")
    assert p.returncode == 0, p.stdout + p.stderr
    assert (bench["out"] / "config_perturbed" / "perturbation.json").is_file()
    meta = json.loads((bench["out"] / "meta.json").read_text())
    assert meta["online_calib"] == "off" and meta["dt_s"] == 0
    assert "online calibration off" in (bench["out"] / "summary.md").read_text()


def test_a_crash_and_a_run_that_never_initialises_are_counted_not_fatal(bench):
    p = go(bench, "--runs", "2", "--seqs", "V1_01_easy", mode="crash1")
    assert p.returncode == 0, p.stdout + p.stderr
    [c] = json.loads((bench["out"] / "summary.json").read_text())["combos"]
    assert c["ok"] == 1 and c["statuses"] == {"crash": 1, "ok": 1}
    p = go(bench, "--runs", "1", "--seqs", "V1_01_easy", mode="noinit", out=bench["tmp"] / "out2")
    assert p.returncode == 0, p.stdout + p.stderr
    [c] = json.loads((bench["tmp"] / "out2" / "summary.json").read_text())["combos"]
    assert c["ok"] == 0 and c["statuses"] == {"no_init": 1} and c["ate_m"]["median"] is None


def test_a_killed_run_is_a_crash_not_a_timeout(bench):
    # review: exit 137 (SIGKILL: the OOM killer, kill -9) was counted as timeout
    p = go(bench, "--runs", "1", "--seqs", "V1_01_easy", mode="kill9")
    assert p.returncode == 0, p.stdout + p.stderr
    [c] = json.loads((bench["out"] / "summary.json").read_text())["combos"]
    assert c["statuses"] == {"crash": 1}


def test_a_rotation_batch_leaves_the_time_offset_alone(bench):
    # review: the batch always passed --dt-s, so --rot-deg alone also wrote dt
    assert go(bench, "--runs", "1", "--seqs", "V1_01_easy", "--rot-deg", "2").returncode == 0
    assert "timeshift_cam_imu" not in (bench["out"] / "config_perturbed" / "kalibr_imucam_chain.yaml").read_text()


def test_paths_that_need_json_escaping(bench):
    # review: meta.json was written with echo, so a quote in a path broke it
    odd = bench["tmp"] / 'cfg "v2"'
    shutil.copytree(bench["env"]["OPENVINS_CONFIG"], odd)
    env = dict(bench["env"], OPENVINS_CONFIG=str(odd))
    p = run(["bash", SCRIPT, "--out", bench["tmp"] / 'out\\x', "--runs", "1", "--seqs", "V1_01_easy"], env=env)
    assert p.returncode == 0, p.stdout + p.stderr
    meta = json.loads((bench["tmp"] / 'out\\x' / "meta.json").read_text())
    assert meta["true_config"] == str(odd / "estimator_config.yaml")


def test_refuses_an_earlier_batch_and_missing_inputs(bench):
    assert go(bench, "--runs", "1", "--seqs", "V1_01_easy").returncode == 0
    p = go(bench, "--runs", "1", "--seqs", "V1_01_easy")
    assert p.returncode == 1 and "already" in p.stderr, p.stderr
    p = go(bench, "--runs", "1", "--seqs", "V9_99_none", out=bench["tmp"] / "o3")
    assert p.returncode == 1, p.stderr
    env = dict(bench["env"], VIO_BUILD=str(bench["tmp"] / "nobuild"))
    p = run(["bash", SCRIPT, "--out", bench["tmp"] / "o4", "--runs", "1", "--seqs", "V1_01_easy"], env=env)
    assert p.returncode == 1 and "openvins_euroc" in p.stderr, p.stderr


@pytest.mark.parametrize("args", [["--runs", "0"], ["--runs", "x"], ["--rot-axis", "w"], ["--dt-s", "abc"], ["--bogus"],
                                  ["--online-calib", "maybe"]])
def test_batch_usage_errors_exit_2(bench, args):
    assert go(bench, *args).returncode == 2

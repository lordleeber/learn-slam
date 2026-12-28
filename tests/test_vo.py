"""Spec for vo/ (ROADMAP step-11: stereo visual odometry).

The C++ suite (vo/tests/, GoogleTest) holds the unit specification on
rendered synthetic scenes; this file builds it with scripts/build_vo.sh,
runs it, checks vo_run's interface, the batch harness
scripts/run_vo_euroc.sh (with a fake vo_run, as test_run_orbslam3_euroc.py
does for ORB-SLAM3) and the acceptance on EuRoC MH_01: both front ends run
the whole sequence without a lost frame, and the SE(3) ATE is recorded.
The data tests need datasets/euroc/MH_01_easy (scripts/fetch_euroc.sh).
"""
import json
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from conftest import REPO, SCRIPTS, TOOLS, helix, run, write_euroc_gt
from test_euroc_cam_gt import EUROC_T_C1_C2, T_of, write_sensor_yaml

BUILD = REPO / "build" / "vo"
SCRIPT = SCRIPTS / "run_vo_euroc.sh"
MH01 = REPO / "datasets" / "euroc" / "MH_01_easy"
have = Path("/usr/include/opencv4/opencv2/video/tracking.hpp").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
need_build = pytest.mark.skipif(not have, reason="needs libopencv-dev, libgtest-dev, libeigen3-dev, cmake, ninja-build")
need_mh01 = pytest.mark.skipif(not (MH01 / "mav0" / "cam1" / "data.csv").exists(),
                               reason="needs scripts/fetch_euroc.sh MH_01_easy")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_vo.sh"], timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


@need_build
def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "vo.xml"
    p = run([built / "vo_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    assert xml.exists(), f"exit {p.returncode}\n{p.stdout[-3000:]}\n{p.stderr[-3000:]}"
    cases = list(ET.parse(xml).getroot().iter("testcase"))
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"
    assert len(cases) == 26  # the exact count: a test that disappears is noticed


@need_build
@pytest.mark.parametrize("args", [[], ["--seq", "x", "--out", "y"], ["--seq", "x", "--frontend", "sift", "--out", "y"],
                                  ["--seq", "x", "--frontend", "orb", "--out", "y", "--seed", "-1"],
                                  ["--seq", "x", "--frontend", "orb", "--out", "y", "--max-frames", "0"],
                                  ["--seq", "x", "--frontend", "orb", "--out", "y", "--bogus", "1"],
                                  ["--seq"]])
def test_vo_run_usage_errors_exit_2(built, args):
    p = run([built / "vo_run", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
def test_vo_run_missing_sequence_exits_1(built, tmp_path):
    p = run([built / "vo_run", "--seq", tmp_path / "nope", "--frontend", "klt", "--out", tmp_path / "t.tum"])
    assert p.returncode == 1 and p.stderr.startswith("vo_run: "), p.stderr


def read_tum(path):
    rows = [l.split() for l in Path(path).read_text().splitlines()]
    return [r[0] for r in rows], np.array([[float(v) for v in r[1:]] for r in rows])


@need_build
@need_mh01
@pytest.mark.parametrize("frontend", ["orb", "klt"])
def test_vo_run_first_frames_of_mh01(built, tmp_path, frontend):
    out = tmp_path / "traj.tum"
    p = run([built / "vo_run", "--seq", MH01, "--frontend", frontend, "--out", out, "--max-frames", "300",
             "--seed", "3"], timeout=600)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["frontend"] == frontend and r["seed"] == 3 and r["frames"] == 300 and r["unpaired_images"] == 0
    assert r["lost"] == 0 and r["keyframes"] >= 2 and r["inliers"]["median"] >= 100
    assert r["inliers"]["n"] == 299 and 20 <= r["inliers_min"] <= r["inliers"]["median"]  # frame 0 tracks nothing
    # the rectified rig: ORB-SLAM3's EuRoC stereo settings come out of the same call
    assert abs(r["rig"]["baseline"] - 0.110078) < 1e-5 and 430 < r["rig"]["f"] < 440
    stamps, poses = read_tum(out)
    want = [l.split(",")[0] for l in (MH01 / "mav0" / "cam0" / "data.csv").read_text().splitlines()[1:301]]
    assert [s.replace(".", "") for s in stamps] == want  # every frame, its own stamp to the nanosecond
    assert np.allclose(poses[0], [0, 0, 0, 0, 0, 0, 1])  # the world is the first rectified left camera
    assert np.all(np.isfinite(poses))
    assert np.allclose(np.linalg.norm(poses[:, 3:], axis=1), 1, atol=1e-9)


# ---- the harness, with a fake vo_run ----------------------------------------
FAKE = r"""#!/usr/bin/env bash
# fake vo_run / mono_run (the same script under both names): checks its
# arguments like the real one, then behaves as FAKE_VO_MODE says for its
# seed ("1:crash 2:lost"; default ok). mono_run takes no --frontend and
# writes the ground truth at half scale (its scale is arbitrary).
set -u
args=("$@")
seq= fe= seed= out=
me=$(basename "$0")
ba=0
while (($#)); do
  case $1 in --seq) seq=$2;; --frontend) fe=$2;; --seed) seed=$2;; --out) out=$2;; --ba-window) ba=$2;; --ba-max-frames) echo "$2" > "$(dirname "$out")/maxf";;
    *) echo "fake: $1" >&2; exit 64;; esac
  shift 2
done
[[ $me == vo_run || $ba == 0 ]] || { echo "fake: mono_run has no --ba-window" >&2; exit 64; }
if [[ $me == mono_run ]]; then
  [[ -z $fe ]] || { echo "fake: mono_run takes no --frontend" >&2; exit 64; }
  fe=mono
fi
[[ -d $seq/mav0 && -n $fe && -n $seed && -n $out ]] || { echo "fake: bad args ${args[*]}" >&2; exit 64; }
mode=ok
for kv in ${FAKE_VO_MODE:-}; do [[ ${kv%%:*} == "$seed" ]] && mode=${kv#*:}; done
gt=$(dirname "$(dirname "$(dirname "$out")")")/gt_cam0_rect.tum
case $mode in
  crash) echo "boom" >&2; exit 3 ;;
  hang) (exec -a "$FAKE_MARKER" sleep 300) & sleep 300 ;;
  orphan) (exec -a "$FAKE_MARKER" sleep 300) & ;;
esac
if [[ $me == mono_run ]]; then
  awk 'NR % 10 == 1 { $2 *= 0.5; $3 *= 0.5; $4 *= 0.5; print }' "$gt" > "$out"
else
  awk 'NR % 10 == 1' "$gt" > "$out"
fi
lost=0; [[ $mode == lost ]] && lost=4
n=$(grep -c . "$out")
extra=
[[ $me == mono_run ]] && extra=", \"segments\": [{\"segment\": 0}, {\"segment\": 1}], \"written_poses\": $((n - 6)), \"first_pose_frame\": 3"
# the real mono_run has no longest_lost_run (a lost frame starts a new segment)
llr=", \"longest_lost_run\": $lost"
[[ $me == mono_run ]] && llr=
bajson=
[[ $me == vo_run ]] && bajson=", \"ba_window\": $ba, \"ba\": {\"runs\": $((ba > 0 ? 6 : 0)), \"ms\": {\"mean\": 12.5}}"
echo "{\"frames\": $n, \"lost\": $lost$llr, \"keyframes\": 7, \"inliers\": {\"median\": 150}, \"inliers_min\": 42, \"ms_per_frame\": {\"median\": 5.5, \"mean\": 6.5}$bajson$extra}"
"""


@pytest.fixture
def bench(tmp_path):
    seq = tmp_path / "euroc" / "MH_01_easy"
    mav0 = seq / "mav0"
    stamps, xyz, quat = helix(n=600, rate_hz=20.0)
    write_euroc_gt(mav0 / "state_groundtruth_estimate0" / "data.csv", stamps, xyz, quat)
    write_sensor_yaml(mav0 / "state_groundtruth_estimate0" / "sensor.yaml", np.eye(4))
    T_B_C0 = T_of([0, 0, np.pi / 2], np.array([-0.0216, -0.0647, 0.0098]))
    write_sensor_yaml(mav0 / "cam0" / "sensor.yaml", T_B_C0)
    write_sensor_yaml(mav0 / "cam1" / "sensor.yaml", T_B_C0 @ EUROC_T_C1_C2)
    for c in ("cam0", "cam1"):
        (mav0 / c / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(f"{int(t)},{int(t)}.png\n" for t in stamps))
    build = tmp_path / "build"
    build.mkdir()
    for exe in ("vo_run", "mono_run"):
        (build / exe).write_text(FAKE)
        (build / exe).chmod(0o755)
    marker = f"learn-slam-fake-vo-{os.getpid()}-{tmp_path.name}"
    env = {"VO_BUILD": str(build), "EUROC_DIR": str(tmp_path / "euroc"), "LEARN_SLAM_EVAL_PYTHON": sys.executable,
           "FAKE_MARKER": marker}
    return {"root": tmp_path, "env": env, "out": tmp_path / "out", "marker": marker}


def go(bench, *args, mode=None, timeout=300):
    env = dict(bench["env"])
    if mode:
        env["FAKE_VO_MODE"] = mode
    return run(["bash", SCRIPT, "--out", bench["out"], *args], env=env, timeout=timeout)


def summary(bench):
    return json.loads((bench["out"] / "summary.json").read_text())


def row(s, fe, seq="MH_01_easy"):
    [r] = [r for r in s["combos"] if r["frontend"] == fe and r["seq"] == seq]
    return r


def leftovers(marker):
    return subprocess.run(["pgrep", "-f", marker], capture_output=True, text=True).stdout.strip()


def test_harness_runs_each_front_end_n_times_against_the_rectified_ground_truth(bench):
    p = go(bench, "--runs", "2")
    assert p.returncode == 0, p.stdout + p.stderr
    s = summary(bench)
    assert [c["frontend"] for c in s["combos"]] == ["orb", "klt"]
    for fe in ("orb", "klt"):
        c = row(s, fe)
        assert c["runs"] == 2 and c["failed"] == 0 and c["never_lost"] and c["lost_frames"] == 0
        assert c["reference"] == "cam0_rect" and c["align"] == "se3"
        # the fake replays the ground truth: SE(3) alignment leaves ~0
        assert c["ate_rmse_m"]["max"] < 1e-6 and c["inliers_min"]["min"] == 42
        # the fake replays the truth: no scale drift, metric scale
        assert abs(c["scale_ratio_min"] - 1) < 1e-6 and abs(c["scale_ratio_max"] - 1) < 1e-6
        assert c["align_scale"]["median"] == 1.0 and c["coverage"]["median"] == 1.0 and c["segments"] is None
        for i in (1, 2):
            r = json.loads((bench["out"] / "MH_01_easy" / fe / f"run{i}" / "run.json").read_text())
            assert r["seed"] == i and r["status"] == "ok" and r["keyframes"] == 7 and r["ms_per_frame_median"] == 5.5
            assert r["inliers_min"] == 42
    md = (bench["out"] / "summary.md").read_text()
    assert md.count("| MH_01_easy |") == 4  # two tables, two front ends
    assert "pgrep: no process left behind" in p.stdout


def test_a_lost_frame_keeps_the_ate_but_breaks_never_lost(bench):
    p = go(bench, "--runs", "2", "--frontends", "klt", mode="2:lost")
    assert p.returncode == 0, p.stdout + p.stderr
    c = row(summary(bench), "klt")
    assert c["statuses"] == {"ok": 1, "lost": 1} and c["lost_runs"] == 1 and c["lost_frames"] == 4
    assert not c["never_lost"] and c["failed"] == 0 and len([x for x in c["ate_rmse_m_all"] if x is not None]) == 2


def test_crash_is_counted_and_the_batch_goes_on(bench):
    p = go(bench, "--runs", "2", "--frontends", "orb", mode="1:crash")
    assert p.returncode == 0, p.stdout + p.stderr
    c = row(summary(bench), "orb")
    assert c["statuses"] == {"crash": 1, "ok": 1} and c["failed"] == 1 and not c["never_lost"]


def test_hang_is_killed_by_the_timeout(bench):
    p = go(bench, "--runs", "1", "--frontends", "orb", "--timeout", "2", mode="1:hang", timeout=120)
    assert p.returncode == 0, p.stdout + p.stderr
    assert row(summary(bench), "orb")["statuses"] == {"timeout": 1}
    assert not leftovers(bench["marker"])


def test_child_left_behind_by_a_finished_run_is_killed(bench):
    p = go(bench, "--runs", "1", "--frontends", "orb", mode="1:orphan")
    assert p.returncode == 0, p.stdout + p.stderr
    assert not leftovers(bench["marker"])


def test_sigterm_to_the_script_kills_the_running_vo_run(bench):
    env = dict(os.environ, **bench["env"], FAKE_VO_MODE="1:hang")
    proc = subprocess.Popen(["bash", SCRIPT, "--out", bench["out"], "--runs", "1", "--frontends", "orb"], env=env,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    for _ in range(100):
        if leftovers(bench["marker"]):
            break
        time.sleep(0.1)
    assert leftovers(bench["marker"]), "fake never started"
    proc.send_signal(signal.SIGTERM)
    _, err = proc.communicate(timeout=60)
    assert proc.returncode == 143 and "interrupted" in err
    time.sleep(0.5)
    assert not leftovers(bench["marker"])


@pytest.mark.parametrize("args", [["--runs", "0"], ["--runs", "x"], ["--timeout", "0"], ["--frontends", "sift"],
                                  ["--frontends", ""], ["--seqs", ""], ["--bogus"], ["--runs"]])
def test_usage_errors_exit_2(bench, args):
    p = go(bench, *args)
    assert p.returncode == 2, p.stdout + p.stderr


def test_missing_build_points_to_the_build_script(bench):
    (Path(bench["env"]["VO_BUILD"]) / "vo_run").unlink()
    p = go(bench)
    assert p.returncode == 1 and "scripts/build_vo.sh" in p.stderr


def test_missing_sequence_points_to_fetch_script(bench):
    p = go(bench, "--seqs", "V1_02_medium")
    assert p.returncode == 1 and "fetch_euroc.sh V1_02_medium" in p.stderr


def test_second_batch_into_the_same_out_dir_is_refused(bench):
    assert go(bench, "--runs", "1", "--frontends", "orb").returncode == 0
    p = go(bench, "--runs", "1", "--frontends", "orb")
    assert p.returncode == 1 and "earlier batch" in p.stderr


def test_relative_out_dir_works(bench):
    env = dict(bench["env"])
    p = run(["bash", SCRIPT, "--out", "rel", "--runs", "1", "--frontends", "klt"], env=env, cwd=bench["root"])
    assert p.returncode == 0, p.stdout + p.stderr
    assert (bench["root"] / "rel" / "MH_01_easy" / "klt" / "run1" / "run.json").exists()


def test_summarize_without_runs_exits_3(tmp_path):
    p = run([sys.executable, TOOLS / "summarize_vo.py", "--out-dir", tmp_path])
    assert p.returncode == 3


def test_script_is_strict():
    code = [l for l in SCRIPT.read_text().splitlines()[1:] if l.strip() and not l.startswith("#")]
    assert code[0] == "set -euo pipefail"  # the first line that is not a comment


# ---- acceptance on EuRoC MH_01 ----------------------------------------------
@need_build
@need_mh01
@pytest.mark.parametrize("frontend", ["orb", "klt"])
def test_acceptance_mh01_whole_sequence_never_lost(built, tmp_path, frontend):
    out = tmp_path / "out"
    p = run(["bash", SCRIPT, "--out", out, "--runs", "1", "--frontends", frontend], timeout=1800)
    assert p.returncode == 0, p.stdout[-3000:] + p.stderr[-3000:]
    c = row(json.loads((out / "summary.json").read_text()), frontend)
    assert c["never_lost"], c
    assert c["frames"]["median"] == 3682
    ate = c["ate_rmse_m"]["median"]
    assert math.isfinite(ate) and 0 < ate < 1.0, ate  # recorded, not judged: a sanity bound only


# ---- relative motion of chosen frame pairs (step-9's two hard pairs) --------
def _write_tum(path, stamps, xyz, quat_wxyz):
    with open(path, "w") as f:
        for t, p, q in zip(stamps, xyz, quat_wxyz):
            t = int(t)
            f.write(f"{t // 10**9}.{t % 10**9:09d} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                    f"{q[1]:.12f} {q[2]:.12f} {q[3]:.12f} {q[0]:.12f}\n")


def _quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def test_relative_motion_ignores_the_world_frame_and_sees_a_bent_step(tmp_path):
    stamps, xyz, quat = helix(n=400, rate_hz=200.0)
    ref = tmp_path / "ref.tum"
    _write_tum(ref, stamps, xyz, quat)
    frames = tmp_path / "data.csv"
    cam = stamps[::10]  # a 20 Hz camera inside the 200 Hz reference
    frames.write_text("#timestamp [ns],filename\n" + "".join(f"{int(t)},{int(t)}.png\n" for t in cam))
    # the estimate: the same motion in another world frame (any rotation and offset)
    c, s = math.cos(0.7), math.sin(0.7)
    Rw = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    qw = np.array([math.cos(0.35), 0, 0, math.sin(0.35)])
    est_xyz = xyz[::10] @ Rw.T + [3, -2, 1]
    est_q = np.array([_quat_mul(qw, q) for q in quat[::10]])
    est = tmp_path / "est.tum"
    _write_tum(est, cam, est_xyz, est_q)
    p = run([sys.executable, TOOLS / "relative_motion.py", "--est", est, "--ref", ref, "--frames", frames,
             "--pairs", "5:15,20:30"])
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)["pairs"]
    assert [(x["i"], x["j"]) for x in r] == [(5, 15), (20, 30)]
    for x in r:
        assert x["t_direction_error_deg"] < 1e-5 and x["rotation_error_deg"] < 1e-5
        assert abs(x["t_norm_est_m"] - x["t_norm_ref_m"]) < 1e-7 and x["t_norm_ref_m"] > 0.01
    # move frame 15 of the estimate sideways by |t| tan(10 deg): a 10 degree error at that pair only
    d = est_xyz[15] - est_xyz[5]
    side = np.cross(d, [0, 0, 1.0])
    side /= np.linalg.norm(side)
    est_xyz2 = est_xyz.copy()
    est_xyz2[15] = est_xyz[5] + d + side * np.linalg.norm(d) * math.tan(math.radians(10))
    _write_tum(est, cam, est_xyz2, est_q)
    r = json.loads(run([sys.executable, TOOLS / "relative_motion.py", "--est", est, "--ref", ref, "--frames", frames,
                        "--pairs", "5:15,20:30"]).stdout)["pairs"]
    assert abs(r[0]["t_direction_error_deg"] - 10) < 1e-6 and r[1]["t_direction_error_deg"] < 1e-5


@pytest.mark.parametrize("pairs", ["5", "5:5", "9:3", "-1:4", "a:b"])
def test_relative_motion_bad_pairs_exit_2(tmp_path, pairs):
    p = run([sys.executable, TOOLS / "relative_motion.py", "--est", "x", "--ref", "y", "--frames", "z",
             "--pairs", pairs])
    assert p.returncode == 2


def test_relative_motion_missing_estimate_pose_exits_3(tmp_path):
    stamps, xyz, quat = helix(n=100, rate_hz=200.0)
    ref = tmp_path / "ref.tum"
    _write_tum(ref, stamps, xyz, quat)
    frames = tmp_path / "data.csv"
    frames.write_text("".join(f"{int(t)},x.png\n" for t in stamps[::10]))
    est = tmp_path / "est.tum"
    _write_tum(est, stamps[:20:10], xyz[:20:10], quat[:20:10])  # frames 0 and 1 only
    p = run([sys.executable, TOOLS / "relative_motion.py", "--est", est, "--ref", ref, "--frames", frames,
             "--pairs", "0:3"])
    assert p.returncode == 3 and "no estimate pose" in p.stderr


# ---- self-review (code-review medium) ----------------------------------------
def test_relative_motion_zero_translation_is_nan_not_zero(tmp_path):
    stamps, xyz, quat = helix(n=400, rate_hz=200.0)
    ref = tmp_path / "ref.tum"
    _write_tum(ref, stamps, xyz, quat)
    frames = tmp_path / "data.csv"
    cam = stamps[::10]
    frames.write_text("".join(f"{int(t)},x.png\n" for t in cam))
    est_xyz = xyz[::10].copy()
    est_xyz[15] = est_xyz[5]  # the estimate did not move between frames 5 and 15
    est = tmp_path / "est.tum"
    _write_tum(est, cam, est_xyz, quat[::10])
    p = run([sys.executable, TOOLS / "relative_motion.py", "--est", est, "--ref", ref, "--frames", frames,
             "--pairs", "5:15"])
    assert p.returncode == 0, p.stderr
    x = json.loads(p.stdout)["pairs"][0]
    assert x["t_norm_est_m"] == 0 and math.isnan(x["t_direction_error_deg"])


def test_missing_cam0_sensor_yaml_points_to_fetch_script(bench):
    (bench["root"] / "euroc" / "MH_01_easy" / "mav0" / "cam0" / "sensor.yaml").unlink()
    p = go(bench)
    assert p.returncode == 1 and "fetch_euroc.sh MH_01_easy" in p.stderr, p.stderr
    assert not (bench["out"] / "meta.json").exists()


def test_evaluation_that_writes_no_metrics_is_eval_failed(bench, tmp_path):
    py = tmp_path / "py"
    py.write_text(f"#!/usr/bin/env bash\n[[ $1 == */eval_traj.py ]] && exit 0\nexec {sys.executable} \"$@\"\n")
    py.chmod(0o755)
    env = dict(bench["env"], LEARN_SLAM_EVAL_PYTHON=str(py))
    p = run(["bash", SCRIPT, "--out", bench["out"], "--runs", "1", "--frontends", "orb"], env=env)
    assert p.returncode == 0, p.stdout + p.stderr
    c = row(summary(bench), "orb")
    assert c["statuses"] == {"eval_failed": 1} and c["failed"] == 1 and not c["never_lost"]


def test_leftover_check_treats_the_build_path_as_text_not_a_pattern(bench, tmp_path):
    # VO_BUILD with a '.': as a regex it would also match this unrelated process
    build = tmp_path / "b.ild"
    shutil.copytree(bench["env"]["VO_BUILD"], build)
    decoy = f"{tmp_path}/bxild/vo_run --decoy {bench['marker']}"
    d = subprocess.Popen(["bash", "-c", f'exec -a "{decoy}" sleep 60'])
    try:
        time.sleep(0.3)
        env = dict(bench["env"], VO_BUILD=str(build))
        p = run(["bash", SCRIPT, "--out", bench["out"], "--runs", "1", "--frontends", "orb"], env=env)
        assert p.returncode == 0 and "pgrep: no process left behind" in p.stdout, p.stdout + p.stderr
    finally:
        d.kill()
        d.wait()


# ---- step-12: the monocular front end ----------------------------------------
def test_harness_mono_is_aligned_with_sim3_and_its_scale_drift_recorded(bench):
    p = go(bench, "--runs", "2", "--frontends", "mono klt")
    assert p.returncode == 0, p.stdout + p.stderr
    s = summary(bench)
    assert [c["frontend"] for c in s["combos"]] == ["klt", "mono"]
    m, k = row(s, "mono"), row(s, "klt")
    assert m["align"] == "sim3" and k["align"] == "se3"
    # the fake mono writes the truth at half scale: Sim(3) finds 2 and leaves no error
    assert abs(m["align_scale"]["median"] - 2) < 1e-5 and m["ate_rmse_m"]["max"] < 1e-4  # 9 decimals in the files
    assert abs(m["scale_ratio_min"] - 1) < 1e-5 and m["segments"]["median"] == 2 and m["coverage"]["median"] < 1
    r = json.loads((bench["out"] / "MH_01_easy" / "mono" / "run1" / "run.json").read_text())
    assert r["align"] == "sim3" and r["segments"] == 2 and r["first_pose_frame"] == 3 and len(r["scale_ratios"]) >= 2
    assert r["lost"] == 0 and r["ms_per_frame_median"] == 5.5 and r["frames"] > 0
    sc = json.loads((bench["out"] / "MH_01_easy" / "mono" / "run1" / "scale.json").read_text())
    assert sc["align"] == "sim3" and sc["segment_m"] == 10
    md = (bench["out"] / "summary.md").read_text()
    assert "Scale drift" in md and "| MH_01_easy | mono | sim3 |" in md


def test_missing_mono_run_points_to_the_build_script(bench):
    (Path(bench["env"]["VO_BUILD"]) / "mono_run").unlink()
    assert go(bench, "--frontends", "klt", "--runs", "1").returncode == 0  # not needed: fine
    p = run(["bash", SCRIPT, "--out", bench["root"] / "out2", "--frontends", "mono"], env=bench["env"])
    assert p.returncode == 1 and "mono_run" in p.stderr and "build_vo.sh" in p.stderr


def test_scale_drift_failure_keeps_the_ate(bench, tmp_path):
    # a path shorter than one 10 m piece makes scale_drift exit 3: the ATE still stands
    py = tmp_path / "py"
    py.write_text(f"#!/usr/bin/env bash\n[[ $1 == */scale_drift.py ]] && exit 3\nexec {sys.executable} \"$@\"\n")
    py.chmod(0o755)
    env = dict(bench["env"], LEARN_SLAM_EVAL_PYTHON=str(py))
    p = run(["bash", SCRIPT, "--out", bench["out"], "--runs", "1", "--frontends", "mono klt"], env=env)
    assert p.returncode == 0, p.stdout + p.stderr
    for fe in ("mono", "klt"):
        c = row(summary(bench), fe)
        assert c["statuses"] == {"ok": 1} and c["ate_rmse_m"] is not None and c["scale_ratio_min"] is None
        r = json.loads((bench["out"] / "MH_01_easy" / fe / "run1" / "run.json").read_text())
        assert r["scale_status"] == "failed" and "scale_ratios" not in r


def test_summarize_reads_a_step11_batch_without_the_new_fields(tmp_path):
    d = tmp_path / "MH_01_easy" / "klt" / "run1"
    d.mkdir(parents=True)
    (d / "run.json").write_text(json.dumps({"seq": "MH_01_easy", "frontend": "klt", "run": 1, "status": "ok",
                                            "frames": 10, "lost": 0, "wall_s": 1.0, "reference": "cam0_rect",
                                            "align": "se3", "ate_rmse_m": 0.1}))
    p = run([sys.executable, TOOLS / "summarize_vo.py", "--out-dir", tmp_path])
    assert p.returncode == 0, p.stderr
    c = json.loads((tmp_path / "summary.json").read_text())["combos"][0]
    assert c["coverage"]["median"] == 1.0 and c["scale_ratio_min"] is None


@need_build
def test_mono_run_refuses_cameras_of_different_size(built, tmp_path):
    for c, size in (("cam0", (752, 480)), ("cam1", (640, 480))):
        d = tmp_path / "mav0" / c
        d.mkdir(parents=True)
        y = (MH01 / "mav0" / c / "sensor.yaml").read_text() if (MH01 / "mav0" / c / "sensor.yaml").exists() else None
        if y is None:
            pytest.skip("needs MH_01_easy for the camera files")
        y = re.sub(r"resolution: \[.*?\]", f"resolution: [{size[0]}, {size[1]}]", y)
        (d / "sensor.yaml").write_text(y)
        (d / "data.csv").write_text("#timestamp [ns],filename\n1,a.png\n2,b.png\n")
    p = run([built / "mono_run", "--seq", tmp_path, "--out", tmp_path / "t.tum"])
    assert p.returncode == 1 and "differ in size" in p.stderr, p.stderr


@need_build
@pytest.mark.parametrize("args", [[], ["--out", "y"], ["--seq", "x"], ["--seq", "x", "--out", "y", "--frontend", "klt"],
                                  ["--seq", "x", "--out", "y", "--seed", "-1"],
                                  ["--seq", "x", "--out", "y", "--max-frames", "0"], ["--seq"]])
def test_mono_run_usage_errors_exit_2(built, args):
    p = run([built / "mono_run", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
@need_mh01
def test_mono_run_first_frames_of_mh01(built, tmp_path):
    out = tmp_path / "traj.tum"
    p = run([built / "mono_run", "--seq", MH01, "--out", out, "--max-frames", "300", "--seed", "2"], timeout=600)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["frontend"] == "mono" and r["seed"] == 2 and r["frames"] == 300
    assert 0 < r["first_pose_frame"] < 100 and r["lost"] == 0 and len(r["segments"]) == 1
    seg = r["segments"][0]
    stamps, poses = read_tum(out)
    assert len(stamps) == r["written_poses"] == seg["poses"] == r["posed_frames"] + 1  # + the reference frame
    want = [l.split(",")[0] for l in (MH01 / "mav0" / "cam0" / "data.csv").read_text().splitlines()[1:301]]
    got = [x.replace(".", "") for x in stamps]
    assert got[0] == str(seg["reference_t"]) and got == sorted(got) and set(got) <= set(want)
    assert np.allclose(poses[0], [0, 0, 0, 0, 0, 0, 1])  # the reference frame is the world
    assert np.all(np.isfinite(poses)) and r["inliers_min"] >= 20


@need_build
@need_mh01
def test_acceptance_mh01_mono_sim3_ate_and_scale_drift(built, tmp_path):
    out = tmp_path / "out"
    p = run(["bash", SCRIPT, "--out", out, "--runs", "1", "--frontends", "mono"], timeout=1800)
    assert p.returncode == 0, p.stdout[-3000:] + p.stderr[-3000:]
    c = row(json.loads((out / "summary.json").read_text()), "mono")
    assert c["failed"] == 0 and c["align"] == "sim3", c
    assert math.isfinite(c["ate_rmse_m"]["median"])
    ratios = c["scale_ratios_all"][0]
    assert len(ratios) >= 7 and all(math.isfinite(x) and x > 0 for x in ratios)  # ~78 m of path


# ---- step-13: local BA ------------------------------------------------------------
def test_harness_passes_the_ba_window_and_records_it(bench):
    p = go(bench, "--runs", "2", "--frontends", "orb klt", "--ba-window", "3")
    assert p.returncode == 0, p.stdout + p.stderr
    meta = json.loads((bench["out"] / "meta.json").read_text())
    assert meta["ba_window"] == 3
    for fe in ("orb", "klt"):
        c = row(summary(bench), fe)
        assert c["ba_window"] == 3 and c["ba_runs"]["median"] == 6 and c["ba_ms_mean"]["median"] == 12.5
        assert c["ms_per_frame_mean"]["median"] == 6.5
        r = json.loads((bench["out"] / "MH_01_easy" / fe / "run1" / "run.json").read_text())
        assert r["ba_window"] == 3 and r["ba_runs"] == 6


def test_harness_passes_the_ba_frame_cap(bench):
    p = go(bench, "--runs", "1", "--frontends", "klt", "--ba-window", "3", "--ba-max-frames", "20")
    assert p.returncode == 0, p.stdout + p.stderr
    assert json.loads((bench["out"] / "meta.json").read_text())["ba_max_frames"] == 20
    assert (bench["out"] / "MH_01_easy" / "klt" / "run1" / "maxf").read_text().strip() == "20"


def test_harness_without_ba_records_window_0(bench):
    assert go(bench, "--runs", "1", "--frontends", "klt").returncode == 0
    c = row(summary(bench), "klt")
    assert c["ba_window"] == 0 and c["ba_runs"]["median"] == 0 and c["ba_ms_mean"] is None


@pytest.mark.parametrize("args", [["--ba-window", "-1"], ["--ba-window", "x"], ["--ba-window", "2", "--frontends", "mono"],
                                  ["--ba-window"], ["--ba-max-frames", "-3"], ["--ba-max-frames"],
                                  ["--ba-window", "08"], ["--ba-window", "101"], ["--ba-max-frames", "007"],
                                  ["--ba-max-frames", "100001"]])
def test_ba_window_usage_errors_exit_2(bench, args):
    p = go(bench, *args)
    assert p.returncode == 2, p.stdout + p.stderr


@need_build
@pytest.mark.parametrize("args", [["--seq", "x", "--frontend", "klt", "--out", "y", "--ba-window", "-1"],
                                  ["--seq", "x", "--frontend", "klt", "--out", "y", "--ba-window", "101"],
                                  ["--seq", "x", "--frontend", "klt", "--out", "y", "--ba-max-frames", "-1"]])
def test_vo_run_ba_window_usage_errors_exit_2(built, args):
    p = run([built / "vo_run", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
@need_mh01
def test_vo_run_with_ba_on_the_first_frames_of_mh01(built, tmp_path):
    out = {}
    for w in (0, 3):
        p = run([built / "vo_run", "--seq", MH01, "--frontend", "klt", "--out", tmp_path / f"t{w}.tum",
                 "--max-frames", "300", "--seed", "1", "--ba-window", str(w)], timeout=600)
        assert p.returncode == 0, p.stderr
        out[w] = json.loads(p.stdout)
    assert out[0]["ba_window"] == 0 and out[0]["ba"]["runs"] == 0
    b = out[3]["ba"]
    assert out[3]["ba_window"] == 3 and b["runs"] == out[3]["keyframes"] - 1  # every keyframe but the first
    assert b["rms_after_px"]["max"] <= b["rms_before_px"]["max"] and b["ms"]["mean"] > 0
    assert out[3]["lost"] == 0 and out[3]["frames"] == 300

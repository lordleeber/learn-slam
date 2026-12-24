"""Spec for scripts/run_orbslam3_euroc.sh (ROADMAP step-2).

From the ROADMAP:
- runs ORB-SLAM3's EuRoC examples N times per (sequence, mode), with the
  viewer OFF (G3), a timeout, and cleanup of everything it started
  (rule 8: setsid + kill the process group; pgrep shows nothing left);
- every combination is evaluated against ground truth with
  tools/eval_traj.py and the summary records median / min / max ATE, the
  alignment and the number of failed runs (G2).
From ORB-SLAM3 v1.0's sources (not from our script):
- the examples take: vocabulary settings sequence_dir times_file name, and
  write f_<name>.txt in the CURRENT directory (Examples/*/..._euroc.cc);
- mono saves the LEFT CAMERA pose T_w_c0, stereo the RECTIFIED left camera
  T_w_r1 (src/Settings.cc rectifies PinHole pairs), the inertial modes the
  IMU BODY pose T_w_b (src/System.cc, SaveTrajectoryEuRoC); so the camera
  modes must be compared with the matching ground truth from
  tools/euroc_cam_gt.py;
- the paper aligns monocular with Sim(3) and everything else with SE(3).
The fake ORB-SLAM3 below is a shell script in the real directory layout; it
copies a trajectory the test prepared, so only the right reference frame
and alignment give ~0 error.
"""
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

from conftest import REPO, SCRIPTS, TOOLS, helix, run, write_euroc_gt
from test_euroc_cam_gt import EUROC_T_C1_C2, T_of, write_sensor_yaml

SCRIPT = SCRIPTS / "run_orbslam3_euroc.sh"
MODES = {  # mode -> (Examples dir, binary)
    "mono": ("Monocular", "mono_euroc"),
    "stereo": ("Stereo", "stereo_euroc"),
    "mono_inertial": ("Monocular-Inertial", "mono_inertial_euroc"),
    "stereo_inertial": ("Stereo-Inertial", "stereo_inertial_euroc"),
}

FAKE = r"""#!/usr/bin/env bash
# fake ORB-SLAM3 EuRoC example: checks its arguments like the real one
# would need them, then behaves as $FAKE_ORB_MODE says.
set -u
[[ $# -eq 5 ]] || { echo "fake: want 5 args, got $#" >&2; exit 64; }
voc=$1 settings=$2 seq=$3 times=$4 name=$5
[[ -f $voc ]] || { echo "fake: no vocabulary $voc" >&2; exit 64; }
[[ $settings == */Examples/@DIR@/EuRoC.yaml && -f $settings ]] || { echo "fake: bad settings $settings" >&2; exit 64; }
[[ -d $seq/mav0 ]] || { echo "fake: bad sequence $seq" >&2; exit 64; }
[[ $times == */Examples/@DIR@/EuRoC_TimeStamps/* && -f $times ]] || { echo "fake: bad times $times" >&2; exit 64; }
[[ ${LEARN_SLAM_ORBSLAM3_VIEWER:-unset} == 0 ]] || { echo "fake: viewer not off" >&2; exit 65; }
echo "There are 1 maps in the atlas"
case ${FAKE_ORB_MODE:-ok} in
  ok)    cp "$FAKE_TRAJ_DIR/@MODE@.txt" "f_$name.txt"; exit 0 ;;
  crash) kill -SEGV $$ ;;
  crash_after_save) cp "$FAKE_TRAJ_DIR/@MODE@.txt" "f_$name.txt"; kill -SEGV $$ ;;
  hang)  sleep 300 ;;
  orphan) setsid=no; (exec -a "$FAKE_MARKER" sleep 300) & cp "$FAKE_TRAJ_DIR/@MODE@.txt" "f_$name.txt"; exit 0 ;;
  hang_with_child) (exec -a "$FAKE_MARKER" sleep 300) & sleep 300 ;;
esac
"""


def write_orbslam3(path, stamps, xyz, quat_wxyz, scale=1.0):
    with open(path, "w") as f:
        for t, p, q in zip(stamps, xyz * scale, quat_wxyz):
            f.write(f"{float(int(t)):.6f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
                    f"{q[1]:.9f} {q[2]:.9f} {q[3]:.9f} {q[0]:.9f}\n")


@pytest.fixture
def bench(tmp_path):
    orb = tmp_path / "orbslam3"
    (orb / "Vocabulary").mkdir(parents=True)
    (orb / "Vocabulary" / "ORBvoc.txt").write_text("fake\n")
    seq = tmp_path / "euroc" / "MH_01_easy"
    mav0 = seq / "mav0"
    stamps, xyz, quat = helix(n=600, rate_hz=20.0)
    write_euroc_gt(mav0 / "state_groundtruth_estimate0" / "data.csv", stamps, xyz, quat)
    write_sensor_yaml(mav0 / "state_groundtruth_estimate0" / "sensor.yaml", np.eye(4))
    lever = np.array([-0.0216, -0.0647, 0.0098])
    T_B_C0 = T_of([0, 0, np.pi / 2], lever)
    write_sensor_yaml(mav0 / "cam0" / "sensor.yaml", T_B_C0)
    write_sensor_yaml(mav0 / "cam1" / "sensor.yaml", T_B_C0 @ EUROC_T_C1_C2)

    def gt(*extra):
        out = tmp_path / f"gt{len(extra)}.tum"
        r = run([sys.executable, TOOLS / "euroc_cam_gt.py", "--mav0", mav0, "--out", out, *extra])
        assert r.returncode == 0, r.stderr
        rows = np.array([[float(v) for v in l.split()] for l in out.read_text().splitlines()])
        return rows[:, 1:4], rows[:, [7, 4, 5, 6]]

    # mono saves T_w_c0 (cam0); stereo saves T_w_r1 (rectified left camera)
    cam_xyz, cam_q = gt()
    rect_xyz, rect_q = gt("--rectify-with", "cam1")
    trajs = tmp_path / "trajs"
    trajs.mkdir()
    write_orbslam3(trajs / "mono.txt", stamps, cam_xyz, cam_q, scale=0.5)  # arbitrary scale
    write_orbslam3(trajs / "stereo.txt", stamps, rect_xyz, rect_q)
    write_orbslam3(trajs / "mono_inertial.txt", stamps, xyz, quat)
    write_orbslam3(trajs / "stereo_inertial.txt", stamps, xyz, quat)
    for mode, (d, exe) in MODES.items():
        ex = orb / "Examples" / d
        (ex / "EuRoC_TimeStamps").mkdir(parents=True)
        (ex / "EuRoC.yaml").write_text("%YAML:1.0\n")
        (ex / "EuRoC_TimeStamps" / "MH01.txt").write_text(
            "".join(f"{int(t)}\n" for t in stamps))
        f = ex / exe
        f.write_text(FAKE.replace("@DIR@", d).replace("@MODE@", mode))
        f.chmod(0o755)
    marker = f"learn-slam-fake-orphan-{os.getpid()}-{tmp_path.name}"
    env = {
        "ORBSLAM3_DIR": str(orb),
        "EUROC_DIR": str(tmp_path / "euroc"),
        "LEARN_SLAM_EVAL_PYTHON": sys.executable,
        "FAKE_TRAJ_DIR": str(trajs),
        "FAKE_MARKER": marker,
    }
    return {"root": tmp_path, "env": env, "out": tmp_path / "out", "marker": marker,
            "n_frames": len(stamps)}


def go(bench, *args, mode_env=None, timeout=300):
    env = dict(bench["env"])
    if mode_env:
        env["FAKE_ORB_MODE"] = mode_env
    return run(["bash", SCRIPT, "--out", bench["out"], "--seqs", "MH_01_easy", *args],
               env=env, timeout=timeout)


def summary(bench):
    return json.loads((bench["out"] / "summary.json").read_text())


def row(s, mode, seq="MH_01_easy"):
    [r] = [r for r in s["combos"] if r["mode"] == mode and r["seq"] == seq]
    return r


def leftovers(marker):
    return subprocess.run(["pgrep", "-f", marker], capture_output=True, text=True).stdout.strip()


def test_every_mode_uses_its_own_reference_frame_and_alignment(bench):
    r = go(bench, "--runs", "2")
    assert r.returncode == 0, r.stdout + r.stderr
    s = summary(bench)
    want_align = {"mono": "sim3", "stereo": "se3", "mono_inertial": "se3", "stereo_inertial": "se3"}
    want_ref = {"mono": "cam0", "stereo": "cam0_rect", "mono_inertial": "body",
                "stereo_inertial": "body"}
    for mode in MODES:
        c = row(s, mode)
        assert c["runs"] == 2 and c["failed"] == 0, c
        assert c["align"] == want_align[mode]
        assert c["reference"] == want_ref[mode]
        assert c["ate_rmse_m"]["median"] < 1e-5, (mode, c)
        # RPE is expressed in each pose's own frame: only the right frame
        # (rectified for stereo) gives ~0 here
        assert c["rpe_rmse_m"]["median"] < 1e-5, (mode, c)
        assert c["ate_rmse_m"]["min"] <= c["ate_rmse_m"]["median"] <= c["ate_rmse_m"]["max"]
        assert c["coverage"]["median"] == pytest.approx(1.0)
    assert abs(row(s, "mono")["scale"]["median"] - 2.0) < 1e-6
    md = (bench["out"] / "summary.md").read_text()
    for mode in MODES:
        assert mode in md
    assert "median" in md and "failed" in md


def test_each_run_is_recorded(bench):
    assert go(bench, "--runs", "2", "--modes", "stereo").returncode == 0
    for i in (1, 2):
        d = bench["out"] / "MH_01_easy" / "stereo" / f"run{i}"
        rec = json.loads((d / "run.json").read_text())
        assert rec["status"] == "ok"
        assert rec["exit_code"] == 0
        assert rec["n_maps"] == 1
        assert rec["n_frames"] == bench["n_frames"]
        assert (d / "f_traj.txt").exists()
        assert (d / "orbslam3.log").exists()
        assert (d / "metrics.json").exists()


def test_hang_is_killed_by_the_timeout_and_counted_as_failed(bench):
    t0 = time.monotonic()
    r = go(bench, "--runs", "1", "--modes", "stereo", "--timeout", "2", mode_env="hang_with_child")
    assert r.returncode == 0, r.stdout + r.stderr
    assert time.monotonic() - t0 < 60
    c = row(summary(bench), "stereo")
    assert c["failed"] == 1 and c["statuses"] == {"timeout": 1}
    assert leftovers(bench["marker"]) == ""


def test_child_left_behind_by_a_finished_run_is_killed(bench):
    r = go(bench, "--runs", "1", "--modes", "stereo", mode_env="orphan")
    assert r.returncode == 0, r.stdout + r.stderr
    assert leftovers(bench["marker"]) == ""
    assert row(summary(bench), "stereo")["failed"] == 0


def test_crash_is_counted_and_the_batch_goes_on(bench):
    r = go(bench, "--runs", "2", "--modes", "stereo mono", mode_env="crash")
    assert r.returncode == 0, r.stdout + r.stderr
    s = summary(bench)
    for mode in ("stereo", "mono"):
        c = row(s, mode)
        assert c["failed"] == 2 and c["statuses"] == {"crash": 2}
        assert c["ate_rmse_m"] is None


def test_crash_after_saving_keeps_the_ate_but_says_so(bench):
    r = go(bench, "--runs", "1", "--modes", "stereo", mode_env="crash_after_save")
    assert r.returncode == 0, r.stdout + r.stderr
    c = row(summary(bench), "stereo")
    assert c["failed"] == 0
    assert c["statuses"] == {"crash_after_save": 1}
    assert c["ate_rmse_m"]["median"] < 1e-5


def test_sigterm_to_the_script_kills_the_running_example(bench):
    env = dict(os.environ, **bench["env"], FAKE_ORB_MODE="hang_with_child")
    p = subprocess.Popen(["bash", SCRIPT, "--out", bench["out"], "--seqs", "MH_01_easy",
                          "--runs", "1", "--modes", "stereo", "--timeout", "120"],
                         env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    for _ in range(100):
        if leftovers(bench["marker"]):
            break
        time.sleep(0.1)
    assert leftovers(bench["marker"]), "fake never started"
    p.send_signal(signal.SIGTERM)
    p.wait(timeout=30)
    assert p.returncode != 0
    time.sleep(0.5)
    assert leftovers(bench["marker"]) == ""


@pytest.mark.parametrize("args", [["--modes", "rgbd"], ["--runs", "0"], ["--runs", "x"],
                                  ["--bogus"], ["--seqs", "MH_09_nope"]])
def test_usage_errors_exit_2(bench, args):
    r = go(bench, *args)
    assert r.returncode == 2, r.stdout + r.stderr


def test_missing_build_points_to_setup_script(bench):
    (bench["root"] / "orbslam3" / "Vocabulary" / "ORBvoc.txt").unlink()
    r = go(bench, "--runs", "1", "--modes", "stereo")
    assert r.returncode == 1
    assert "setup_third_party.sh" in r.stderr


def test_missing_sequence_points_to_fetch_script(bench):
    r = go(bench, "--runs", "1", "--modes", "stereo", "--seqs", "V1_02_medium")
    assert r.returncode == 1
    assert "fetch_euroc.sh" in r.stderr


def test_script_is_strict_and_cleans_up():
    import re
    text = SCRIPT.read_text()
    assert "set -euo pipefail" in text
    assert "setsid" in text and "pgrep" in text and "trap" in text
    code = [l for l in text.splitlines() if not l.lstrip().startswith("#")]
    swallowed = [l for l in code if re.search(r"\|\|\s*(echo|true|:)\b", l)]
    assert swallowed == [], swallowed


def test_example_with_unresolvable_shared_library_fails_before_the_batch(bench, tmp_path):
    # Found for real (step-2): Pangolin's installed libraries had no RUNPATH,
    # and the example's RUNPATH only covers its DIRECT dependencies, so
    # libpango_display.so.0 could not find libpango_windowing.so.0 and every
    # run would exit 127 in a millisecond. The harness must say so once,
    # before starting 40 runs.
    import shutil
    if not shutil.which("cc"):
        pytest.skip("needs a C compiler")
    b = tmp_path / "elf"
    b.mkdir()
    (b / "dep.c").write_text("int dep(void) { return 0; }\n")
    (b / "main.c").write_text("int dep(void);\nint main(void) { return dep(); }\n")
    assert run(["cc", "-shared", "-fPIC", "-o", b / "libdep.so", b / "dep.c"]).returncode == 0
    exe = bench["root"] / "orbslam3" / "Examples" / "Stereo" / "stereo_euroc"
    assert run(["cc", "-o", exe, b / "main.c", f"-L{b}", "-ldep"]).returncode == 0
    (b / "libdep.so").unlink()
    r = go(bench, "--runs", "1", "--modes", "stereo")
    assert r.returncode == 1
    assert "libdep.so" in r.stderr and "not found" in r.stderr


def test_relative_out_dir_works(bench):
    # Found for real (step-2): with --out out/x the example runs inside
    # out/x/<seq>/<mode>/run1 and the relative log path no longer existed.
    r = run(["bash", SCRIPT, "--out", "rel_out", "--seqs", "MH_01_easy", "--runs", "1",
             "--modes", "stereo"], env=bench["env"], cwd=bench["root"], timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    s = json.loads((bench["root"] / "rel_out" / "summary.json").read_text())
    assert row(s, "stereo")["failed"] == 0


# ---- review findings (step-2) ------------------------------------------------

def test_second_batch_into_the_same_out_dir_is_refused(bench):
    # A second, smaller batch into the same --out used to leave the first
    # batch's run<i> directories in place, and the summary mixed both.
    assert go(bench, "--runs", "2", "--modes", "stereo").returncode == 0
    before = (bench["out"] / "summary.json").read_text()
    r = go(bench, "--runs", "1", "--modes", "stereo")
    assert r.returncode == 1
    assert "--out" in r.stderr
    assert (bench["out"] / "summary.json").read_text() == before


def test_eval_only_re_evaluates_saved_trajectories_with_fresh_ground_truth(bench):
    assert go(bench, "--runs", "1", "--modes", "stereo mono").returncode == 0
    rec0 = json.loads((bench["out"] / "MH_01_easy" / "stereo" / "run1" / "run.json").read_text())
    for name in ("gt_cam0.tum", "gt_cam0_rect.tum"):  # a half-written reference
        f = bench["out"] / "MH_01_easy" / name
        f.write_text("\n".join(f.read_text().splitlines()[:5]) + "\n")
    r = go(bench, "--runs", "1", "--modes", "stereo mono", "--eval-only")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[run]" not in r.stdout  # nothing was executed again
    s = summary(bench)
    for mode in ("stereo", "mono"):
        c = row(s, mode)
        assert c["failed"] == 0 and c["ate_rmse_m"]["median"] < 1e-5, c
    rec1 = json.loads((bench["out"] / "MH_01_easy" / "stereo" / "run1" / "run.json").read_text())
    assert rec1["exit_code"] == rec0["exit_code"] and rec1["wall_s"] == rec0["wall_s"]
    assert rec1["n_matched"] == bench["n_frames"]


def test_eval_only_without_an_earlier_batch_fails(bench):
    r = go(bench, "--runs", "1", "--modes", "stereo", "--eval-only")
    assert r.returncode == 1
    assert "run.json" in r.stderr


def test_unrelated_process_naming_the_examples_path_is_not_a_leftover(bench):
    # The final check used to match any command line containing the path,
    # e.g. an editor or a pager opened on an example's source.
    path = str(bench["root"] / "orbslam3" / "Examples" / "Stereo" / "stereo_euroc.cc")
    other = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(120)", path])
    try:
        r = go(bench, "--runs", "1", "--modes", "stereo")
        assert r.returncode == 0, r.stdout + r.stderr
    finally:
        other.kill()
        other.wait()

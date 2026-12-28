"""Spec for loop/ (step-14) from the outside: the build and its GoogleTest
suite, loop_run / reloc_run's command lines, a short real run on MH_01 and
MH_02 when they are downloaded, and scripts/run_loop_euroc.sh with fake
tools (written before the script was run on real data).
"""
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from conftest import REPO, SCRIPTS, TOOLS, helix, run, write_euroc_gt
from test_euroc_cam_gt import EUROC_T_C1_C2, T_of, write_sensor_yaml

BUILD = REPO / "build" / "loop"
VOCAB = REPO / "third_party" / "src" / "orbslam3" / "Vocabulary" / "ORBvoc.txt"
MH01 = REPO / "datasets" / "euroc" / "MH_01_easy"
MH02 = REPO / "datasets" / "euroc" / "MH_02_easy"
SCRIPT = SCRIPTS / "run_loop_euroc.sh"
need_build = pytest.mark.skipif(not (REPO / "third_party/install/include/gtsam").is_dir() or not VOCAB.is_file(),
                                reason="GTSAM or ORB-SLAM3's vocabulary not set up (scripts/setup_third_party.sh)")
need_data = pytest.mark.skipif(not (MH01 / "mav0").is_dir() or not (MH02 / "mav0").is_dir(),
                               reason="MH_01_easy / MH_02_easy not downloaded (scripts/fetch_euroc.sh)")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_loop.sh"], timeout=1800)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


@need_build
def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "g.xml"
    p = run([built / "loop_tests", f"--gtest_output=xml:{xml}"], timeout=900)
    assert p.returncode == 0, p.stdout[-3000:]
    cases = ET.parse(xml).getroot().iter("testcase")
    assert len(list(cases)) == 12  # the exact count: a test that disappears is noticed


@need_build
@pytest.mark.parametrize("args", [[], ["--seq", "x"], ["--seq", "x", "--frontend", "sift", "--vocab", "v", "--out-dir", "o"],
                                  ["--seq", "x", "--frontend", "klt", "--vocab", "v", "--out-dir", "o", "--min-inliers", "3"],
                                  ["--seq", "x", "--frontend", "klt", "--vocab", "v", "--out-dir", "o", "--bogus", "1"]])
def test_loop_run_usage_errors_exit_2(built, args):
    p = run([built / "loop_run", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
def test_loop_run_usage_names_every_option(built):
    # review: --max-depth-m was parsed but missing from the usage text
    p = run([built / "loop_run"])
    for opt in ("--seed", "--max-frames", "--ba-window", "--ba-max-frames", "--min-gap-s", "--min-inliers",
                "--consistency", "--max-depth-m"):
        assert opt in p.stderr, opt


@need_build
@pytest.mark.parametrize("args", [[], ["--map", "m", "--seq", "s", "--vocab", "v", "--out-dir", "o", "--every", "0"]])
def test_reloc_run_usage_errors_exit_2(built, args):
    p = run([built / "reloc_run", *args])
    assert p.returncode == 2 and "usage:" in p.stderr, p.stderr


@need_build
def test_missing_inputs_exit_1(built, tmp_path):
    p = run([built / "loop_run", "--seq", tmp_path / "none", "--frontend", "klt", "--vocab", VOCAB, "--out-dir", tmp_path / "o"])
    assert p.returncode == 1, p.stderr
    p = run([built / "reloc_run", "--map", tmp_path / "none.bin", "--seq", MH02 if MH02.is_dir() else tmp_path,
             "--vocab", VOCAB, "--out-dir", tmp_path / "o", "--max-frames", "2"], timeout=300)
    assert p.returncode == 1, p.stderr


@need_build
@need_data
def test_a_short_run_on_mh01_and_relocalisation_in_mh02(built, tmp_path):
    # the first 600 frames of MH_01 (the drone on the ground, then lifting off at the
    # start position): a map of that corner; MH_02 starts there too
    p = run([built / "loop_run", "--seq", MH01, "--frontend", "klt", "--vocab", VOCAB, "--out-dir", tmp_path / "l",
             "--max-frames", "600", "--seed", "1"], timeout=900)
    assert p.returncode == 0, p.stderr
    s = json.loads(p.stdout)
    assert s["frames"] == 600 and s["lost"] == 0 and s["keyframes"] >= 2
    for f in ("traj_vo.tum", "traj_loop.tum", "keyframes_vo.tum", "keyframes_loop.tum", "loops.csv", "map.bin"):
        assert (tmp_path / "l" / f).is_file(), f
    assert len((tmp_path / "l" / "traj_loop.tum").read_text().splitlines()) == 600
    p = run([built / "reloc_run", "--map", tmp_path / "l" / "map.bin", "--seq", MH02, "--vocab", VOCAB,
             "--out-dir", tmp_path / "r", "--max-frames", "100", "--every", "10"], timeout=900)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["tried"] == 10 and r["ok"] >= 1 and r["first_ok_frame"] >= 0
    assert r["map_keyframes"] == s["keyframes"]


# ---- the batch script, with fake tools ---------------------------------------------
FAKE_LOOP = r"""#!/usr/bin/env bash
set -u
out= seed=
while (($#)); do case $1 in --out-dir) out=$2;; --seed) seed=$2;; esac; shift 2; done
[[ -n $out && -n $seed ]] || { echo "fake: bad args" >&2; exit 64; }
[[ ${FAKE_MODE:-} == crash$seed ]] && { echo boom >&2; exit 3; }
mkdir -p "$out"
gt=$(dirname "$(dirname "$out")")/gt_MH_01_easy.tum
# the VO drifts by seed * 1 cm per 100 rows in x; the loop result is the ground truth
awk -v s="$seed" 'NR % 10 == 1 { $2 += s * 0.01 * NR / 100; print }' "$gt" > "$out/traj_vo.tum"
awk 'NR % 10 == 1' "$gt" > "$out/traj_loop.tum"
awk 'NR % 50 == 1' "$gt" > "$out/keyframes_vo.tum"
cp "$out/keyframes_vo.tum" "$out/keyframes_loop.tum"
python3 - "$out" <<'PY'
import sys, numpy as np
out = sys.argv[1]
kf = [l.split() for l in open(out + "/keyframes_vo.tum")]
def T(r):
    x, y, z, w = map(float, r[4:8]); n = (x*x+y*y+z*z+w*w) ** 0.5; x, y, z, w = x/n, y/n, z/n, w/n
    M = np.eye(4); M[:3, 3] = list(map(float, r[1:4]))
    M[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)], [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)], [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    return M
q, m = len(kf) - 1, 0
G = np.linalg.inv(T(kf[m])) @ T(kf[q])
R = G[:3, :3]; w = 0.5 * (1 + np.trace(R)) ** 0.5
qx, qy, qz = (R[2,1]-R[1,2])/(4*w), (R[0,2]-R[2,0])/(4*w), (R[1,0]-R[0,1])/(4*w)
open(out + "/loops.csv", "w").write("query,match,t_query,t_match,score,matches,inliers,tx,ty,tz,qx,qy,qz,qw\n"
    f"{q},{m},{kf[q][0]},{kf[m][0]},0.03,90,80,{G[0,3]},{G[1,3]},{G[2,3]},{qx},{qy},{qz},{w}\n")
PY
echo map > "$out/map.bin"
echo '{"frames": 100, "lost": 0, "keyframes": 12, "loops": 1, "vocab_load_ms": 4000, "loop_ms_per_keyframe": {"median": 25}, "vo_ms_per_frame": {"mean": 8}, "graph": {"ms": 3}}'
"""
FAKE_RELOC = r"""#!/usr/bin/env bash
set -u
out= map=
while (($#)); do case $1 in --out-dir) out=$2;; --map) map=$2;; esac; shift 2; done
mkdir -p "$out"
gt=$(dirname "$(dirname "$(dirname "$map")")")/gt_MH_02_easy.tum
awk 'NR % 40 == 1' "$gt" > "$out/reloc.tum"
n=$(grep -c . "$out/reloc.tum")
echo "{\"tried\": $((n + 2)), \"ok\": $n, \"first_ok_wall_s\": 5.5, \"ms_per_query\": {\"median\": 30}}"
"""


@pytest.fixture
def bench(tmp_path):
    euroc = tmp_path / "euroc"
    T_B_C0 = T_of([0, 0, np.pi / 2], np.array([-0.0216, -0.0647, 0.0098]))
    for seq, t0 in (("MH_01_easy", 1403636579763555584), ("MH_02_easy", 1403636859551666432)):
        mav0 = euroc / seq / "mav0"
        stamps, xyz, quat = helix(n=600, rate_hz=20.0, t0_ns=t0)
        write_euroc_gt(mav0 / "state_groundtruth_estimate0" / "data.csv", stamps, xyz, quat)
        write_sensor_yaml(mav0 / "state_groundtruth_estimate0" / "sensor.yaml", np.eye(4))
        write_sensor_yaml(mav0 / "cam0" / "sensor.yaml", T_B_C0)
        write_sensor_yaml(mav0 / "cam1" / "sensor.yaml", T_B_C0 @ EUROC_T_C1_C2)
        for c in ("cam0", "cam1"):
            (mav0 / c / "data.csv").write_text("#timestamp [ns],filename\n" + "".join(f"{int(t)},{int(t)}.png\n" for t in stamps))
    build = tmp_path / "build"
    build.mkdir()
    for exe, text in (("loop_run", FAKE_LOOP), ("reloc_run", FAKE_RELOC)):
        (build / exe).write_text(text)
        (build / exe).chmod(0o755)
    vocab = tmp_path / "voc.txt"
    vocab.write_text("fake")
    env = {"LOOP_BUILD": str(build), "EUROC_DIR": str(euroc), "LOOP_VOCAB": str(vocab),
           "LEARN_SLAM_EVAL_PYTHON": sys.executable}
    return {"env": env, "out": tmp_path / "out"}


def go(bench, *args, mode=None):
    env = dict(bench["env"])
    if mode:
        env["FAKE_MODE"] = mode
    return run(["bash", SCRIPT, "--out", bench["out"], *args], env=env, timeout=600)


def test_harness_runs_evaluates_and_summarises(bench):
    p = go(bench, "--runs", "2", "--frontends", "klt")
    assert p.returncode == 0, p.stdout + p.stderr
    s = json.loads((bench["out"] / "summary.json").read_text())
    [c] = s["combos"]
    assert c["frontend"] == "klt" and c["runs"] == 2 and c["ok"] == 2
    assert c["ate_loop_m"]["max"] < 1e-6 < c["ate_vo_m"]["min"]  # the loop result is the ground truth here
    assert c["loops_correct_total"] == 2 and c["precision_all"] == 1.0
    assert c["reloc_pos_err_max_m"] < 1e-6 and c["reloc_good_fraction"]["min"] > 0
    r = json.loads((bench["out"] / "klt" / "run2" / "run.json").read_text())
    assert r["status"] == "ok" and r["loops"] == 1 and r["reloc_first_good_after_s"] is not None
    meta = json.loads((bench["out"] / "meta.json").read_text())
    assert meta["seq"] == "MH_01_easy" and meta["reloc_seq"] == "MH_02_easy" and meta["ba_window"] == 3
    assert "| klt | 2/2 |" in (bench["out"] / "summary.md").read_text()


def test_a_crash_is_counted_not_fatal(bench):
    p = go(bench, "--runs", "2", "--frontends", "orb", mode="crash1")
    assert p.returncode == 0, p.stdout + p.stderr
    [c] = json.loads((bench["out"] / "summary.json").read_text())["combos"]
    assert c["ok"] == 1 and c["statuses"] == {"crash": 1, "ok": 1}


def test_refuses_an_earlier_batch(bench):
    assert go(bench, "--runs", "1", "--frontends", "klt").returncode == 0
    assert go(bench, "--runs", "1", "--frontends", "klt").returncode == 1


@pytest.mark.parametrize("args", [["--runs", "0"], ["--frontends", "mono"], ["--ba-window", "08"], ["--reloc-every", "x"],
                                  ["--seq", "a b"], ["--bogus"], ["--runs"]])
def test_usage_errors_exit_2(bench, args):
    assert go(bench, *args).returncode == 2


def test_missing_tool_exits_1(bench):
    (Path(bench["env"]["LOOP_BUILD"]) / "reloc_run").unlink()
    assert go(bench, "--runs", "1").returncode == 1

"""scripts/baseline_eval_traj.sh runs the step-1 characterisation end to end
and prints the Markdown that goes into docs/baseline.md. Here it runs on a
synthetic ground truth so the test needs no dataset.
"""
import re
import sys

from conftest import SCRIPTS, helix, run, write_euroc_gt


def test_prints_all_cases_with_expected_values(tmp_path):
    stamps, xyz, quat = helix(n=2000)
    gt = write_euroc_gt(tmp_path / "data.csv", stamps, xyz, quat)
    r = run(["bash", SCRIPTS / "baseline_eval_traj.sh", gt, tmp_path / "work"],
            env={"PYTHON": sys.executable}, timeout=600)
    assert r.returncode == 0, r.stderr
    out = r.stdout
    seeds = re.findall(r"\| B\. σ=5 cm 每軸，seed (\d) \| se3 \| ([0-9.]+) \|", out)
    assert [s for s, _ in seeds] == [str(i) for i in range(10)]
    assert all(abs(float(v) - 0.0866) < 0.003 for _, v in seeds), seeds
    assert "檔案逐 byte 相同：yes" in out
    sim3 = re.search(r"\| C\. .*\| sim3 \| ([0-9.]+) \| 對齊比例 ([0-9.]+)", out)
    assert sim3 and float(sim3.group(1)) < 1e-3 and float(sim3.group(2)) == 0.5
    se3 = re.search(r"\| C\. .*\| se3 \| ([0-9.]+) \|", out)
    assert se3 and float(se3.group(1)) > 0.5
    assert re.search(r"中位數 0\.08\d+ m", out)


def test_missing_ground_truth_fails(tmp_path):
    r = run(["bash", SCRIPTS / "baseline_eval_traj.sh", tmp_path / "nope.csv"],
            env={"PYTHON": sys.executable})
    assert r.returncode == 1
    assert "fetch_euroc.sh" in r.stderr

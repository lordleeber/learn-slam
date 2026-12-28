"""Spec for tools/compare_vo.py (ROADMAP step-13: what local BA changes).

Two batches of scripts/run_vo_euroc.sh that differ only in --ba-window are
paired run by run (same sequence, front end and seed, so the same RANSAC
draws until the trajectories part): for each pair the ATE before and after
and their ratio, the tracking (lost frames, coverage) and the cost per
frame (median and mean ms); per (sequence, front end) the medians, how many
pairs improved, and whether both batches had the same front-end settings.
"""
import json
import sys

import pytest

from conftest import TOOLS, run


def batch(root, name, ba, ates, ms_mean=(5.0,), lost=0, frontends=("klt",), extra_meta=None):
    d = root / name
    d.mkdir()
    meta = {"runs": len(ates), "seqs": "MH_01_easy", "frontends": " ".join(frontends), "ba_window": ba}
    meta.update(extra_meta or {})
    (d / "meta.json").write_text(json.dumps(meta))
    for fe in frontends:
        for i, a in enumerate(ates, 1):
            r = d / "MH_01_easy" / fe / f"run{i}"
            r.mkdir(parents=True)
            rec = {"seq": "MH_01_easy", "frontend": fe, "run": i, "seed": i, "status": "ok", "frames": 100,
                   "written_poses": 100, "lost": lost, "ate_rmse_m": a, "rpe_rmse_m": a / 4, "keyframes": 10,
                   "ms_per_frame_median": 5.0, "ms_per_frame_mean": ms_mean[(i - 1) % len(ms_mean)],
                   "ba_window": ba, "ba_runs": 9 if ba else 0}
            (r / "run.json").write_text(json.dumps(rec))
    return d


def tool(*args):
    return run([sys.executable, TOOLS / "compare_vo.py", *map(str, args)])


def test_pairs_runs_by_seed_and_reports_the_change(tmp_path):
    b = batch(tmp_path, "off", 0, [0.10, 0.20, 0.30])
    t = batch(tmp_path, "on", 3, [0.05, 0.05, 0.40], ms_mean=(9.0,))
    p = tool("--base", b, "--test", t, "--out-dir", tmp_path / "cmp")
    assert p.returncode == 0, p.stderr
    r = json.loads((tmp_path / "cmp" / "compare.json").read_text())
    [c] = r["combos"]
    assert c["frontend"] == "klt" and c["pairs"] == 3 and c["improved"] == 2
    assert [x["seed"] for x in c["runs"]] == [1, 2, 3]
    assert [round(x["ate_ratio"], 6) for x in c["runs"]] == [0.5, 0.25, round(0.40 / 0.30, 6)]
    assert c["ate_base_m"]["median"] == 0.20 and c["ate_test_m"]["median"] == 0.05
    assert abs(c["ate_ratio"]["median"] - 0.5) < 1e-12
    assert c["ms_mean_base"]["median"] == 5.0 and c["ms_mean_test"]["median"] == 9.0
    assert c["lost_base"] == 0 and c["lost_test"] == 0 and c["same_settings"] is True
    assert r["base_ba_window"] == 0 and r["test_ba_window"] == 3
    md = (tmp_path / "cmp" / "compare.md").read_text()
    assert "| MH_01_easy | klt |" in md and "2 / 3" in md


def test_settings_that_differ_beyond_the_ba_window_are_flagged(tmp_path):
    b = batch(tmp_path, "off", 0, [0.1], extra_meta={"runs": 1, "timeout_s": 900})
    t = batch(tmp_path, "on", 3, [0.1], extra_meta={"runs": 1, "timeout_s": 600})
    p = tool("--base", b, "--test", t, "--out-dir", tmp_path / "cmp")
    assert p.returncode == 0
    r = json.loads((tmp_path / "cmp" / "compare.json").read_text())
    assert r["combos"][0]["same_settings"] is False and r["settings_differ"] == ["timeout_s"]


def test_a_run_without_ate_is_counted_not_paired(tmp_path):
    b = batch(tmp_path, "off", 0, [0.1, 0.2])
    t = batch(tmp_path, "on", 3, [0.05, 0.1])
    rj = t / "MH_01_easy" / "klt" / "run2" / "run.json"
    rec = json.loads(rj.read_text())
    rec["status"], rec["ate_rmse_m"] = "crash", None
    rj.write_text(json.dumps(rec))
    assert tool("--base", b, "--test", t, "--out-dir", tmp_path / "cmp").returncode == 0
    r = json.loads((tmp_path / "cmp" / "compare.json").read_text())
    [c] = r["combos"]
    assert c["pairs"] == 1 and c["unpaired"] == 1 and c["failed_test"] == 1


def test_missing_batch_exits_3(tmp_path):
    b = batch(tmp_path, "off", 0, [0.1])
    assert tool("--base", b, "--test", tmp_path / "nope", "--out-dir", tmp_path / "cmp").returncode == 3


def test_usage_error_exits_2(tmp_path):
    assert tool("--base", tmp_path).returncode == 2


def test_a_cap_only_difference_is_still_the_same_settings(tmp_path):
    # review of step-13: ba_max_frames is a BA setting too, and a batch from
    # before step-13 (no ba_* keys) is BA off
    b = batch(tmp_path, "off", 0, [0.1])
    meta = json.loads((b / "meta.json").read_text())
    del meta["ba_window"]
    (b / "meta.json").write_text(json.dumps(meta))
    t = batch(tmp_path, "on", 3, [0.05], extra_meta={"ba_max_frames": 30})
    assert tool("--base", b, "--test", t, "--out-dir", tmp_path / "cmp").returncode == 0
    r = json.loads((tmp_path / "cmp" / "compare.json").read_text())
    assert r["settings_differ"] == [] and r["combos"][0]["same_settings"] is True
    assert r["base_ba_window"] == 0 and r["test_ba_max_frames"] == 30 and r["base_ba_max_frames"] == 0


def test_a_base_ate_of_zero_gives_no_ratio(tmp_path):
    b = batch(tmp_path, "off", 0, [0.0, 0.2])
    t = batch(tmp_path, "on", 3, [0.05, 0.1])
    assert tool("--base", b, "--test", t, "--out-dir", tmp_path / "cmp").returncode == 0
    [c] = json.loads((tmp_path / "cmp" / "compare.json").read_text())["combos"]
    assert c["pairs"] == 2 and c["runs"][0]["ate_ratio"] is None and c["improved"] == 1
    assert c["ate_ratio"]["median"] == 0.5

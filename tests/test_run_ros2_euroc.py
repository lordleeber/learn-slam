"""Spec for scripts/run_ros2_euroc.sh, the node in ros2/learn_slam_orbslam3
and tools/odom_recorder.py (ROADMAP step-3), run end to end with the FAKE
engine (fake_slam_node: same node, scripted SLAM) on a small fake EuRoC
sequence that goes through the real pipeline (ROS 1 bag ->
convert_euroc_bag.sh -> ros2 bag play -> node -> recorder).

From the ROADMAP: bag play + SLAM + recorder, self-terminating (rule 8);
measured at an INDEPENDENT subscriber (rule 4): count, rate, stamp
monotonicity; an incompatible-QoS recorder gets 0 messages (G5).
From ORB-SLAM3 v1.0's EuRoC examples (not from our node):
- frame k >= 1 gets the IMU samples with t in (t(k-1), t(k)], frame 1 also
  the last sample <= t(0), frame 0 none (stereo_inertial_euroc.cc 111-176);
- stereo frames are a left and a right image of the same stamp;
- Track* returns T_c_w; the odometry must carry T_w_c (camera modes) or
  T_w_b (inertial modes) - fake_engine.cpp documents the poses it returns.
Needs the ROS 2 archive (scripts/setup_third_party.sh ros2); skipped without.
"""
import json
import os
import shutil
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import REPO, SCRIPTS, run
from test_convert_euroc_bag import T0, write_asl, write_ros1_bag
from test_euroc_cam_gt import write_sensor_yaml

SCRIPT = SCRIPTS / "run_ros2_euroc.sh"
ROS = REPO / "third_party" / "opt" / "ros2" / "setup.bash"
pytestmark = pytest.mark.skipif(not ROS.exists(), reason="ROS 2 archive not installed")
N_IMG, N_IMU = 40, 405          # 2 s of cameras at 20 Hz, IMU at 200 Hz (paths > 1 m for RPE)

# fake_engine.cpp's poses, as a function of s = t - t(first frame)
def T_w_c(s):
    T = np.eye(4)
    T[:3, :3] = Rotation.from_rotvec([0, 0, 0.1 * s]).as_matrix()
    T[:3, 3] = [s, 0.5 * np.sin(s), 0.1]
    return T


T_C_B = np.eye(4)
T_C_B[:3, :3] = Rotation.from_rotvec([np.pi / 2, 0, 0]).as_matrix()
T_C_B[:3, 3] = [0.1, 0.2, 0.3]


@pytest.fixture(scope="module")
def nodes(tmp_path_factory):
    b = tmp_path_factory.mktemp("build")
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return b


@pytest.fixture(scope="module")
def euroc(tmp_path_factory):
    """MH_01_easy-shaped fake: ASL with ground truth that matches the fake
    engine (so ATE is ~0 when frames are handled right), and its ROS 2 bag."""
    root = tmp_path_factory.mktemp("euroc")
    seq = root / "euroc" / "MH_01_easy"
    mav0 = seq / "mav0"
    cam_t, imu_t = write_asl(mav0, n_img=N_IMG, n_imu=N_IMU)
    # ground truth = fake engine's T_w_b at the IMU stamps; cam0 extrinsic
    # T_B_C0 = inv(T_C_B), so the cam0 ground truth is the fake's T_w_c
    gt = mav0 / "state_groundtruth_estimate0"
    gt.mkdir()
    with open(gt / "data.csv", "w") as f:
        f.write("#timestamp,p_x,p_y,p_z,q_w,q_x,q_y,q_z,v_x,v_y,v_z,bw_x,bw_y,bw_z,ba_x,ba_y,ba_z\n")
        for t in imu_t:
            T = T_w_c((t - cam_t[0]) / 1e9) @ T_C_B
            q = Rotation.from_matrix(T[:3, :3]).as_quat()   # x y z w
            f.write(f"{t},{T[0,3]:.12f},{T[1,3]:.12f},{T[2,3]:.12f},"
                    f"{q[3]:.12f},{q[0]:.12f},{q[1]:.12f},{q[2]:.12f},0,0,0,0,0,0,0,0,0\n")
    write_sensor_yaml(gt / "sensor.yaml", np.eye(4))
    write_sensor_yaml(mav0 / "cam0" / "sensor.yaml", np.linalg.inv(T_C_B))
    write_sensor_yaml(mav0 / "cam1" / "sensor.yaml", np.linalg.inv(T_C_B))
    bag = write_ros1_bag(root / "MH_01_easy.bag", mav0)
    import hashlib
    import zipfile
    (root / "euroc" / "_archives").mkdir()
    arch = root / "euroc" / "_archives" / "machine_hall.zip"
    with zipfile.ZipFile(arch, "w", zipfile.ZIP_STORED) as z:
        z.write(bag, "machine_hall/MH_01_easy/MH_01_easy.bag")
    sums = root / "euroc.sha256"
    sums.write_text(f"{hashlib.sha256(arch.read_bytes()).hexdigest()}  machine_hall.zip\n")
    env = {"EUROC_DIR": str(root / "euroc"), "EUROC_SHA256_FILE": str(sums)}
    r = run(["bash", SCRIPTS / "convert_euroc_bag.sh", "MH_01_easy"], env=env, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    # a fake ORB-SLAM3 tree: only the vocabulary and settings paths are needed
    orb = root / "orbslam3"
    (orb / "Vocabulary").mkdir(parents=True)
    (orb / "Vocabulary" / "ORBvoc.txt").write_text("fake\n")
    for d in ("Monocular", "Stereo", "Monocular-Inertial", "Stereo-Inertial"):
        (orb / "Examples" / d).mkdir(parents=True)
        (orb / "Examples" / d / "EuRoC.yaml").write_text("%YAML:1.0\n")
    return {"root": root, "env": dict(env, ORBSLAM3_DIR=str(orb)), "cam_t": cam_t,
            "imu_t": imu_t, "mav0": mav0}


def run_batch(nodes, euroc, tmp_path, *args, extra_env=None, timeout=600):
    out = tmp_path / "out"
    log = tmp_path / "engine.jsonl"
    env = dict(euroc["env"], LEARN_SLAM_FAKE_ENGINE_LOG=str(log), **(extra_env or {}))
    r = run(["bash", SCRIPT, "--node", nodes / "fake_slam_node", "--seqs", "MH_01_easy",
             "--runs", "1", "--idle-exit", "2", "--out", out, *args], env=env, timeout=timeout)
    calls = [json.loads(l) for l in log.read_text().splitlines()] if log.exists() else []
    return r, out, calls


def run_json(out, mode, i=1):
    return json.loads((out / "MH_01_easy" / mode / f"run{i}" / "run.json").read_text())


def expected_windows(cam_t, imu_t):
    """ORB-SLAM3's example rule, written from stereo_inertial_euroc.cc."""
    first = 0
    while imu_t[first] <= cam_t[0]:
        first += 1
    first -= 1
    out = []
    for k, tf in enumerate(cam_t):
        w = []
        if k > 0:
            while first < len(imu_t) and imu_t[first] <= tf:
                w.append(imu_t[first])
                first += 1
        out.append(w)
    return out


def test_stereo_inertial_end_to_end_at_the_subscriber(nodes, euroc, tmp_path):
    r, out, calls = run_batch(nodes, euroc, tmp_path, "--modes", "stereo_inertial")
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    rec = run_json(out, "stereo_inertial")
    assert rec["status"] == "ok", rec
    assert rec["frames_bag"] == N_IMG
    assert rec["node"]["rx_cam0"] == N_IMG and rec["node"]["rx_cam1"] == N_IMG
    assert rec["node"]["frames_processed"] == N_IMG
    # fake: frames 0, 1 not initialised -> no odometry for them, the rest all arrive
    assert rec["node"]["odom_published"] == N_IMG - 2
    assert rec["subscriber"]["received"] == N_IMG - 2
    assert rec["subscriber"]["coverage"] == pytest.approx((N_IMG - 2) / N_IMG)
    assert rec["subscriber"]["stamps_monotonic"] is True
    assert rec["subscriber"]["latency_ms"]["median"] >= 0
    assert rec["subscriber"]["child_frame_id"] == ["imu0"]
    # stereo: every call got a left AND a right image (fake images are 6 rows)
    assert len(calls) == N_IMG and all(c["left_rows"] == 6 and c["right_rows"] == 6 for c in calls)
    # IMU windows exactly as ORB-SLAM3's example builds them
    want = expected_windows(euroc["cam_t"], euroc["imu_t"])
    got = [[round(t * 1e9) for t in c["imu"]] for c in calls]
    assert [len(w) for w in got] == [len(w) for w in want]
    for g, w in zip(got, want):
        assert all(abs(a - b) < 300 for a, b in zip(g, w))   # double seconds round trip
    # T_w_b reached the subscriber: ATE against the body ground truth ~ 0
    assert rec["online"]["ate_rmse_m"] < 1e-6
    assert rec["final"]["ate_rmse_m"] < 1e-6
    # nothing left running (rule 8)
    assert "pgrep: no process left behind" in r.stdout


def test_mono_publishes_T_w_c_not_T_c_w(nodes, euroc, tmp_path):
    r, out, calls = run_batch(nodes, euroc, tmp_path, "--modes", "mono")
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    rec = run_json(out, "mono")
    assert rec["status"] == "ok"
    assert rec["subscriber"]["child_frame_id"] == ["cam0"]
    assert all(c["right_rows"] == 0 and c["imu"] == [] for c in calls)
    # against cam0 ground truth (= fake T_w_c): Sim(3) ATE ~ 0 only if the
    # node inverted T_c_w (T_c_w differs from T_w_c by more than any Sim(3))
    assert rec["online"]["ate_rmse_m"] < 1e-6, rec["online"]


def test_lost_frames_are_not_published(nodes, euroc, tmp_path):
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono",
                          extra_env={"LEARN_SLAM_FAKE_LOST": "5,6,7"})
    assert r.returncode == 0, r.stderr[-3000:]
    rec = run_json(out, "mono")
    assert rec["node"]["states"] == {"1": 2, "2": N_IMG - 5, "4": 3}
    assert rec["subscriber"]["received"] == N_IMG - 5


def test_map_change_is_recorded_and_last_segment_evaluated(nodes, euroc, tmp_path):
    # fake engine: frames before index 10 are in an "old" world frame shifted
    # by 1 m in x (ORB-SLAM3 before IMU initialisation), map_changed is true
    # at frame 10; the saved trajectory is all in the final frame
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "stereo_inertial",
                          extra_env={"LEARN_SLAM_FAKE_MAP_CHANGE": "10"})
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    rec = run_json(out, "stereo_inertial")
    assert rec["node"]["map_changes"] == [{"frame": 10, "stamp_ns": euroc["cam_t"][10]}]
    assert rec["subscriber"]["jumps"]["count"] == 1
    assert rec["subscriber"]["jumps"]["unmarked"] == 0    # the jump is at the mark
    assert rec["subscriber"]["last_segment"]["n"] == N_IMG - 10
    assert rec["online"]["ate_rmse_m"] > 0.1            # the whole stream: jump included
    assert rec["online_last_segment"]["ate_rmse_m"] < 1e-6
    assert rec["final"]["ate_rmse_m"] < 1e-6


def test_incompatible_qos_recorder_receives_nothing(nodes, euroc, tmp_path):
    # G5: the node offers VOLATILE; a TRANSIENT_LOCAL subscription cannot match
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono", "--qos-mismatch")
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    rec = run_json(out, "mono")
    assert rec["status"] == "no_odometry"
    assert rec["node"]["odom_published"] == N_IMG - 2       # the node did publish
    assert rec["subscriber"]["received"] == 0                # ... and nobody got it
    assert rec["recorder"]["incompatible_qos_events"] >= 1
    assert rec["recorder"]["qos"]["durability"] == "transient_local"


def test_hanging_node_is_killed_and_reported(nodes, euroc, tmp_path):
    # idle exit off -> the node never ends by itself; the per-run timeout
    # must kill its process group and the batch must still finish cleanly
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono", "--timeout", "20",
                          "--idle-exit", "0")
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    assert run_json(out, "mono")["status"] == "timeout"
    assert "pgrep: no process left behind" in r.stdout


def test_unrelated_process_naming_the_out_dir_is_not_a_leftover(nodes, euroc, tmp_path):
    # Seen in step-3: the leftover check matched ANY process whose command
    # line names the output directory, e.g. a shell that tails a log in it,
    # and failed a clean batch. Only this batch's own programs count.
    watcher = subprocess.Popen(["bash", "-c", f"sleep 120; true watching {tmp_path / 'out'}/MH_01_easy"])
    try:
        r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono")
    finally:
        watcher.kill()
        watcher.wait()
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    assert "pgrep: no process left behind" in r.stdout


def test_summary_compares_with_step2_baseline(nodes, euroc, tmp_path):
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "stereo_inertial")
    assert r.returncode == 0
    s = json.loads((out / "summary.json").read_text())
    c = s["combos"][0]
    assert (c["seq"], c["mode"]) == ("MH_01_easy", "stereo_inertial")
    assert c["step2"]["ate_rmse_m"]["median"] == pytest.approx(0.0427, abs=5e-5)
    assert set(c["online"]["ate_rmse_m"]) == {"median", "min", "max"}
    assert c["verdict"] in ("consistent", "not_consistent")
    assert set(c["jumps_unmarked"]) == {"median", "min", "max"}
    assert "| MH_01_easy | stereo_inertial |" in (out / "summary.md").read_text()


def test_refuses_a_second_batch_in_the_same_out(nodes, euroc, tmp_path):
    r, out, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono")
    assert r.returncode == 0
    r2, _, _ = run_batch(nodes, euroc, tmp_path, "--modes", "mono")
    assert r2.returncode == 1 and "earlier batch" in r2.stderr


def test_usage_errors():
    r = run(["bash", SCRIPT, "--modes", "rgbd"])
    assert r.returncode == 2
    r = run(["bash", SCRIPT, "--runs", "0"])
    assert r.returncode == 2


def test_script_is_strict_and_self_terminating():
    text = SCRIPT.read_text()
    assert "set -euo pipefail" in text
    assert "setsid" in text and '-- "-$g"' in text and "pgrep" in text


# ---- review findings (step-3 self-review) ----------------------------------------

def test_a_broken_stats_file_does_not_stop_the_batch(nodes, euroc, tmp_path):
    # Review: evaluate_one parsed node_stats.json and odom.csv unguarded under
    # set -e, so one run whose node was killed mid-write stopped the whole
    # ~105-minute batch with no summary. A broken file is data: that run is
    # eval_failed and the batch goes on.
    wrapper = tmp_path / "fake_slam_node"   # same name: the leftover check knows it
    wrapper.write_text(f"""#!/bin/bash
"{nodes / 'fake_slam_node'}" "$@"; rc=$?
for a in "$@"; do
  case $a in stats_file:=*) f=${{a#stats_file:=}}; head -c 20 "$f" > "$f.cut" && mv "$f.cut" "$f" ;; esac
done
exit $rc
""")
    wrapper.chmod(0o755)
    out = tmp_path / "out"
    r = run(["bash", SCRIPT, "--node", wrapper, "--seqs", "MH_01_easy", "--runs", "1",
             "--idle-exit", "2", "--out", out, "--modes", "mono stereo"], env=euroc["env"], timeout=600)
    assert r.returncode == 0, r.stdout[-4000:] + r.stderr[-4000:]
    for m in ("mono", "stereo"):
        assert run_json(out, m)["status"] == "eval_failed"
    assert (out / "summary.json").is_file()


def test_leftover_check_takes_the_out_dir_literally(nodes, euroc, tmp_path):
    # Review: $OUT went into the pgrep regex unescaped; with "run+qos" the
    # '+' is a quantifier and a node still running there was not seen.
    out = tmp_path / "run+qos"
    stray = tmp_path / "bin" / "fake_slam_node"
    stray.parent.mkdir()
    stray.write_text("#!/bin/bash\nsleep 300\n")
    stray.chmod(0o755)
    p = subprocess.Popen([stray, f"{out}/MH_01_easy/mono/run9/"], start_new_session=True)
    try:
        r = run(["bash", SCRIPT, "--node", nodes / "fake_slam_node", "--seqs", "MH_01_easy",
                 "--runs", "1", "--idle-exit", "2", "--out", out, "--modes", "mono"],
                env=euroc["env"], timeout=600)
    finally:
        os.killpg(p.pid, 9)
        p.wait()
    assert r.returncode == 1, r.stdout[-3000:] + r.stderr[-3000:]
    assert "processes left behind" in r.stderr


def test_timed_out_node_gets_time_to_save():
    # Review: after --timeout the node got SIGINT and kill_group's 10 s
    # before SIGKILL; ORB-SLAM3's Shutdown + two trajectory files on a big
    # map can take longer. The node's INT gets its own, longer grace.
    text = SCRIPT.read_text()
    assert 'kill_group "$node_pg" INT "$NODE_SAVE_GRACE"' in text
    assert "NODE_SAVE_GRACE=60" in text


def test_fake_only_build_ignores_a_cached_orbslam3_dir(tmp_path):
    # Review: --fake-only only stopped passing ORBSLAM3_DIR; a build folder
    # that once had a full build kept it in CMakeCache and built (and
    # failed to link) orbslam3_node again.
    b = tmp_path / "build"
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    cache = b / "CMakeCache.txt"
    cache.write_text(cache.read_text().replace("ORBSLAM3_DIR:PATH=", f"ORBSLAM3_DIR:PATH={tmp_path}/gone"))
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    assert not (b / "orbslam3_node").exists()


def test_an_engine_exception_is_reported_not_an_abort(nodes, euroc, tmp_path):
    # Review (step-20): an exception from engine->track on the worker thread
    # called std::terminate: no stats file, no f_traj.txt, a bare node_failed.
    r, out, calls = run_batch(nodes, euroc, tmp_path, "--modes", "mono",
                              extra_env={"LEARN_SLAM_FAKE_THROW": "5"})
    assert r.returncode == 0, r.stderr[-3000:]
    rec = run_json(out, "mono")
    assert rec["status"] == "node_failed"            # the node exits 1
    assert "fake engine: throw at frame 5" in rec["node"]["engine_error"]
    assert rec["node"]["frames_processed"] == 5      # frames 0-4, not the one that threw
    assert len(calls) == 6


def test_a_stale_openvins_node_is_removed(tmp_path):
    # Review (step-20): without OpenVINS the build skipped openvins_node but
    # left an old one, linked to a library that is gone, for SLAM_NODE to run.
    b = tmp_path / "build"
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    (b / "openvins_node").write_text("#!/bin/sh\nexit 0\n")
    (b / "openvins_node").chmod(0o755)
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    assert not (b / "openvins_node").exists()

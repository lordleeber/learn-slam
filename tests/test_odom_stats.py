"""Spec for tools/odom_stats.py (ROADMAP step-3 acceptance, measured at the
SUBSCRIBER, rule 4):
- count of odometry messages received vs image frames in the bag (>= 95 %),
- receive rate, and monotonicity of header.stamp (strictly increasing; a
  repeated or older stamp is counted, not hidden),
- latency per message = receive time of the odometry - receive time of the
  cam0 image with the same header.stamp, both taken in the same process
  (tools/odom_recorder.py), so the clocks agree;
- a TUM file of the received poses for tools/eval_traj.py, stamps printed
  from the integer nanoseconds (no float round trip).
CSV columns written by the recorder:
  odom.csv:   stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id
  images.csv: stamp_ns,recv_ns
"""
import json

import pytest

from conftest import REPO, run_tool

HDR = "stamp_ns,recv_ns,x,y,z,qx,qy,qz,qw,frame_id,child_frame_id\n"
T0 = 1403636579763555500


def write_odom(path, rows):
    with open(path, "w") as f:
        f.write(HDR)
        for st, rv, x in rows:
            f.write(f"{st},{rv},{x},0,0,0,0,0,1,orbslam3_world,imu0\n")


def write_images(path, rows):
    with open(path, "w") as f:
        f.write("stamp_ns,recv_ns\n")
        for st, rv in rows:
            f.write(f"{st},{rv}\n")


def stats(tmp_path, *extra):
    out = tmp_path / "s.json"
    r = run_tool("odom_stats.py", "--odom-csv", tmp_path / "odom.csv", "--json", out, *extra)
    return r, (json.loads(out.read_text()) if out.exists() else None)


def test_counts_rate_monotonic_latency_and_tum(tmp_path):
    n = 20
    stamps = [T0 + i * 50_000_000 for i in range(n)]
    img = [(s, 10**18 + i * 50_000_000) for i, s in enumerate(stamps)]
    od = [(s, rv + 30_000_000 + (i % 2) * 10_000_000, float(i))
          for i, (s, rv) in enumerate(img) if i >= 2]   # first 2 frames: no pose
    write_odom(tmp_path / "odom.csv", od)
    write_images(tmp_path / "images.csv", img)
    tum = tmp_path / "online.tum"
    r, d = stats(tmp_path, "--images-csv", tmp_path / "images.csv", "--frames", str(n),
                 "--tum", tum)
    assert r.returncode == 0, r.stdout + r.stderr
    assert d["received"] == 18 and d["frames"] == 20
    assert d["coverage"] == pytest.approx(0.9)
    assert d["stamps_monotonic"] is True and d["non_increasing"] == 0
    assert d["rate_hz"] == pytest.approx(20.0, rel=0.02)
    assert d["latency_ms"]["median"] == pytest.approx(35.0)
    assert d["latency_ms"]["min"] == pytest.approx(30.0)
    assert d["latency_ms"]["max"] == pytest.approx(40.0)
    assert d["latency_matched"] == 18
    lines = tum.read_text().splitlines()
    assert len(lines) == 18
    assert lines[0].split()[0] == "1403636579.863555500"   # exact ns, 9 decimals
    assert lines[0].split()[1:] == ["2.0", "0", "0", "0", "0", "0", "1"]
    assert d["child_frame_id"] == ["imu0"] and d["frame_id"] == ["orbslam3_world"]


def test_repeated_and_older_stamps_are_counted(tmp_path):
    rows = [(T0, 1, 0.0), (T0 + 50, 2, 0.0), (T0 + 50, 3, 0.0), (T0 + 10, 4, 0.0)]
    write_odom(tmp_path / "odom.csv", rows)
    r, d = stats(tmp_path, "--frames", "4")
    assert r.returncode == 0
    assert d["stamps_monotonic"] is False
    assert d["non_increasing"] == 2


def test_empty_recording_gives_zero_not_an_error(tmp_path):
    # the QoS-mismatch run (acceptance: 0 received) must still be summarised
    write_odom(tmp_path / "odom.csv", [])
    r, d = stats(tmp_path, "--frames", "40")
    assert r.returncode == 0, r.stderr
    assert d["received"] == 0 and d["coverage"] == 0.0
    assert d["rate_hz"] is None and d["latency_ms"] is None


def test_missing_csv_is_input_error(tmp_path):
    r, d = stats(tmp_path, "--frames", "4")
    assert r.returncode == 2 and d is None
    assert "odom.csv" in r.stderr and "not found" in r.stderr


def test_jumps_and_segments_split_at_map_changes(tmp_path):
    # ORB-SLAM3 re-defines its world frame (IMU initialisation, loop closure):
    # the stream then jumps. The subscriber side sees the jumps on its own;
    # the node reports when the map changed (map id, big-change and scaled-rotation counters, patches/orbslam3/0005) so the
    # stream can be cut into segments that each live in one world frame.
    rows = []
    for i in range(30):
        x = 0.05 * i + (2.0 if i < 10 else 0.0) + (1.0 if i >= 20 else 0.0)
        rows.append((T0 + i * 50_000_000, 10**18 + i * 50_000_000, x))
    write_odom(tmp_path / "odom.csv", rows)
    last = tmp_path / "last.tum"
    r, d = stats(tmp_path, "--frames", "30", "--jump-m", "0.5",
                 "--split-at-ns", str(T0 + 10 * 50_000_000), str(T0 + 20 * 50_000_000),
                 "--tum-last-segment", last)
    assert r.returncode == 0, r.stderr
    assert d["jumps"]["count"] == 2
    assert [j["stamp_ns"] for j in d["jumps"]["list"]] == [T0 + 10 * 50_000_000, T0 + 20 * 50_000_000]
    assert d["jumps"]["max_step_m"] == pytest.approx(1.95)
    assert [s["n"] for s in d["segments"]] == [10, 10, 10]
    assert d["last_segment"]["n"] == 10
    assert d["last_segment"]["fraction"] == pytest.approx(1 / 3)
    assert len(last.read_text().splitlines()) == 10
    assert last.read_text().splitlines()[0].split()[0] == "1403636580.763555500"


def test_each_jump_says_how_long_after_the_last_map_change(tmp_path):
    # Measured on MH_01 mono_inertial (step-3): the stream can jump some frames
    # AFTER the node marked the world-frame change (a 7.2 m jump 20 frames
    # after the mark), and some jumps have no mark at all. So each jump says
    # how long after the latest mark at or before it it came (null: no mark
    # yet), and the jumps with no mark in the --marked-within-s before them
    # (default 2 s) are counted: the marks' coverage, measured.
    rows = []
    for i in range(60):
        x = 0.05 * i + (1.0 if i >= 3 else 0.0) + (1.0 if i >= 10 else 0.0) + (1.0 if i >= 55 else 0.0)
        rows.append((T0 + i * 50_000_000, 10**18 + i * 50_000_000, x))
    write_odom(tmp_path / "odom.csv", rows)
    r, d = stats(tmp_path, "--frames", "60", "--split-at-ns", str(T0 + 8 * 50_000_000))
    assert r.returncode == 0, r.stderr
    j = d["jumps"]
    assert [x["stamp_ns"] for x in j["list"]] == [T0 + 3 * 50_000_000, T0 + 10 * 50_000_000, T0 + 55 * 50_000_000]
    assert j["list"][0]["since_change_s"] is None
    assert j["list"][1]["since_change_s"] == pytest.approx(0.1)
    assert j["list"][2]["since_change_s"] == pytest.approx(2.35)
    assert j["marked_within_s"] == 2.0
    assert j["unmarked"] == 2
    r, d = stats(tmp_path, "--frames", "60", "--split-at-ns", str(T0 + 8 * 50_000_000), "--marked-within-s", "3")
    assert d["jumps"]["unmarked"] == 1


def test_split_at_jumps_keeps_late_switching_frames_out_of_the_last_segment(tmp_path):
    # Measured on MH_01 (step-3): after ORB-SLAM3 moved its world frame the
    # stream kept the old frame for 1-14 more frames, then jumped (8 m). The
    # last segment cut at the mark alone then holds those old-frame poses and
    # its ATE is 0.60 m against 0.05 m saved. A step > --jump-m cannot be
    # motion (EuRoC: < 0.1 m per frame), so --split-at-jumps cuts there too.
    rows = []
    for i in range(60):
        x = 0.05 * i + (8.0 if i >= 12 else 0.0)
        rows.append((T0 + i * 50_000_000, 10**18 + i * 50_000_000, x))
    write_odom(tmp_path / "odom.csv", rows)
    mark = str(T0 + 10 * 50_000_000)
    r, d = stats(tmp_path, "--frames", "60", "--split-at-ns", mark)
    assert [s["n"] for s in d["segments"]] == [10, 50]
    last = tmp_path / "last.tum"
    r, d = stats(tmp_path, "--frames", "60", "--split-at-ns", mark, "--split-at-jumps",
                 "--tum-last-segment", last)
    assert r.returncode == 0, r.stderr
    assert [s["n"] for s in d["segments"]] == [10, 2, 48]
    assert d["last_segment"] == {"from_ns": T0 + 12 * 50_000_000, "n": 48, "fraction": pytest.approx(0.8)}
    assert len(last.read_text().splitlines()) == 48
    assert d["jumps"]["list"][0]["since_change_s"] == pytest.approx(0.1)   # marks only


def test_a_cut_on_the_last_poses_does_not_empty_the_last_segment(tmp_path):
    # Review: a map change (or jump) on one of the last received poses left a
    # last segment of 0-1 poses, its evaluation failed silently. The last
    # segment is the last piece with at least --min-last-segment poses
    # (default 10, half a second of EuRoC); the poses after it are counted as skipped.
    rows = [(T0 + i * 50_000_000, 10**18 + i * 50_000_000, 0.05 * i) for i in range(60)]
    write_odom(tmp_path / "odom.csv", rows)
    r, d = stats(tmp_path, "--frames", "60", "--split-at-ns", str(T0 + 30 * 50_000_000), str(T0 + 59 * 50_000_000))
    assert r.returncode == 0, r.stderr
    assert d["last_segment"] == {"from_ns": T0 + 30 * 50_000_000, "n": 29, "fraction": pytest.approx(29 / 60),
                                 "skipped_tail": 1}


def test_a_cut_off_last_row_is_skipped_and_counted(tmp_path):
    # Review: the recorder killed mid-row leaves a short last line; float(None)
    # stopped odom_stats (and with it the batch).
    rows = [(T0 + i * 50_000_000, 10**18 + i * 50_000_000, 0.05 * i) for i in range(10)]
    write_odom(tmp_path / "odom.csv", rows)
    with open(tmp_path / "odom.csv", "a") as f:
        f.write(f"{T0 + 10 * 50_000_000},10000")
    r, d = stats(tmp_path, "--frames", "11")
    assert r.returncode == 0, r.stderr
    assert d["received"] == 10 and d["bad_rows"] == 1


def test_inspect_docstring_names_the_stamp_tolerance():
    # Review: the spec line for header.stamp read "within IMU_TOL = 1e-9 / STAMP_TOL_NS".
    doc = (REPO / "tools" / "inspect_euroc_bag.py").read_text().split('"""')[1]
    item = doc.split("header.stamp", 1)[1].split(";", 1)[0]
    assert "STAMP_TOL_NS = 128 ns" in item and "IMU_TOL" not in item


def test_latency_in_simulated_time_when_the_recorder_saw_the_clock(tmp_path):
    # step-16 (live Gazebo): the recorder also writes recv_sim_ns, the newest
    # /clock it had seen when the pose arrived; latency_sim_ms = recv_sim -
    # stamp (PX4 in lockstep lives on this clock, step-17). A row without it
    # (no /clock seen yet) is left out of that latency, not counted as 0.
    with open(tmp_path / "odom.csv", "w") as f:
        f.write(HDR.rstrip("\n") + ",recv_sim_ns\n")
        for i in range(10):
            st = 20_000_000_000 + i * 50_000_000
            sim = "" if i == 0 else str(st + 40_000_000 + i * 1_000_000)
            f.write(f"{st},{10**18 + i},{i},0,0,0,0,0,1,w,imu0,{sim}\n")
    r, s = stats(tmp_path, "--frames", "10")
    assert r.returncode == 0, r.stderr
    assert s["received"] == 10
    assert s["latency_sim_matched"] == 9
    assert s["latency_sim_ms"]["min"] == pytest.approx(41.0)
    assert s["latency_sim_ms"]["max"] == pytest.approx(49.0)
    assert s["latency_sim_ms"]["median"] == pytest.approx(45.0)


def test_no_sim_clock_column_means_no_sim_latency(tmp_path):
    write_odom(tmp_path / "odom.csv", [(T0, 10**18, 0.0)])
    r, s = stats(tmp_path, "--frames", "1")
    assert r.returncode == 0 and s["latency_sim_ms"] is None and s["latency_sim_matched"] == 0

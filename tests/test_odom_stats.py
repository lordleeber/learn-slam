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

from conftest import run_tool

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
    # the node reports when the map changed (the map id and change counter, patches/orbslam3/0005) so the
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

"""Spec for scripts/convert_euroc_bag.sh and tools/inspect_euroc_bag.py
(ROADMAP step-3, G4).

From the ROADMAP: EuRoC ships ROS 1 bags; convert them to ROS 2 with
rosbags-convert and RECORD whether topic names, message types and
timestamps survive (G4). From EuRoC itself (the room zip of the ETH
Research Collection lists <room>/<SEQ>/<SEQ>.bag next to <SEQ>.zip; the ASL
folders hold the same data, one row per message, stamped in ns):
- /cam0/image_raw, /cam1/image_raw: sensor_msgs/Image, mono8, one per row of
  mav0/cam{0,1}/data.csv, header.stamp == that row's timestamp;
- /imu0: sensor_msgs/Imu, one per row of mav0/imu0/data.csv, same stamps;
- the bag's own (receive) time is a little later than header.stamp.
In ROS 2 Jazzy the types are sensor_msgs/msg/Image and sensor_msgs/msg/Imu
and std_msgs/Header has no `seq` any more.

The ROS 1 bag in these tests is written with rosbags' own rosbag1 writer
from ASL-shaped fake data, so the checks are against the ASL files, not
against our converter.
"""
import hashlib
import json
import zipfile
from pathlib import Path

import numpy as np
import pytest

from conftest import SCRIPTS, TOOLS, run, run_tool

SCRIPT = SCRIPTS / "convert_euroc_bag.sh"
T0 = 1403636579763555584
W, H = 8, 6


def write_asl(mav0, n_img=4, n_imu=40):
    """ASL-like mav0 with real (tiny) PNGs; returns (cam stamps, imu stamps)."""
    from PIL import Image
    cam_t = [T0 + i * 50_000_000 for i in range(n_img)]
    imu_t = [T0 - 5_000_000 + i * 5_000_000 for i in range(n_imu)]
    for c, cam in enumerate(("cam0", "cam1")):
        d = mav0 / cam / "data"
        d.mkdir(parents=True)
        with open(mav0 / cam / "data.csv", "w") as f:
            f.write("#timestamp [ns],filename\n")
            for i, t in enumerate(cam_t):
                f.write(f"{t},{t}.png\n")
                px = ((np.arange(W * H).reshape(H, W) + 7 * i + 50 * c) % 256).astype(np.uint8)
                Image.fromarray(px, mode="L").save(d / f"{t}.png")
    (mav0 / "imu0").mkdir()
    with open(mav0 / "imu0" / "data.csv", "w") as f:
        f.write("#timestamp [ns],w_RS_S_x [rad s^-1],w_RS_S_y [rad s^-1],w_RS_S_z [rad s^-1],"
                "a_RS_S_x [m s^-2],a_RS_S_y [m s^-2],a_RS_S_z [m s^-2]\n")
        for i, t in enumerate(imu_t):
            f.write(f"{t},{0.01 * i},0.02,-0.03,9.{i % 10},0.1,-0.2\n")
    return cam_t, imu_t


def write_ros1_bag(path, mav0, delay_ns=3_000_000, drop_imu=0, shift_stamp_ns=0):
    """A ROS 1 bag the way EuRoC's look: header.stamp = ASL stamp, bag time later."""
    from PIL import Image
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    Img = ts.types["sensor_msgs/msg/Image"]
    Imu = ts.types["sensor_msgs/msg/Imu"]
    Hdr = ts.types["std_msgs/msg/Header"]
    Time = ts.types["builtin_interfaces/msg/Time"]
    V3 = ts.types["geometry_msgs/msg/Vector3"]
    Q = ts.types["geometry_msgs/msg/Quaternion"]

    def stamp(t):
        return Time(sec=t // 1_000_000_000, nanosec=t % 1_000_000_000)

    msgs = []
    for cam in ("cam0", "cam1"):
        for line in (mav0 / cam / "data.csv").read_text().splitlines()[1:]:
            t, name = line.split(",")
            t = int(t)
            px = np.asarray(Image.open(mav0 / cam / "data" / name), dtype=np.uint8)
            m = Img(header=Hdr(seq=0, stamp=stamp(t + shift_stamp_ns), frame_id=cam),
                    height=px.shape[0], width=px.shape[1], encoding="mono8",
                    is_bigendian=0, step=px.shape[1], data=px.reshape(-1).copy())
            msgs.append((t + delay_ns, f"/{cam}/image_raw", m, Img.__msgtype__))
    rows = (mav0 / "imu0" / "data.csv").read_text().splitlines()[1:]
    for line in rows[: len(rows) - drop_imu]:
        v = [float(x) for x in line.split(",")]
        t = int(line.split(",")[0])
        cov = np.zeros(9)
        m = Imu(header=Hdr(seq=0, stamp=stamp(t), frame_id="imu4"),
                orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=cov.copy(),
                angular_velocity=V3(x=v[1], y=v[2], z=v[3]), angular_velocity_covariance=cov.copy(),
                linear_acceleration=V3(x=v[4], y=v[5], z=v[6]),
                linear_acceleration_covariance=cov.copy())
        msgs.append((t + delay_ns // 3, "/imu0", m, Imu.__msgtype__))
    msgs.sort(key=lambda x: x[0])
    with Writer(path) as w:
        conns = {}
        for topic, typ in sorted({(m[1], m[3]) for m in msgs}):
            conns[topic] = w.add_connection(topic, typ, typestore=ts)
        for t, topic, m, _ in msgs:
            w.write(conns[topic], t, ts.serialize_ros1(m, conns[topic].msgtype))
    return path


def make_room(tmp_path, seq="MH_01_easy", room="machine_hall", pin=True, **bag_kw):
    """datasets/euroc/<seq>/mav0 (as fetch_euroc.sh leaves it) + the room zip."""
    euroc = tmp_path / "euroc"
    mav0 = euroc / seq / "mav0"
    cam_t, imu_t = write_asl(mav0)
    bag = write_ros1_bag(tmp_path / f"{seq}.bag", mav0, **bag_kw)
    (euroc / "_archives").mkdir(parents=True)
    arch = euroc / "_archives" / f"{room}.zip"
    with zipfile.ZipFile(arch, "w", zipfile.ZIP_STORED) as z:
        z.write(bag, f"{room}/{seq}/{seq}.bag")
        z.writestr(f"{room}/{seq}/{seq}.zip", b"not used here")
    sums = tmp_path / "euroc.sha256"
    sums.write_text(f"{hashlib.sha256(arch.read_bytes()).hexdigest()}  {room}.zip\n" if pin else "")
    env = {"EUROC_DIR": str(euroc), "EUROC_SHA256_FILE": str(sums)}
    return {"euroc": euroc, "mav0": mav0, "arch": arch, "sums": sums, "env": env,
            "cam_t": cam_t, "imu_t": imu_t, "bag": bag, "seq": seq}


def convert(world, *seqs):
    return run(["bash", SCRIPT, *(seqs or [world["seq"]])], env=world["env"], timeout=300)


def ros1_to_ros2(tmp_path, bag):
    """Plain rosbags conversion, for the inspect tool's own tests."""
    out = tmp_path / "ros2"
    r = run([Path(__import__("sys").executable).parent / "rosbags-convert", "--src", bag,
             "--dst", out, "--dst-storage", "mcap", "--dst-typestore", "ros2_jazzy"])
    assert r.returncode == 0, r.stdout + r.stderr
    return out


# ---- tools/inspect_euroc_bag.py ---------------------------------------------------

def test_inspect_reports_topics_types_counts_and_stamps(tmp_path):
    w = make_room(tmp_path)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    rep = tmp_path / "report.json"
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"], "--json", rep)
    assert r.returncode == 0, r.stdout + r.stderr
    d = json.loads(rep.read_text())
    t = d["topics"]
    assert t["/cam0/image_raw"]["type"] == "sensor_msgs/msg/Image"
    assert t["/imu0"]["type"] == "sensor_msgs/msg/Imu"
    assert t["/cam0/image_raw"]["count"] == 4 and t["/cam0/image_raw"]["asl_rows"] == 4
    assert t["/imu0"]["count"] == 40 and t["/imu0"]["asl_rows"] == 40
    for name in ("/cam0/image_raw", "/cam1/image_raw", "/imu0"):
        assert t[name]["stamps_equal_asl"] is True, name
    # bag (receive) time minus header.stamp: the 3 ms the fake recorder added
    assert t["/cam0/image_raw"]["log_minus_stamp_ms"]["median"] == pytest.approx(3.0, abs=1e-6)
    assert t["/cam0/image_raw"]["encoding"] == ["mono8"]
    assert d["pixels_equal_png"] is True and d["pixels_checked"] >= 2
    assert d["ok"] is True
    assert "| /cam0/image_raw |" in r.stdout   # Markdown table for the baseline


def test_inspect_fails_when_messages_are_missing(tmp_path):
    w = make_room(tmp_path, drop_imu=3)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"])
    assert r.returncode == 1, r.stdout + r.stderr
    assert "/imu0" in r.stderr and "37" in r.stderr and "40" in r.stderr


def test_inspect_accepts_float64_rounding_of_asl_stamps(tmp_path):
    # Found on the real MH_01 (2026-12-25): the ASL data.csv stamps went
    # through a float64 (spacing 256 ns at 1.4e18 ns), the bag's are exact:
    # 1403636579763555584 in ASL vs ...555500 in the bag, |diff| <= 108 ns.
    # That is the same instant; up to half a float64 step (128 ns) is equal.
    w = make_room(tmp_path, shift_stamp_ns=-84)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    rep = tmp_path / "r.json"
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"], "--json", rep)
    assert r.returncode == 0, r.stdout + r.stderr
    t = json.loads(rep.read_text())["topics"]["/cam0/image_raw"]
    assert t["stamps_equal_asl"] is True
    assert t["stamp_minus_asl_ns"] == {"min": -84, "max": -84, "n_exact": 0}
    assert json.loads(rep.read_text())["topics"]["/imu0"]["stamp_minus_asl_ns"]["n_exact"] == 40


def test_inspect_fails_when_stamps_differ_from_asl(tmp_path):
    w = make_room(tmp_path, shift_stamp_ns=1000)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"])
    assert r.returncode == 1
    assert "/cam0/image_raw" in r.stderr and "stamp" in r.stderr


def test_inspect_compares_every_imu_value_with_the_csv(tmp_path):
    # inertial modes integrate these numbers: they must be the CSV's, all of
    # them (gyro w_RS_S then accel a_RS_S in data.csv; angular_velocity and
    # linear_acceleration in sensor_msgs/Imu)
    w = make_room(tmp_path)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    rep = tmp_path / "r.json"
    assert run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"],
                    "--json", rep).returncode == 0
    assert json.loads(rep.read_text())["topics"]["/imu0"]["imu_max_abs_diff"] == 0.0
    csv = w["mav0"] / "imu0" / "data.csv"
    lines = csv.read_text().splitlines()
    f = lines[7].split(",")
    f[5] = "0.2001"          # one accelerometer value off by 1e-4
    lines[7] = ",".join(f)
    csv.write_text("\n".join(lines) + "\n")
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"])
    assert r.returncode == 1 and "/imu0" in r.stderr and "value" in r.stderr


def test_inspect_fails_when_pixels_differ_from_png(tmp_path):
    from PIL import Image
    w = make_room(tmp_path)
    bag2 = ros1_to_ros2(tmp_path, w["bag"])
    first = w["mav0"] / "cam0" / "data" / f"{w['cam_t'][0]}.png"
    Image.fromarray(np.zeros((H, W), np.uint8), mode="L").save(first)
    r = run_tool("inspect_euroc_bag.py", "--bag", bag2, "--mav0", w["mav0"])
    assert r.returncode == 1
    assert "pixel" in r.stderr


# ---- scripts/convert_euroc_bag.sh -------------------------------------------------

def test_convert_writes_ros2_mcap_bag_and_report(tmp_path):
    w = make_room(tmp_path)
    r = convert(w)
    assert r.returncode == 0, r.stdout + r.stderr
    out = w["euroc"] / w["seq"] / "ros2"
    meta = (out / "metadata.yaml").read_text()
    assert "storage_identifier: mcap" in meta
    assert list(out.glob("*.mcap"))
    rep = json.loads((w["euroc"] / w["seq"] / "ros2_bag_report.json").read_text())
    assert rep["ok"] is True
    assert rep["source"]["archive_sha256"] == hashlib.sha256(w["arch"].read_bytes()).hexdigest()
    # the 2.7 GB ROS 1 bag is a temporary: nothing but the ROS 2 bag stays
    assert not list(w["euroc"].rglob("*.bag"))


def test_convert_second_run_skips(tmp_path):
    w = make_room(tmp_path)
    assert convert(w).returncode == 0
    mcap = next((w["euroc"] / w["seq"] / "ros2").glob("*.mcap"))
    mtime = mcap.stat().st_mtime_ns
    r = convert(w)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[skip]" in r.stdout
    assert mcap.stat().st_mtime_ns == mtime


def test_convert_refuses_archive_with_other_sha256(tmp_path):
    w = make_room(tmp_path)
    w["sums"].write_text("0" * 64 + "  machine_hall.zip\n")
    r = convert(w)
    assert r.returncode == 1
    assert "sha256" in r.stderr
    assert not (w["euroc"] / w["seq"] / "ros2").exists()


def test_convert_refuses_unpinned_archive(tmp_path):
    w = make_room(tmp_path, pin=False)
    r = convert(w)
    assert r.returncode == 1 and "euroc.sha256" in r.stderr


def test_convert_needs_the_asl_sequence_first(tmp_path):
    w = make_room(tmp_path)
    import shutil
    shutil.rmtree(w["mav0"])
    r = convert(w)
    assert r.returncode == 1 and "fetch_euroc.sh" in r.stderr


def test_convert_failed_inspection_leaves_no_bag(tmp_path):
    w = make_room(tmp_path, drop_imu=2)
    r = convert(w)
    assert r.returncode == 1
    assert not (w["euroc"] / w["seq"] / "ros2").exists()
    assert not list(w["euroc"].rglob("*.bag"))


def test_convert_unknown_sequence_is_usage_error(tmp_path):
    w = make_room(tmp_path)
    r = convert(w, "MH_09_nothing")
    assert r.returncode == 2


def test_convert_script_is_strict():
    text = SCRIPT.read_text()
    assert "set -euo pipefail" in text

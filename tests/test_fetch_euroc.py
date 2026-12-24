"""Spec for scripts/fetch_euroc.sh (ROADMAP step-1): download MH_01_easy,
V1_01_easy, V1_02_medium and check the files.

EuRoC is now served by the ETH Research Collection as one ZIP per room
(Machine Hall, Vicon Room 1, Vicon Room 2), with no published checksums.
The script therefore (a) verifies the archive's own CRCs, (b) checks the
archive's SHA-256 against scripts/euroc.sha256 when that file has an entry,
and (c) checks the extracted ASL layout. The fixtures below are tiny fake
archives served over file://, in the two layouts the script must accept:
the historical per-sequence ASL zip nested in the room zip, and plain
directories.
"""
import hashlib
import io
import zipfile

import pytest

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "fetch_euroc.sh"


def sequence_files(n_img=3, gt=True):
    files = {}
    stamps = [1403636579763555584 + i * 50_000_000 for i in range(n_img)]
    for cam in ("cam0", "cam1"):
        files[f"mav0/{cam}/data.csv"] = "#timestamp [ns],filename\n" + "".join(
            f"{t},{t}.png\n" for t in stamps)
        for t in stamps:
            files[f"mav0/{cam}/data/{t}.png"] = b"\x89PNG fake"
        files[f"mav0/{cam}/sensor.yaml"] = "sensor_type: camera\n"
    files["mav0/imu0/data.csv"] = "#timestamp [ns],w_x,w_y,w_z,a_x,a_y,a_z\n" + "".join(
        f"{1403636579763555584 + i * 5_000_000},0,0,0,0,0,9.8\n" for i in range(10))
    if gt:
        files["mav0/state_groundtruth_estimate0/data.csv"] = "#timestamp\n" + "".join(
            f"{1403636579763555584 + i * 5_000_000},0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0\n"
            for i in range(5))
    return files


def zip_bytes(files):
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in files.items():
            z.writestr(name, data)
    return buf.getvalue()


def room_zip(path, room, seqs, nested=True, **kw):
    files = {}
    for seq in seqs:
        inner = sequence_files(**kw)
        if nested:
            files[f"{room}/{seq}/{seq}.zip"] = zip_bytes(inner)
        else:
            for name, data in inner.items():
                files[f"{room}/{seq}/{name}"] = data
    path.write_bytes(zip_bytes(files))
    return path


@pytest.fixture
def env(tmp_path):
    srv = tmp_path / "server"
    srv.mkdir()
    return {
        "EUROC_DIR": str(tmp_path / "euroc"),
        "EUROC_SHA256_FILE": str(tmp_path / "euroc.sha256"),
        "EUROC_URL_MACHINE_HALL": f"file://{srv}/mh.zip",
        "EUROC_URL_VICON_ROOM1": f"file://{srv}/v1.zip",
        "EUROC_URL_VICON_ROOM2": f"file://{srv}/v2.zip",
        "_srv": str(srv),
    }


def fetch(env, *seqs):
    e = {k: v for k, v in env.items() if not k.startswith("_")}
    return run(["bash", SCRIPT, *seqs], env=e, timeout=120)


def srv(env, name):
    from pathlib import Path
    return Path(env["_srv"]) / name


def seq_dir(env, seq):
    from pathlib import Path
    return Path(env["EUROC_DIR"]) / seq / "mav0"


def test_nested_layout_is_extracted_and_validated(env):
    room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    r = fetch(env, "MH_01_easy")
    assert r.returncode == 0, r.stdout + r.stderr
    d = seq_dir(env, "MH_01_easy")
    assert (d / "state_groundtruth_estimate0" / "data.csv").exists()
    assert len(list((d / "cam0" / "data").glob("*.png"))) == 3
    assert "[ok] MH_01_easy" in r.stdout


def test_plain_directory_layout_is_accepted(env):
    room_zip(srv(env, "v1.zip"), "vicon_room1", ["V1_01_easy", "V1_02_medium"], nested=False)
    r = fetch(env, "V1_01_easy", "V1_02_medium")
    assert r.returncode == 0, r.stdout + r.stderr
    assert (seq_dir(env, "V1_02_medium") / "imu0" / "data.csv").exists()


def test_second_run_skips_without_downloading(env):
    room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    assert fetch(env, "MH_01_easy").returncode == 0
    srv(env, "mh.zip").unlink()  # a re-download would now fail
    r = fetch(env, "MH_01_easy")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[skip] MH_01_easy" in r.stdout


def test_default_sequences_are_the_three_in_the_roadmap(env):
    room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    room_zip(srv(env, "v1.zip"), "vicon_room1", ["V1_01_easy", "V1_02_medium"])
    r = fetch(env)
    assert r.returncode == 0, r.stdout + r.stderr
    for seq in ("MH_01_easy", "V1_01_easy", "V1_02_medium"):
        assert (seq_dir(env, seq) / "cam1" / "data.csv").exists(), seq


def test_sha256_is_recorded_and_mismatch_fails(env, tmp_path):
    z = room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    digest = hashlib.sha256(z.read_bytes()).hexdigest()
    r = fetch(env, "MH_01_easy")
    assert r.returncode == 0
    assert digest in r.stdout  # printed so it can be committed
    # A wrong pinned checksum must stop the script before extraction.
    env2 = dict(env, EUROC_DIR=str(tmp_path / "euroc2"))
    (tmp_path / "euroc.sha256").write_text("0" * 64 + "  machine_hall.zip\n")
    r2 = fetch(env2, "MH_01_easy")
    assert r2.returncode != 0
    assert "sha256" in (r2.stdout + r2.stderr).lower()
    assert not seq_dir(env2, "MH_01_easy").exists()


def test_matching_pinned_sha256_passes(env, tmp_path):
    z = room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    digest = hashlib.sha256(z.read_bytes()).hexdigest()
    (tmp_path / "euroc.sha256").write_text(f"{digest}  machine_hall.zip\n")
    r = fetch(env, "MH_01_easy")
    assert r.returncode == 0, r.stdout + r.stderr


def test_truncated_archive_fails(env):
    z = room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"])
    data = z.read_bytes()
    z.write_bytes(data[: len(data) // 2])
    r = fetch(env, "MH_01_easy")
    assert r.returncode != 0


def test_sequence_missing_from_archive_fails(env):
    room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_02_easy"])
    r = fetch(env, "MH_01_easy")
    assert r.returncode != 0
    assert "MH_01_easy" in r.stdout + r.stderr


def test_missing_ground_truth_fails(env):
    room_zip(srv(env, "mh.zip"), "machine_hall", ["MH_01_easy"], gt=False)
    r = fetch(env, "MH_01_easy")
    assert r.returncode != 0
    assert "state_groundtruth_estimate0" in r.stdout + r.stderr


def test_image_count_must_match_csv(env, tmp_path):
    files = sequence_files()
    files["mav0/cam0/data.csv"] += "1403636580000000000,1403636580000000000.png\n"
    srv(env, "mh.zip").write_bytes(zip_bytes(
        {"machine_hall/MH_01_easy/MH_01_easy.zip": zip_bytes(files)}))
    r = fetch(env, "MH_01_easy")
    assert r.returncode != 0
    assert "cam0" in r.stdout + r.stderr


def test_unknown_sequence_is_usage_error(env):
    r = fetch(env, "XX_99_hard")
    assert r.returncode == 2


def test_corrupt_member_elsewhere_in_archive_fails(env):
    # Corrupt the bytes of MH_02's member while leaving the zip directory
    # intact: listing and extracting MH_01 alone would still work, so only a
    # CRC test of the whole archive notices that the download is damaged.
    files = {}
    for seq in ("MH_01_easy", "MH_02_easy"):
        files[f"machine_hall/{seq}/{seq}.zip"] = zip_bytes(sequence_files())
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w", zipfile.ZIP_STORED) as z:
        for name, data in files.items():
            z.writestr(name, data)
    data = bytearray(buf.getvalue())
    with zipfile.ZipFile(io.BytesIO(bytes(data))) as z:
        info = z.getinfo("machine_hall/MH_02_easy/MH_02_easy.zip")
    mid = info.header_offset + 30 + len(info.filename) + info.compress_size // 2
    data[mid] ^= 0xFF
    srv(env, "mh.zip").write_bytes(bytes(data))
    r = fetch(env, "MH_01_easy")
    assert r.returncode != 0
    assert "crc" in (r.stdout + r.stderr).lower()


def test_macos_metadata_in_the_sequence_zip_is_ignored(env):
    # Real Vicon Room 1 archive: the inner V1_01_easy.zip was made on a Mac and
    # also holds __MACOSX/mav0/... (AppleDouble "._*" files). Those are not data:
    # they must not count as a second mav0, and must not land in the dataset.
    inner = sequence_files()
    for name in list(inner):
        d, base = name.rsplit("/", 1)
        inner[f"__MACOSX/{d}/._{base}"] = b"\x00\x05\x16\x07 appledouble"
    srv(env, "v1.zip").write_bytes(zip_bytes(
        {"vicon_room1/V1_01_easy/V1_01_easy.zip": zip_bytes(inner),
         "vicon_room1/V1_01_easy/._V1_01_easy.zip": b"appledouble",
         "vicon_room1/__MACOSX/._x": b"appledouble"}))
    r = fetch(env, "V1_01_easy")
    assert r.returncode == 0, r.stdout + r.stderr
    from pathlib import Path
    root = Path(env["EUROC_DIR"]) / "V1_01_easy"
    assert not list(root.rglob("._*")) and not list(root.rglob("__MACOSX"))
    assert len(list((root / "mav0" / "cam0" / "data").glob("*.png"))) == 3

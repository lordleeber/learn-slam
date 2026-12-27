"""Spec for scripts/fetch_euroc_calib.sh (ROADMAP step-9): the EuRoC camera
calibration sequences.

The ETH Research Collection serves them as one calibration_datasets.zip
(4.4 GB) holding, per sequence, <seq>/<seq>.zip (ASL layout, made on a Mac)
and the target's yaml. The script downloads with resume, checks the archive's
SHA-256 against scripts/euroc.sha256 when that file has a line for it, checks
the CRCs, extracts one sequence to datasets/euroc/calibration/<seq>/ with its
target yaml, and checks that cam0/cam1 list as many PNGs as they have.
The fixtures are tiny fake archives served over file://.
"""
import hashlib
import io
import zipfile

import pytest

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "fetch_euroc_calib.sh"


def inner_zip(n_img=3, extra_png=False):
    b = io.BytesIO()
    with zipfile.ZipFile(b, "w") as z:
        stamps = [1403708994187836928 + i * 50_000_000 for i in range(n_img)]
        for cam in ("cam0", "cam1"):
            z.writestr(f"mav0/{cam}/data.csv", "#timestamp [ns],filename\n" + "".join(f"{t},{t}.png\n" for t in stamps))
            for t in stamps:
                z.writestr(f"mav0/{cam}/data/{t}.png", b"\x89PNG fake")
            if extra_png:
                z.writestr(f"mav0/{cam}/data/1.png", b"\x89PNG fake")
            z.writestr(f"mav0/{cam}/sensor.yaml", "sensor_type: camera\n")
        z.writestr("mav0/.DS_Store", b"junk")
        z.writestr("__MACOSX/mav0/._.DS_Store", b"junk")
    return b.getvalue()


def outer_zip(tmp_path, seqs=("cam_checkerboard",), yaml=True, **kw):
    p = tmp_path / "calibration_datasets.zip"
    with zipfile.ZipFile(p, "w") as z:
        for s in seqs:
            z.writestr(f"calibration_datasets/{s}/{s}.zip", inner_zip(**kw))
            if yaml:
                z.writestr(f"calibration_datasets/{s}/target.yaml", "target_type: 'checkerboard'\n")
            z.writestr(f"calibration_datasets/{s}/{s}.bag", b"rosbag, not needed")
            z.writestr(f"calibration_datasets/{s}/.DS_Store", b"junk")
    return p


def env_for(tmp_path, arch, sums=None):
    e = {"EUROC_DIR": str(tmp_path / "euroc"), "EUROC_URL_CALIBRATION": arch.as_uri()}
    f = tmp_path / "sums"
    f.write_text(sums if sums is not None else "")
    e["EUROC_SHA256_FILE"] = str(f)
    return e


def test_extracts_one_sequence(tmp_path):
    arch = outer_zip(tmp_path)
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch))
    assert p.returncode == 0, p.stdout + p.stderr
    d = tmp_path / "euroc" / "calibration" / "cam_checkerboard"
    assert (d / "mav0" / "cam0" / "data.csv").exists()
    assert len(list((d / "mav0" / "cam0" / "data").glob("*.png"))) == 3
    assert (d / "target.yaml").exists()
    assert not list(d.rglob(".DS_Store")) and not (d / "__MACOSX").exists()
    assert not list(d.rglob("*.bag"))
    # the archive's sha256 is printed so it can be pinned
    assert hashlib.sha256(arch.read_bytes()).hexdigest() in p.stdout


def test_second_run_skips(tmp_path):
    arch = outer_zip(tmp_path)
    assert run(["bash", SCRIPT], env=env_for(tmp_path, arch)).returncode == 0
    arch.unlink()  # nothing to download: it must not need the archive
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch))
    assert p.returncode == 0 and "[skip]" in p.stdout, p.stdout + p.stderr


def test_pinned_sha256_must_match(tmp_path):
    arch = outer_zip(tmp_path)
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch, "0" * 64 + "  calibration_datasets.zip\n"))
    assert p.returncode == 1 and "does not match" in p.stderr, p.stdout + p.stderr
    assert not (tmp_path / "euroc" / "calibration" / "cam_checkerboard").exists()


def test_pinned_sha256_that_matches(tmp_path):
    arch = outer_zip(tmp_path)
    sha = hashlib.sha256(arch.read_bytes()).hexdigest()
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch, f"{sha}  calibration_datasets.zip\n"))
    assert p.returncode == 0 and "matches" in p.stdout, p.stdout + p.stderr


def test_rejects_a_png_count_mismatch(tmp_path):
    arch = outer_zip(tmp_path, extra_png=True)
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch))
    assert p.returncode == 1 and "PNGs" in p.stderr, p.stdout + p.stderr


def test_missing_sequence_in_archive(tmp_path):
    arch = outer_zip(tmp_path, seqs=("cam_april",))
    p = run(["bash", SCRIPT, "cam_checkerboard"], env=env_for(tmp_path, arch))
    assert p.returncode == 1 and "not found" in p.stderr, p.stdout + p.stderr


def test_unknown_sequence_is_a_usage_error(tmp_path):
    arch = outer_zip(tmp_path)
    p = run(["bash", SCRIPT, "cam_nothing"], env=env_for(tmp_path, arch))
    assert p.returncode == 2, p.stdout + p.stderr


def test_the_real_archive_is_pinned():
    from conftest import SCRIPTS as S
    lines = [l.split() for l in (S / "euroc.sha256").read_text().splitlines() if l and not l.startswith("#")]
    assert any(len(l) == 2 and l[1] == "calibration_datasets.zip" and len(l[0]) == 64 for l in lines)


def test_archive_without_a_target_yaml(tmp_path):
    # self-review: the yaml is extracted in a call of its own; a missing one
    # is reported at once, with no second extraction of the inner zip
    arch = outer_zip(tmp_path, yaml=False)
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch), timeout=60)
    assert p.returncode == 1 and "no target yaml" in p.stderr, p.stdout + p.stderr
    assert "replace" not in p.stdout + p.stderr


def test_skip_only_when_the_marker_matches_the_pin(tmp_path):
    # self-review: data extracted before the archive was pinned (or from
    # another archive) is not trusted once the pin says something else
    arch = outer_zip(tmp_path)
    assert run(["bash", SCRIPT], env=env_for(tmp_path, arch)).returncode == 0
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch, "0" * 64 + "  calibration_datasets.zip\n"))
    assert "[skip]" not in p.stdout and p.returncode == 1 and "does not match" in p.stderr, p.stdout + p.stderr
    sha = hashlib.sha256(arch.read_bytes()).hexdigest()
    p = run(["bash", SCRIPT], env=env_for(tmp_path, arch, f"{sha}  calibration_datasets.zip\n"))
    assert p.returncode == 0, p.stdout + p.stderr

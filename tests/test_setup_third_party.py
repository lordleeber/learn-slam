"""Spec for scripts/setup_third_party.sh, from ROADMAP rule 9 and step-1:

- pinned commit, idempotent: a second run skips everything it already did,
  and decides "already done" from an explicit condition;
- local patches in patches/<name>/ are applied, and an applied patch is
  recognised by a reverse check;
- fail loud: a patch that neither applies nor is already applied, a source
  tree at another commit, or a missing system package ends with exit != 0;
- set -euo pipefail, and no `A && B || echo skip` style swallowing.

The fixture is a tiny local CMake project in a file:// git repo, so these
tests need no network.
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "setup_third_party.sh"

CMAKELISTS = """cmake_minimum_required(VERSION 3.16)
project(fakelib NONE)
install(FILES fakelib.h DESTINATION include)
"""


def git(*args, cwd):
    subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True,
                   env={"GIT_AUTHOR_NAME": "t", "GIT_AUTHOR_EMAIL": "t@t",
                        "GIT_COMMITTER_NAME": "t", "GIT_COMMITTER_EMAIL": "t@t",
                        "HOME": str(cwd), "PATH": "/usr/bin:/bin"})


@pytest.fixture
def world(tmp_path):
    """A fake upstream repo, a lock file pointing at it, and empty dirs."""
    up = tmp_path / "upstream"
    up.mkdir()
    (up / "CMakeLists.txt").write_text(CMAKELISTS)
    (up / "fakelib.h").write_text("#pragma once\nint fake_version = 1;\n")
    git("init", "-q", "-b", "main", cwd=up)
    git("add", ".", cwd=up)
    git("commit", "-q", "-m", "v1", cwd=up)
    git("config", "uploadpack.allowAnySHA1InWant", "true", cwd=up)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=up, check=True,
                            capture_output=True, text=True).stdout.strip()
    lock = tmp_path / "third_party.lock"
    lock.write_text(
        "# comment lines and blank lines are ignored\n\n"
        f"fakelib kind=cmake url=file://{up} commit={commit} apt= cmake=-DFOO=1\n"
    )
    w = {
        "root": tmp_path,
        "upstream": up,
        "commit": commit,
        "lock": lock,
        "tp": tmp_path / "third_party",
        "patches": tmp_path / "patches",
    }
    w["env"] = {
        "LEARN_SLAM_LOCK": str(lock),
        "LEARN_SLAM_THIRD_PARTY": str(w["tp"]),
        "LEARN_SLAM_PATCHES": str(w["patches"]),
    }
    return w


def setup(world, *args):
    return run(["bash", SCRIPT, *args], env=world["env"], timeout=300)


def installed_header(world):
    return world["tp"] / "install" / "include" / "fakelib.h"


def add_patch(world, name, old, new):
    d = world["patches"] / "fakelib"
    d.mkdir(parents=True, exist_ok=True)
    (d / name).write_text(
        "--- a/fakelib.h\n+++ b/fakelib.h\n@@ -1,2 +1,2 @@\n"
        f" #pragma once\n-{old}\n+{new}\n"
    )


def test_first_run_builds_and_installs_at_pinned_commit(world):
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert installed_header(world).read_text().endswith("fake_version = 1;\n")
    src = world["tp"] / "src" / "fakelib"
    head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=src,
                          capture_output=True, text=True).stdout.strip()
    assert head == world["commit"]


def test_second_run_skips_everything(world):
    assert setup(world).returncode == 0
    hdr = installed_header(world)
    mtime = hdr.stat().st_mtime_ns
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert re.search(r"\[skip\] fakelib", r.stdout), r.stdout
    assert "[build] fakelib" not in r.stdout
    assert hdr.stat().st_mtime_ns == mtime


def test_deleted_install_is_rebuilt_not_skipped(world):
    assert setup(world).returncode == 0
    installed_header(world).unlink()
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] fakelib" in r.stdout
    assert installed_header(world).exists()


def test_patch_is_applied_then_recognised_by_reverse_check(world):
    add_patch(world, "0001-bump.patch", "int fake_version = 1;", "int fake_version = 2;")
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "fake_version = 2;" in installed_header(world).read_text()
    r2 = setup(world)
    assert r2.returncode == 0, r2.stdout + r2.stderr
    assert "already applied" in r2.stdout
    assert "[skip] fakelib" in r2.stdout


def test_new_patch_after_build_triggers_rebuild(world):
    assert setup(world).returncode == 0
    add_patch(world, "0001-bump.patch", "int fake_version = 1;", "int fake_version = 3;")
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] fakelib" in r.stdout
    assert "fake_version = 3;" in installed_header(world).read_text()


def test_broken_patch_fails_loud(world):
    add_patch(world, "0001-broken.patch", "int no_such_line = 0;", "int x = 1;")
    r = setup(world)
    assert r.returncode != 0
    assert "0001-broken.patch" in r.stdout + r.stderr
    assert not installed_header(world).exists()


def test_source_at_other_commit_fails_loud(world):
    assert setup(world).returncode == 0
    up = world["upstream"]
    (up / "fakelib.h").write_text("#pragma once\nint fake_version = 9;\n")
    git("commit", "-q", "-am", "v2", cwd=up)
    new = subprocess.run(["git", "rev-parse", "HEAD"], cwd=up, check=True,
                         capture_output=True, text=True).stdout.strip()
    world["lock"].write_text(world["lock"].read_text().replace(world["commit"], new))
    r = setup(world)
    assert r.returncode != 0
    assert world["commit"][:12] in r.stdout + r.stderr


def test_missing_system_package_fails_loud_with_apt_hint(world):
    world["lock"].write_text(world["lock"].read_text().replace(
        "apt=", "apt=learn-slam-no-such-package-xyz"))
    r = setup(world)
    assert r.returncode != 0
    assert "apt-get install" in r.stdout + r.stderr
    assert "learn-slam-no-such-package-xyz" in r.stdout + r.stderr


def test_unknown_component_name_fails(world):
    r = setup(world, "nosuchlib")
    assert r.returncode != 0


def test_script_is_strict_and_does_not_swallow_failures():
    text = SCRIPT.read_text()
    assert "set -euo pipefail" in text
    code = [l for l in text.splitlines() if not l.lstrip().startswith("#")]
    swallowed = [l for l in code if re.search(r"\|\|\s*(echo|true|:)\b", l)]
    assert swallowed == [], swallowed


def test_real_lock_pins_full_commit_hashes():
    lock = SCRIPTS / "third_party.lock"
    lines = [l for l in lock.read_text().splitlines()
             if l.strip() and not l.startswith("#")]
    names = {l.split()[0] for l in lines}
    assert {"evo", "ceres", "gtsam", "sophus"} <= names
    for l in lines:
        fields = dict(f.split("=", 1) for f in l.split()[1:])
        if fields["kind"] == "cmake":
            assert re.fullmatch(r"[0-9a-f]{40}", fields["commit"]), l
        if fields["kind"] == "pip":
            assert (SCRIPTS / fields["requirements"]).exists(), l


def test_lock_without_final_newline_still_builds_last_component(world):
    # review finding: plain `while read` drops a last line with no newline.
    world["lock"].write_text(world["lock"].read_text().rstrip("\n"))
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] fakelib" in r.stdout
    assert installed_header(world).exists()


@pytest.mark.skipif(not (shutil.which("python3.11") and shutil.which("python3.12")),
                    reason="needs python3.11 and python3.12")
def test_changing_python_recreates_the_venv(world, tmp_path):
    # review finding: an existing venv was reused when LEARN_SLAM_PYTHON
    # changed, while the stamp claimed the new interpreter.
    req = world["root"] / "req-empty.txt"
    req.write_text("# nothing to install; enough to exercise the venv logic\n")
    world["lock"].write_text(f"tool kind=pip requirements={req.name} apt=\n")
    venv = tmp_path / "venv"
    env = dict(world["env"], LEARN_SLAM_VENV=str(venv))
    for py, want in (("python3.11", "3.11"), ("python3.12", "3.12")):
        r = run(["bash", SCRIPT], env=dict(env, LEARN_SLAM_PYTHON=py), timeout=300)
        assert r.returncode == 0, r.stdout + r.stderr
        v = run([venv / "bin" / "python", "-c",
                 "import sys; print('%d.%d' % sys.version_info[:2])"]).stdout.strip()
        assert v == want, (py, v, r.stdout)

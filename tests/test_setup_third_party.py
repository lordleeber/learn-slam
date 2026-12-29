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
        # never the repo's .venv: a pip line in a test lock would recreate it
        "LEARN_SLAM_VENV": str(tmp_path / "venv"),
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


# ---- step-2: kind=orbslam3 and deps= ----------------------------------------
# ORB-SLAM3 v1.0 has no install step: its build.sh builds Thirdparty/DBoW2
# and Thirdparty/g2o (each writes its .so into <its dir>/lib), unpacks
# Vocabulary/ORBvoc.txt.tar.gz, then builds the main CMake project, which
# writes lib/libORB_SLAM3.so and the example binaries INTO THE SOURCE TREE
# (CMAKE_LIBRARY_OUTPUT_DIRECTORY / RUNTIME_OUTPUT_DIRECTORY set to
# ${PROJECT_SOURCE_DIR}/...). The fake below has that shape, taken from the
# upstream build.sh and CMakeLists.txt, and the upstream .gitignore idea
# ("ignore everything without an extension") that keeps those outputs out
# of `git status`.

ORB_OUTPUTS = [
    "lib/libORB_SLAM3.so",
    "Thirdparty/DBoW2/lib/libDBoW2.so",
    "Thirdparty/g2o/lib/libg2o.so",
    "Vocabulary/ORBvoc.txt",
    "Examples/Monocular/mono_euroc",
    "Examples/Stereo/stereo_euroc",
    "Examples/Monocular-Inertial/mono_inertial_euroc",
    "Examples/Stereo-Inertial/stereo_inertial_euroc",
]

THIRDPARTY_CMAKE = """cmake_minimum_required(VERSION 3.16)
project({name} CXX)
set(LIBRARY_OUTPUT_PATH ${{PROJECT_SOURCE_DIR}}/lib)
add_library({name} SHARED {name}.cc)
"""

ORB_CMAKE = """cmake_minimum_required(VERSION 3.16)
project(ORB_SLAM3 CXX)
foreach(lib DBoW2 g2o)
  if(NOT EXISTS ${PROJECT_SOURCE_DIR}/Thirdparty/${lib}/lib/lib${lib}.so)
    message(FATAL_ERROR "Thirdparty/${lib} must be built first")
  endif()
endforeach()
if(NOT EXISTS ${PROJECT_SOURCE_DIR}/Vocabulary/ORBvoc.txt)
  message(FATAL_ERROR "vocabulary not unpacked")
endif()
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/lib)
add_library(${PROJECT_NAME} SHARED src/System.cc)
foreach(ex Monocular/mono_euroc Stereo/stereo_euroc
           Monocular-Inertial/mono_inertial_euroc Stereo-Inertial/stereo_inertial_euroc)
  get_filename_component(dir ${ex} DIRECTORY)
  get_filename_component(exe ${ex} NAME)
  add_executable(${exe} Examples/main.cc)
  target_link_libraries(${exe} ${PROJECT_NAME})
  set_target_properties(${exe} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/Examples/${dir})
endforeach()
"""


@pytest.fixture
def orb_world(world):
    """world + a fake ORB-SLAM3 upstream that depends on fakelib."""
    up = world["root"] / "orb_upstream"
    for lib in ("DBoW2", "g2o"):
        d = up / "Thirdparty" / lib
        d.mkdir(parents=True)
        (d / "CMakeLists.txt").write_text(THIRDPARTY_CMAKE.format(name=lib))
        (d / f"{lib}.cc").write_text(f"int {lib}_fn() {{ return 1; }}\n")
    (up / "src").mkdir()
    (up / "src" / "System.cc").write_text("int orb_fn() { return 3; }\n")
    (up / "Examples").mkdir()
    (up / "Examples" / "main.cc").write_text("int orb_fn();\nint main() { return orb_fn() - 3; }\n")
    (up / "CMakeLists.txt").write_text(ORB_CMAKE)
    voc = up / "Vocabulary"
    voc.mkdir()
    (world["root"] / "ORBvoc.txt").write_text("fake vocabulary\n")
    subprocess.run(["tar", "-czf", voc / "ORBvoc.txt.tar.gz", "-C", world["root"], "ORBvoc.txt"],
                   check=True)
    (up / ".gitignore").write_text("*\n!*.*\n!*/\nlib/\nThirdparty/*/lib/\nVocabulary/ORBvoc.txt\n")
    git("init", "-q", "-b", "main", cwd=up)
    git("add", "-f", ".", cwd=up)
    git("commit", "-q", "-m", "v1.0", cwd=up)
    git("config", "uploadpack.allowAnySHA1InWant", "true", cwd=up)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=up, check=True,
                            capture_output=True, text=True).stdout.strip()
    world["orb_commit"] = commit
    world["orb_line"] = (f"orbslam3 kind=orbslam3 url=file://{up} commit={commit} "
                         f"deps=fakelib apt= cmake=-DBAR=1\n")
    world["lock"].write_text(world["lock"].read_text() + world["orb_line"])
    return world


def orb_src(world):
    return world["tp"] / "src" / "orbslam3"


def test_orbslam3_kind_builds_every_in_tree_output(orb_world):
    r = setup(orb_world)
    assert r.returncode == 0, r.stdout + r.stderr
    for rel in ORB_OUTPUTS:
        assert (orb_src(orb_world) / rel).exists(), rel
    assert (orb_src(orb_world) / "Vocabulary" / "ORBvoc.txt").read_text() == "fake vocabulary\n"
    # the outputs live in the source tree but are ignored there, so the
    # hand-edit check stays quiet
    st = subprocess.run(["git", "status", "--porcelain", "--untracked-files=all"],
                        cwd=orb_src(orb_world), capture_output=True, text=True).stdout
    assert st == "", st


def test_orbslam3_second_run_skips(orb_world):
    assert setup(orb_world).returncode == 0
    lib = orb_src(orb_world) / "lib" / "libORB_SLAM3.so"
    mtime = lib.stat().st_mtime_ns
    r = setup(orb_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[skip] orbslam3" in r.stdout
    assert "[build] orbslam3" not in r.stdout
    assert lib.stat().st_mtime_ns == mtime


@pytest.mark.parametrize("rel", ["Examples/Stereo/stereo_euroc", "Vocabulary/ORBvoc.txt",
                                 "Thirdparty/g2o/lib/libg2o.so"])
def test_orbslam3_missing_output_is_rebuilt(orb_world, rel):
    assert setup(orb_world).returncode == 0
    (orb_src(orb_world) / rel).unlink()
    r = setup(orb_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] orbslam3" in r.stdout
    assert (orb_src(orb_world) / rel).exists()


def test_rebuilt_dependency_forces_rebuild_of_dependent(orb_world):
    # ORB-SLAM3 links against Pangolin from the shared prefix: a Pangolin
    # rebuilt at another commit or with another patch must not leave an
    # ORB-SLAM3 that was compiled against the old headers marked "skip".
    assert setup(orb_world).returncode == 0
    add_patch(orb_world, "0001-bump.patch", "int fake_version = 1;", "int fake_version = 2;")
    r = setup(orb_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] fakelib" in r.stdout
    assert "[build] orbslam3" in r.stdout


def test_dependency_never_built_fails_loud(orb_world):
    r = setup(orb_world, "orbslam3")
    assert r.returncode != 0
    assert "fakelib" in r.stdout + r.stderr


def test_dependency_selected_together_is_built_first(orb_world):
    r = setup(orb_world, "orbslam3", "fakelib")
    assert r.returncode == 0, r.stdout + r.stderr
    assert r.stdout.index("[build] fakelib") < r.stdout.index("[build] orbslam3")


@pytest.mark.parametrize("deps", ["deps=nosuchlib", "deps=orbslam3"])
def test_unknown_or_later_dependency_is_a_lock_error(orb_world, deps):
    orb_world["lock"].write_text(orb_world["lock"].read_text().replace("deps=fakelib", deps))
    r = setup(orb_world)
    assert r.returncode != 0
    assert "deps" in r.stdout + r.stderr


def test_failed_build_leaves_no_stamp_and_no_stale_outputs(orb_world):
    assert setup(orb_world).returncode == 0
    d = orb_world["patches"] / "orbslam3"
    d.mkdir(parents=True)
    (d / "0001-break.patch").write_text(
        "--- a/src/System.cc\n+++ b/src/System.cc\n@@ -1 +1 @@\n"
        "-int orb_fn() { return 3; }\n+int orb_fn() { return 3 }\n")
    r = setup(orb_world)
    assert r.returncode != 0
    assert not (orb_src(orb_world) / "lib" / "libORB_SLAM3.so").exists()
    assert not (orb_world["tp"] / "stamps" / "orbslam3").exists()


def test_real_lock_has_pangolin_and_orbslam3():
    lock = SCRIPTS / "third_party.lock"
    rows = {}
    for l in lock.read_text().splitlines():
        if l.strip() and not l.startswith("#"):
            rows[l.split()[0]] = dict(f.split("=", 1) for f in l.split()[1:])
    assert rows["pangolin"]["kind"] == "cmake"
    assert rows["orbslam3"]["kind"] == "orbslam3"
    assert rows["orbslam3"]["deps"] == "pangolin"
    assert rows["orbslam3"]["url"] == "https://github.com/UZ-SLAMLab/ORB_SLAM3"
    for name in ("pangolin", "orbslam3"):
        assert re.fullmatch(r"[0-9a-f]{40}", rows[name]["commit"])
    names = list(rows)
    assert names.index("pangolin") < names.index("orbslam3")


def test_orbslam3_patches_say_they_are_gplv3():
    # CLAUDE.md / ROADMAP D1: a change to GPLv3 code is GPLv3; every patch
    # header says so.
    patches = sorted((SCRIPTS.parent / "patches" / "orbslam3").glob("*.patch"))
    assert patches, "step-2 needs its ORB-SLAM3 patches in patches/orbslam3/"
    for p in patches:
        head = p.read_text().split("\ndiff --git", 1)[0]
        assert "GPLv3" in head or "GPL-3.0" in head, p.name
        assert re.match(r"\d{4}-[a-z0-9-]+\.patch$", p.name), p.name


def test_orbslam3_patch_0005_reports_world_frame_changes_not_every_local_ba():
    # Measured in step-3 (second batch): Map::GetMapChangeIndex() is bumped by
    # every local BA (Optimizer.cc: LocalBundleAdjustment, LocalInertialBA, ...),
    # so the node reported a "map change" every few frames (MH_01
    # mono_inertial: several hundred per run) and the last segment was a few
    # frames long. The world frame of the published poses moves only at
    # (a) a new map (Atlas: map id) or the active map reset and initialised
    # again (same map, new first keyframe: Map::GetInitKFid; measured on MH_01
    # mono_inertial, six resets before the IMU initialisation), (b)
    # Map::InformNewBigChange (loop
    # correction, end of a global BA), (c) Map::ApplyScaledRotation (IMU
    # initialisation, VIBA 1/2, scale refinement, inertial map merge). Nothing
    # counts (c), so patch 0005 adds a counter there and the getter reports
    # (a), (b), (c), never the local-BA counter.
    patch = (SCRIPTS.parent / "patches" / "orbslam3" / "0005-system-getter-for-map-change.patch").read_text()
    files = re.split(r"^diff --git ", patch, flags=re.M)[1:]
    by_file = {f.split()[0][2:]: f for f in files}
    added = lambda f: [l[1:] for l in by_file[f].splitlines() if l.startswith("+") and not l.startswith("+++")]
    code = [l for f in by_file for l in added(f) if not l.strip().startswith("//")]
    assert not any("GetMapChangeIndex" in l or "mnMapChange" in l for l in code), "local-BA counter"
    # (c): the counter is incremented inside Map::ApplyScaledRotation
    map_cc = by_file["src/Map.cc"]
    hunks = re.split(r"^@@", map_cc, flags=re.M)[1:]
    inc = [h for h in hunks if "ApplyScaledRotation" in h
           and any(l.startswith("+") and "++" in l for l in h.splitlines())]
    assert inc, "no counter incremented in Map::ApplyScaledRotation"
    # the getter reports all three
    system_cc = "\n".join(added("src/System.cc"))
    for what in ("GetId()", "GetInitKFid()", "GetLastBigChangeIdx()", "GetScaledRotationIdx()"):
        assert what in system_cc, what


def test_orbslam3_patch_0005_also_counts_the_full_inertial_ba_map_update():
    # Measured in step-3 (investigation, instrumented copy, 12 inertial runs):
    # LocalMapping::InitializeIMU moves the map twice. First
    # ApplyScaledRotation (counted), then, 0.05-0.85 s later, the full
    # inertial BA's "Updating map" block replaces every keyframe pose with the
    # BA result. The big jumps (1.2-22 m) all came one frame after the second,
    # which nothing counted, so the mark came up to 0.85 s early. Counting the
    # end of InitializeIMU too: 38 of 45 jumps on a mark, none unmarked.
    patch = (SCRIPTS.parent / "patches" / "orbslam3" / "0005-system-getter-for-map-change.patch").read_text()
    files = re.split(r"^diff --git ", patch, flags=re.M)[1:]
    by_file = {f.split()[0][2:]: f for f in files}
    lm = by_file.get("src/LocalMapping.cc")
    assert lm, "patch 0005 does not touch LocalMapping.cc"
    hunks = re.split(r"^@@", lm, flags=re.M)[1:]
    # the increment sits in InitializeIMU (hunk header names the function),
    # right before the map's own IncreaseChangeIndex at its end
    hits = [h for h in hunks if "InitializeIMU" in h.splitlines()[0]
            and any(l.startswith("+") and "IncreaseScaledRotationIdx()" in l for l in h.splitlines())]
    assert hits, "InitializeIMU's map update is not counted"
    body = hits[0].splitlines()
    i = next(k for k, l in enumerate(body) if l.startswith("+") and "IncreaseScaledRotationIdx()" in l)
    assert any("IncreaseChangeIndex" in l for l in body[i + 1:i + 3]), "not at the end of InitializeIMU"
    assert "IncreaseScaledRotationIdx" in "\n".join(l for l in by_file["include/Map.h"].splitlines() if l.startswith("+"))
    # self-review: the definition must be in the patch too (else only the
    # ORB-SLAM3 link fails), taking the map's mutex like the getter
    map_cc = "\n".join(l[1:] for l in by_file["src/Map.cc"].splitlines() if l.startswith("+"))
    body = map_cc.split("void Map::IncreaseScaledRotationIdx()", 1)
    assert len(body) == 2, "Map.cc does not define IncreaseScaledRotationIdx"
    fn = body[1].split("}", 1)[0]
    assert "unique_lock<mutex> lock(mMutexMap);" in fn and "mnScaledRotationIdx++" in fn


def test_interrupted_vocabulary_unpack_does_not_block_the_next_run(orb_world, tmp_path):
    # Review finding (step-2): the unpack wrote Vocabulary/ORBvoc.txt.partial
    # INSIDE the source tree; upstream's .gitignore does not ignore it (it has
    # an extension), so after an interrupted unpack the hand-edit check
    # stopped every later run with an advice that cannot remove it.
    fakebin = tmp_path / "fakebin"
    fakebin.mkdir()
    (fakebin / "tar").write_text("#!/bin/sh\necho 'half a vocabulary'\nexit 1\n")
    (fakebin / "tar").chmod(0o755)
    env = dict(orb_world["env"], PATH=f"{fakebin}:/usr/bin:/bin")
    r = run(["bash", SCRIPT], env=env, timeout=300)
    assert r.returncode != 0
    r = setup(orb_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert (orb_src(orb_world) / "Vocabulary" / "ORBvoc.txt").read_text() == "fake vocabulary\n"


# ---- kind=archive (step-3: the ROS 2 Jazzy binary archive) -------------------
# Spec (ROADMAP step-3, rule 9): packages.ros.org is not reachable from the
# baseline machine, so ROS 2 Jazzy comes from the official release archive on
# github.com/ros2/ros2 (ros2-jazzy-<date>-linux-noble-amd64.tar.bz2, one
# top-level directory ros2-linux/). Pinned by URL + sha256 (the release has no
# published checksum, like EuRoC: the first download's hash is the reference),
# unpacked to third_party/opt/<name>/ without its top-level directory; the
# apt packages it needs at run time are listed in a file next to the lock.
import hashlib
import tarfile


def make_archive(path, top="fake-linux", body="echo fake ros\n"):
    src = path.parent / ("content-" + path.name)
    if src.exists():
        shutil.rmtree(src)
    (src / top).mkdir(parents=True)
    (src / top / "setup.bash").write_text(body)
    (src / top / "lib").mkdir()
    (src / top / "lib" / "libfake.so").write_text("not really\n")
    with tarfile.open(path, "w:bz2") as t:
        t.add(src / top, arcname=top)
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def arc_world(tmp_path):
    arc = tmp_path / "srv" / "fake-linux-noble-amd64.tar.bz2"
    arc.parent.mkdir()
    sha = make_archive(arc)
    apt = tmp_path / "fakeros.apt"
    apt.write_text("# runtime packages, one per line\n\n")
    lock = tmp_path / "third_party.lock"
    lock.write_text(f"fakeros kind=archive url=file://{arc} sha256={sha} "
                    f"apt_file={apt.name} check=setup.bash\n")
    w = {"root": tmp_path, "arc": arc, "sha": sha, "lock": lock, "apt": apt,
         "tp": tmp_path / "third_party"}
    w["env"] = {"LEARN_SLAM_LOCK": str(lock), "LEARN_SLAM_THIRD_PARTY": str(w["tp"]),
                "LEARN_SLAM_PATCHES": str(tmp_path / "patches")}
    return w


def test_archive_kind_downloads_checks_and_unpacks_without_top_dir(arc_world):
    r = setup(arc_world)
    assert r.returncode == 0, r.stdout + r.stderr
    root = arc_world["tp"] / "opt" / "fakeros"
    assert (root / "setup.bash").read_text() == "echo fake ros\n"
    assert (root / "lib" / "libfake.so").exists()
    assert not (root / "fake-linux").exists()
    assert "[build] fakeros" in r.stdout


def test_archive_second_run_skips(arc_world):
    assert setup(arc_world).returncode == 0
    marker = arc_world["tp"] / "opt" / "fakeros" / "setup.bash"
    mtime = marker.stat().st_mtime_ns
    r = setup(arc_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[skip] fakeros" in r.stdout
    assert marker.stat().st_mtime_ns == mtime


def test_archive_with_wrong_sha256_fails_loud_and_installs_nothing(arc_world):
    bad = "0" * 64
    arc_world["lock"].write_text(arc_world["lock"].read_text().replace(arc_world["sha"], bad))
    r = setup(arc_world)
    assert r.returncode == 1, r.stdout + r.stderr
    assert "sha256" in r.stderr and arc_world["sha"] in r.stderr
    assert not (arc_world["tp"] / "opt" / "fakeros").exists()


def test_archive_missing_check_file_is_unpacked_again(arc_world):
    assert setup(arc_world).returncode == 0
    (arc_world["tp"] / "opt" / "fakeros" / "setup.bash").unlink()
    r = setup(arc_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] fakeros" in r.stdout
    assert (arc_world["tp"] / "opt" / "fakeros" / "setup.bash").exists()


def test_archive_new_release_replaces_old_tree(arc_world, tmp_path):
    # a new ROS 2 release has a new file name (it carries the date)
    assert setup(arc_world).returncode == 0
    new = arc_world["arc"].with_name("fake-linux-noble-amd64-v2.tar.bz2")
    new_sha = make_archive(new, body="echo new ros\n")
    arc_world["lock"].write_text(arc_world["lock"].read_text()
                                 .replace(arc_world["sha"], new_sha)
                                 .replace(arc_world["arc"].name, new.name))
    r = setup(arc_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert (arc_world["tp"] / "opt" / "fakeros" / "setup.bash").read_text() == "echo new ros\n"


def test_archive_apt_file_package_missing_fails_with_hint(arc_world):
    arc_world["apt"].write_text("learn-slam-no-such-package-xyz\n")
    r = setup(arc_world)
    assert r.returncode == 1
    assert "apt-get install" in r.stderr and "learn-slam-no-such-package-xyz" in r.stderr


def test_archive_cached_download_with_other_sha256_is_not_used(arc_world):
    # same URL, lock changed: the kept download no longer matches -> stop,
    # never quietly download again or unpack the old file
    assert setup(arc_world).returncode == 0
    arc_world["lock"].write_text(arc_world["lock"].read_text().replace(arc_world["sha"], "1" * 64))
    r = setup(arc_world)
    assert r.returncode == 1 and "Delete" in r.stderr


def test_archive_lock_errors(arc_world):
    arc_world["lock"].write_text(arc_world["lock"].read_text().replace("sha256=", "sha=", 1))
    r = setup(arc_world)
    assert r.returncode == 1 and "sha256" in r.stderr


def test_real_lock_pins_ros2_jazzy_archive():
    lock = SCRIPTS / "third_party.lock"
    lines = [l for l in lock.read_text().splitlines() if l.startswith("ros2 ")]
    assert len(lines) == 1
    f = dict(x.split("=", 1) for x in lines[0].split()[1:])
    assert f["kind"] == "archive"
    assert re.fullmatch(r"[0-9a-f]{64}", f["sha256"])
    assert "jazzy" in f["url"] and f["url"].startswith("https://github.com/ros2/ros2/releases/download/")
    apt = SCRIPTS / f["apt_file"]
    pkgs = [l.strip() for l in apt.read_text().splitlines() if l.strip() and not l.startswith("#")]
    assert pkgs and all(re.fullmatch(r"[a-z0-9][a-z0-9.+-]+", p) for p in pkgs)


# ---- step-4: kind=source (PX4, px4_msgs), pip venv=, cmake prefix= ------------
# Spec (ROADMAP step-4): PX4-Autopilot pinned at v1.17.0 (commit d6f12ad1...)
# WITH its submodules; px4_msgs pinned on release/1.17; Micro-XRCE-DDS-Agent
# pinned at a commit (v2.4.3, the version PX4's uxrce_dds.md gives for Jazzy).
# PX4 and px4_msgs are not CMake installs: PX4 is built by `make px4_sitl`
# inside its own tree, px4_msgs by the ROS 2 build. So kind=source only
# fetches (and patches): third_party/src/<name> at the pinned commit, every
# submodule at the commit the superproject records (submodules=recursive).
# PX4's Python build tools go into their own venv (venv=), never into the
# evo .venv. The agent's superbuild installs its own Fast DDS; it must not
# land in third_party/install/, where it could shadow ROS 2's (prefix=).

def make_repo(path, files, msg="v1"):
    path.mkdir(parents=True)
    for k, v in files.items():
        (path / k).write_text(v)
    git("init", "-q", "-b", "main", cwd=path)
    git("add", ".", cwd=path)
    git("commit", "-q", "-m", msg, cwd=path)
    git("config", "uploadpack.allowAnySHA1InWant", "true", cwd=path)
    return subprocess.run(["git", "rev-parse", "HEAD"], cwd=path, check=True,
                          capture_output=True, text=True).stdout.strip()


# local file:// submodules are refused by default since git 2.38.1
FILE_PROTOCOL = {"GIT_CONFIG_COUNT": "1", "GIT_CONFIG_KEY_0": "protocol.file.allow",
                 "GIT_CONFIG_VALUE_0": "always"}


@pytest.fixture
def src_world(tmp_path):
    sub = tmp_path / "srv" / "sublib"
    sub_commit = make_repo(sub, {"sub.h": "int sub = 1;\n"})
    sup = tmp_path / "srv" / "autopilot"
    make_repo(sup, {"main.c": "int main(void) { return 0; }\n"})
    subprocess.run(["git", "-c", "protocol.file.allow=always", "submodule", "add", "-q",
                    f"file://{sub}", "ext/sublib"], cwd=sup, check=True, capture_output=True)
    git("commit", "-q", "-m", "add submodule", cwd=sup)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=sup, check=True,
                            capture_output=True, text=True).stdout.strip()
    lock = tmp_path / "third_party.lock"
    lock.write_text(f"autopilot kind=source url=file://{sup} commit={commit} "
                    "submodules=recursive apt=\n")
    w = {"root": tmp_path, "sup": sup, "sub": sub, "commit": commit,
         "sub_commit": sub_commit, "lock": lock, "tp": tmp_path / "third_party",
         "patches": tmp_path / "patches"}
    w["env"] = {"LEARN_SLAM_LOCK": str(lock), "LEARN_SLAM_THIRD_PARTY": str(w["tp"]),
                "LEARN_SLAM_PATCHES": str(w["patches"]), **FILE_PROTOCOL}
    return w


def src_dir(w):
    return w["tp"] / "src" / "autopilot"


def head_of(path):
    return subprocess.run(["git", "rev-parse", "HEAD"], cwd=path, capture_output=True,
                          text=True).stdout.strip()


def test_source_kind_fetches_commit_and_submodules_and_installs_nothing(src_world):
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert head_of(src_dir(src_world)) == src_world["commit"]
    assert (src_dir(src_world) / "ext" / "sublib" / "sub.h").read_text() == "int sub = 1;\n"
    assert head_of(src_dir(src_world) / "ext" / "sublib") == src_world["sub_commit"]
    assert not (src_world["tp"] / "install").exists() or not any((src_world["tp"] / "install").iterdir())
    assert "[build] autopilot" in r.stdout


def test_source_kind_second_run_skips(src_world):
    assert setup(src_world).returncode == 0
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[skip] autopilot" in r.stdout


def test_source_kind_uninitialised_submodule_is_fetched_again(src_world):
    assert setup(src_world).returncode == 0
    subprocess.run(["git", "submodule", "deinit", "-q", "-f", "ext/sublib"],
                   cwd=src_dir(src_world), check=True, capture_output=True)
    assert not (src_dir(src_world) / "ext" / "sublib" / "sub.h").exists()
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] autopilot" in r.stdout
    assert (src_dir(src_world) / "ext" / "sublib" / "sub.h").exists()


def test_source_kind_submodule_moved_by_hand_fails_loud(src_world):
    assert setup(src_world).returncode == 0
    sm = src_dir(src_world) / "ext" / "sublib"
    (sm / "sub.h").write_text("int sub = 2;\n")
    git("commit", "-q", "-am", "local change", cwd=sm)
    r = setup(src_world)
    assert r.returncode == 1, r.stdout + r.stderr
    assert "ext/sublib" in r.stderr and src_world["sub_commit"][:12] in r.stderr


def test_source_kind_hand_edit_without_patch_fails_loud(src_world):
    assert setup(src_world).returncode == 0
    (src_dir(src_world) / "main.c").write_text("int main(void) { return 1; }\n")
    r = setup(src_world)
    assert r.returncode == 1
    assert "main.c" in r.stderr and "patch" in r.stderr


def test_source_kind_applies_patch_and_new_patch_reruns(src_world):
    d = src_world["patches"] / "autopilot"
    d.mkdir(parents=True)
    (d / "0001-exit-code.patch").write_text(
        "--- a/main.c\n+++ b/main.c\n@@ -1 +1 @@\n"
        "-int main(void) { return 0; }\n+int main(void) { return 3; }\n")
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "return 3" in (src_dir(src_world) / "main.c").read_text()
    r = setup(src_world)
    assert "[skip] autopilot" in r.stdout
    (d / "0002-comment.patch").write_text(
        "--- a/main.c\n+++ b/main.c\n@@ -1 +1,2 @@\n"
        "+/* patched */\n int main(void) { return 3; }\n")
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "[build] autopilot" in r.stdout


def test_source_kind_without_submodules_key_leaves_them_out(src_world):
    src_world["lock"].write_text(src_world["lock"].read_text().replace(" submodules=recursive", ""))
    r = setup(src_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert not (src_dir(src_world) / "ext" / "sublib" / "sub.h").exists()


def test_source_kind_bad_submodules_value_is_a_lock_error(src_world):
    src_world["lock"].write_text(src_world["lock"].read_text().replace("=recursive", "=yes"))
    r = setup(src_world)
    assert r.returncode == 1 and "submodules" in r.stderr


def test_pip_kind_venv_key_makes_its_own_venv(world, tmp_path):
    req = world["root"] / "req-empty.txt"
    req.write_text("# nothing to install\n")
    world["lock"].write_text(f"tools kind=pip requirements={req.name} venv=tools-venv apt=\n")
    default = tmp_path / "default-venv"
    env = dict(world["env"], LEARN_SLAM_VENV=str(default))
    r = run(["bash", SCRIPT], env=env, timeout=300)
    assert r.returncode == 0, r.stdout + r.stderr
    assert (world["tp"] / "opt" / "tools-venv" / "bin" / "python").exists()
    assert not default.exists()
    r = run(["bash", SCRIPT], env=env, timeout=300)
    assert "[skip] tools" in r.stdout


@pytest.mark.parametrize("bad", ["../x", "/abs", "a/b", ""])
def test_pip_and_cmake_dir_keys_must_be_plain_names(world, bad):
    req = world["root"] / "req-empty.txt"
    req.write_text("\n")
    world["lock"].write_text(f"tools kind=pip requirements={req.name} venv={bad} apt=\n")
    r = setup(world)
    assert r.returncode == 1 and "venv" in r.stderr


def test_cmake_kind_prefix_key_installs_outside_the_shared_prefix(world):
    world["lock"].write_text(world["lock"].read_text().replace(" apt=", " prefix=fake-agent apt="))
    r = setup(world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert (world["tp"] / "opt" / "fake-agent" / "include" / "fakelib.h").exists()
    assert not installed_header(world).exists()
    r = setup(world)
    assert "[skip] fakelib" in r.stdout


def test_real_lock_pins_px4_px4_msgs_and_xrce_agent():
    lock = SCRIPTS / "third_party.lock"
    rows = {}
    for l in lock.read_text().splitlines():
        if l and not l.startswith("#"):
            name, *kv = l.split()
            rows[name] = dict(x.split("=", 1) for x in kv)
    px4 = rows["px4"]
    assert px4["kind"] == "source" and px4["submodules"] == "recursive"
    assert px4["url"] == "https://github.com/PX4/PX4-Autopilot"
    assert px4["commit"] == "d6f12ad1c4f70ad3230afd7d86e971421e02fef4"  # v1.17.0
    msgs = rows["px4_msgs"]
    assert msgs["kind"] == "source" and msgs["url"] == "https://github.com/PX4/px4_msgs"
    assert re.fullmatch(r"[0-9a-f]{40}", msgs["commit"])
    agent = rows["xrce_agent"]
    assert agent["kind"] == "cmake"
    assert agent["url"] == "https://github.com/eProsima/Micro-XRCE-DDS-Agent"
    assert agent["commit"] == "73622810d984349b80bbac0ef55fc0b694d62222"  # v2.4.3
    assert agent.get("prefix") and agent["prefix"] != "install"
    py = rows["px4py"]
    assert py["kind"] == "pip" and py.get("venv")
    req = SCRIPTS / py["requirements"]
    pins = [l.split("#")[0].strip() for l in req.read_text().splitlines()]
    pins = [p for p in pins if p]
    assert pins and all(re.fullmatch(r"[A-Za-z0-9_.\-\[\]]+==[A-Za-z0-9_.+\-]+", p) for p in pins), pins
    names = {p.split("==")[0].lower().replace("_", "-") for p in pins}
    # what PX4 v1.17.0's Tools/setup/requirements.txt asks for (the build tools)
    for need in ("empy", "jinja2", "kconfiglib", "pyros-genmsg", "pyyaml", "jsonschema",
                 "nunavut", "numpy", "packaging", "toml", "lark"):
        assert need in names, need
    empy = next(p for p in pins if p.lower().startswith("empy=="))
    assert empy.split("==")[1].startswith("3."), "PX4 needs empy < 4"


def test_real_lock_pins_ros_gz_and_what_it_needs_from_jazzy_releases():
    # ros_gz is not in the ROS 2 Jazzy binary archive; it is built from
    # source (scripts/build_ros_gz.sh) at the versions ROS Jazzy releases
    # (ros/rosdistro jazzy/distribution.yaml, checked 2026-12-26), against
    # the system's Gazebo Harmonic (the vendor packages find it and skip
    # their own build).
    lock = SCRIPTS / "third_party.lock"
    rows = {}
    for l in lock.read_text().splitlines():
        if l and not l.startswith("#"):
            name, *kv = l.split()
            rows[name] = dict(x.split("=", 1) for x in kv)
    want = {
        "gz_tools_vendor": ("https://github.com/gazebo-release/gz_tools_vendor", "192128159739e49143c2fa31d5be59c71f285ddb"),
        "gz_msgs_vendor": ("https://github.com/gazebo-release/gz_msgs_vendor", "6016bae281f2196e3522e0d2b0729eed9f4b5402"),
        "gz_transport_vendor": ("https://github.com/gazebo-release/gz_transport_vendor", "01d9b13d589d4e9f36638228ee79a4b3dd402f4c"),
        "actuator_msgs": ("https://github.com/rudislabs/actuator_msgs", "4594004f568b81aa5222c02f4784e6be6baa81ba"),
        "gps_umd": ("https://github.com/swri-robotics/gps_umd", "b1126e493ae87f0d1769c6fbfe8f1ae9f7709e62"),
        "marine_msgs": ("https://github.com/apl-ocean-engineering/marine_msgs", "14bddb417a51767600e3feada3bc7fc378d0e6f9"),
        "vision_msgs": ("https://github.com/ros-perception/vision_msgs", "e77fa2d97d69abaaa546592892d2d5d16cec9977"),
        "ros_gz": ("https://github.com/gazebosim/ros_gz", "b87d7523400a695a10d47ca7b8cb5fa86d5b8d9d"),
    }
    for name, (url, commit) in want.items():
        assert rows[name]["kind"] == "source", name
        assert (rows[name]["url"], rows[name]["commit"]) == (url, commit), name
    # Gazebo Harmonic itself comes from apt (packages.osrfoundation.org, as
    # PX4's Tools/setup/ubuntu.sh installs it): listed next to the lock
    apt = SCRIPTS / rows["px4"]["apt_file"]
    pkgs = [l.split("#")[0].strip() for l in apt.read_text().splitlines()]
    assert "gz-harmonic" in pkgs and "cppzmq-dev" in pkgs


def test_build_ros_gz_fails_with_hint_when_a_source_is_missing(tmp_path):
    r = run(["bash", SCRIPTS / "build_ros_gz.sh"], env={"LEARN_SLAM_THIRD_PARTY": str(tmp_path)})
    assert r.returncode == 1
    assert "setup_third_party.sh" in r.stderr and "gz_tools_vendor" in r.stderr


# ---- step-15: kind=cmake subdir= (OpenVINS builds from ov_msckf/, which
# reaches ../ov_core and ../ov_init on its own) ---------------------------
@pytest.fixture
def sub_world(world):
    up = world["upstream"]
    (up / "pkg").mkdir()
    (up / "pkg" / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.16)\nproject(subpkg NONE)\n"
        "install(FILES ${CMAKE_SOURCE_DIR}/../shared.h DESTINATION include)\n")
    (up / "shared.h").write_text("#pragma once\nint shared_version = 1;\n")
    git("add", ".", cwd=up)
    git("commit", "-q", "-m", "subdir", cwd=up)
    commit = subprocess.run(["git", "rev-parse", "HEAD"], cwd=up, check=True,
                            capture_output=True, text=True).stdout.strip()
    world["lock"].write_text(f"subpkg kind=cmake url=file://{up} commit={commit} subdir=pkg apt=\n")
    world["commit"] = commit
    return world


def test_cmake_subdir_configures_from_that_directory(sub_world):
    r = setup(sub_world)
    assert r.returncode == 0, r.stdout + r.stderr
    assert (sub_world["tp"] / "install" / "include" / "shared.h").read_text().endswith("shared_version = 1;\n")
    r = setup(sub_world)
    assert r.returncode == 0 and "[skip] subpkg" in r.stdout, r.stdout + r.stderr


def test_changing_subdir_rebuilds(sub_world):
    assert setup(sub_world).returncode == 0
    up = sub_world["upstream"]
    (up / "other").mkdir()
    (up / "other" / "CMakeLists.txt").write_text((up / "pkg" / "CMakeLists.txt").read_text())
    git("add", ".", cwd=up)
    git("commit", "-q", "-m", "other", cwd=up)
    # same commit, other subdir: the stamp must not match
    sub_world["lock"].write_text(sub_world["lock"].read_text().replace("subdir=pkg", "subdir=pkg/."))
    r = setup(sub_world)
    assert r.returncode == 0 and "[build] subpkg" in r.stdout, r.stdout + r.stderr


@pytest.mark.parametrize("bad", ["/abs", "../up", "a/../../b", "", "pkg/missing"])
def test_bad_or_missing_subdir_fails_loud(sub_world, bad):
    sub_world["lock"].write_text(sub_world["lock"].read_text().replace("subdir=pkg", f"subdir={bad}"))
    r = setup(sub_world)
    assert r.returncode != 0 and "subdir" in r.stderr, r.stdout + r.stderr


def test_subdir_is_only_for_kind_cmake(world):
    world["lock"].write_text(world["lock"].read_text().replace("kind=cmake", "kind=source").replace(" cmake=-DFOO=1", " subdir=x"))
    r = setup(world)
    assert r.returncode != 0 and "subdir" in r.stderr, r.stdout + r.stderr


def test_real_lock_pins_openvins_without_ros():
    lock = (SCRIPTS / "third_party.lock").read_text()
    line = next(l for l in lock.splitlines() if l.startswith("openvins "))
    # master of 2025-11-30: v2.7 (2023) predates the Ceres 2.2 fix (676042f)
    assert "commit=69488123ed9362dd44b6f28e7f4680abbff1442b" in line
    assert "subdir=ov_msckf" in line and "-DENABLE_ROS=OFF" in line and "deps=ceres" in line
    for p in ("libboost-filesystem-dev", "libboost-thread-dev", "libopencv-dev"):
        assert p in line, p
    # review: no version-suffixed package names (those exist on one Ubuntu release only)
    assert "1.83" not in line

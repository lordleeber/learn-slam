"""Spec for scripts/build_px4_sitl.sh (ROADMAP step-4).

PX4 v1.17.0 is fetched by setup_third_party.sh (kind=source) into
third_party/src/px4 and built in its own tree with `make px4_sitl_default`
(PX4's documented SITL build), using the Python build tools of the px4py
venv (third_party/opt/px4-venv), never the evo .venv or the system Python.
Output: build/px4_sitl_default/bin/px4 inside the PX4 tree.
--require-gz: the Gazebo bridge module (bin/px4-gz_bridge) must have been
built too; PX4's CMake silently leaves it out when gz-transport/gz-sim are
not found ("Gazebo simulation bridge module disabled"), and a SITL without it
would only fail later, when the gz_* airframe starts.
Fail loud with a hint naming the setup step when an input is missing.
"""
import os
import stat

import pytest

from conftest import SCRIPTS, run

SCRIPT = SCRIPTS / "build_px4_sitl.sh"

MAKEFILE = """\
px4_sitl_default:
\tmkdir -p build/px4_sitl_default/bin
\tcommand -v python3 > build/px4_sitl_default/python_used
\tprintf '#!/bin/sh\\necho fake px4\\n' > build/px4_sitl_default/bin/px4
\tchmod +x build/px4_sitl_default/bin/px4
\t$(if $(FAKE_GZ),touch build/px4_sitl_default/bin/px4-gz_bridge,true)
"""


@pytest.fixture
def px4(tmp_path):
    src = tmp_path / "px4"
    src.mkdir()
    (src / "Makefile").write_text(MAKEFILE)
    venv = tmp_path / "px4-venv"
    (venv / "bin").mkdir(parents=True)
    py = venv / "bin" / "python3"
    py.write_text("#!/bin/sh\nexec /usr/bin/python3 \"$@\"\n")
    py.chmod(py.stat().st_mode | stat.S_IEXEC)
    return {"src": src, "venv": venv,
            "env": {"PX4_DIR": str(src), "PX4_VENV": str(venv), "JOBS": "2"}}


def build(px4, *args, **env):
    return run(["bash", SCRIPT, *args], env=dict(px4["env"], **env), timeout=120)


def test_builds_with_the_px4_venv_python(px4):
    r = build(px4)
    assert r.returncode == 0, r.stdout + r.stderr
    out = px4["src"] / "build" / "px4_sitl_default"
    assert (out / "bin" / "px4").exists()
    assert (out / "python_used").read_text().strip() == str(px4["venv"] / "bin" / "python3")
    assert str(out / "bin" / "px4") in r.stdout


def test_missing_px4_tree_fails_with_setup_hint(px4, tmp_path):
    r = build(px4, PX4_DIR=str(tmp_path / "nope"))
    assert r.returncode == 1
    assert "setup_third_party.sh px4" in r.stderr


def test_missing_venv_fails_with_setup_hint(px4, tmp_path):
    r = build(px4, PX4_VENV=str(tmp_path / "nope"))
    assert r.returncode == 1
    assert "setup_third_party.sh px4py" in r.stderr


def test_make_that_leaves_no_binary_fails(px4):
    (px4["src"] / "Makefile").write_text("px4_sitl_default:\n\ttrue\n")
    r = build(px4)
    assert r.returncode == 1 and "bin/px4" in r.stderr


def test_require_gz_without_bridge_fails_and_says_why(px4):
    r = build(px4, "--require-gz")
    assert r.returncode == 1
    assert "gz_bridge" in r.stderr and "Gazebo" in r.stderr


def test_require_gz_with_bridge_passes(px4):
    r = build(px4, "--require-gz", FAKE_GZ="1")
    assert r.returncode == 0, r.stdout + r.stderr


def test_unknown_argument_is_a_usage_error(px4):
    assert build(px4, "--bogus").returncode == 2

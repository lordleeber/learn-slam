"""Spec for scripts/ros2_env.sh's python3.12 shim (step-3 self-review).

When python3 is not 3.12 the script puts a python3 -> python3.12 link first
on PATH. Review: the link lived in ${TMPDIR:-/tmp}/learn-slam-pyshim-<uid>,
made with mkdir -p, which accepts a folder another local user created first
(and can then swap the link: their program runs as python3 for this user).
The shim belongs in a folder only this checkout writes: third_party/opt/pyshim.
"""
import os

from conftest import REPO, SCRIPTS, run


def test_shim_lives_in_the_repo_not_in_a_shared_tmp(tmp_path):
    ros = tmp_path / "ros"
    ros.mkdir()
    (ros / "setup.bash").write_text("true\n")
    fake = tmp_path / "bin"
    fake.mkdir()
    (fake / "python3").write_text("#!/bin/sh\necho 3.13\n")
    (fake / "python3").chmod(0o755)
    trap = tmp_path / "tmp"
    (trap / f"learn-slam-pyshim-{os.getuid()}").mkdir(parents=True)   # someone made it first
    env = {"LEARN_SLAM_ROS2": str(ros), "TMPDIR": str(trap), "PATH": f"{fake}:/usr/bin:/bin"}
    r = run(["bash", "-c", f'source "{SCRIPTS / "ros2_env.sh"}" && echo "${{PATH%%:*}}" && readlink "${{PATH%%:*}}/python3"'],
            env=env)
    assert r.returncode == 0, r.stderr
    first, target = r.stdout.split()
    assert first == str(REPO / "third_party" / "opt" / "pyshim")
    assert target.endswith("python3.12")
    assert not (trap / f"learn-slam-pyshim-{os.getuid()}" / "python3").exists()

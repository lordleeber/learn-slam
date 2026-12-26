"""Spec for scripts/sitl_common.sh (shared by run_sitl_gps_square.sh and
run_sitl_perfect_ev_hold.sh).

- kill_group stops a group that was asked to stop right after it was
  started: `( exec setsid prog ) &` only becomes a group once setsid has
  run, and a run whose world crashed at once stopped its flight node in
  that instant (2026-12-26: the node kept running, the script waited on it).
- start_gz_world starts the world again when it dies before its clock topic
  appears (gz-sim 8.16.0 crashed once in getenv() in its first second), up
  to 3 tries, and writes the count to <run>/gz_start_attempts; a world that
  never comes up and does not die is not retried.
Gazebo is replaced by a fake `gz` on PATH.
"""
import os
import subprocess
import time

import pytest

from conftest import SCRIPTS

COMMON = os.environ.get("SITL_COMMON", str(SCRIPTS / "sitl_common.sh"))


def bash(script, env=None, timeout=60):
    full = dict(os.environ, **(env or {}))
    return subprocess.run(["bash", "-c", f"set -euo pipefail; source {COMMON}; {script}"],
                          capture_output=True, text=True, env=full, timeout=timeout)


def test_kill_group_right_after_start(tmp_path):
    p = bash(f"( exec setsid sleep 30 ) & g=$!; kill_group $g INT 2; echo $g > {tmp_path}/pid")
    assert p.returncode == 0, p.stderr
    pid = int((tmp_path / "pid").read_text())
    time.sleep(0.3)
    assert subprocess.run(["kill", "-0", str(pid)], capture_output=True).returncode != 0, "sleep still running"


FAKE_GZ = r"""#!/usr/bin/env bash
# fake gz: `gz sim` crashes the first $CRASHES times, then runs; `gz topic -l`
# lists the clock while a running world exists
state=$FAKE_STATE
case $1 in
  sim)
    n=$(( $(cat "$state/starts" 2>/dev/null || echo 0) + 1 )); echo $n > "$state/starts"
    echo "args: $*"
    if (( n <= CRASHES )); then echo "Segmentation fault (fake)"; exit 139; fi
    touch "$state/up"; trap 'rm -f "$state/up"; exit 0' INT TERM
    if [[ ${NEVER_UP:-} == 1 ]]; then rm -f "$state/up"; fi
    while true; do sleep 0.1; done ;;
  topic)
    [[ -e $state/up ]] && echo /world/default/clock; exit 0 ;;
esac
"""


@pytest.fixture
def fake(tmp_path):
    b = tmp_path / "bin"
    b.mkdir()
    (b / "gz").write_text(FAKE_GZ)
    (b / "gz").chmod(0o755)
    st = tmp_path / "state"
    st.mkdir()
    run = tmp_path / "run"
    run.mkdir()
    env = {"PATH": f"{b}:{os.environ['PATH']}", "FAKE_STATE": str(st), "PX4_GZ_WORLDS": str(tmp_path),
           "REPO": str(tmp_path), "PX4_GZ_MODELS": "", "PX4_GZ_PLUGINS": "", "PX4_GZ_SERVER_CONFIG": ""}
    return env, st, run


def start(env, run, extra=""):
    return bash(f'SIM_PGS=(); gz_genv test; rc=0; start_gz_world {run} default {extra} || rc=$?; '
                f'echo "rc=$rc"; for g in "${{SIM_PGS[@]}}"; do kill_group "$g" INT 2; done', env=env)


def test_world_that_crashes_once_is_started_again(fake):
    env, st, run = fake
    p = start({**env, "CRASHES": "1"}, run)
    assert "rc=0" in p.stdout, p.stdout + p.stderr
    assert (run / "gz_start_attempts").read_text().strip() == "2"
    assert (st / "starts").read_text().strip() == "2"
    assert "Segmentation fault" in (run / "gz.try1.log").read_text()


def test_three_crashes_give_up(fake):
    env, st, run = fake
    p = start({**env, "CRASHES": "5"}, run)
    assert "rc=1" in p.stdout, p.stdout + p.stderr
    assert (st / "starts").read_text().strip() == "3"


def test_rendering_flag(fake):
    env, st, run = fake
    p = start({**env, "CRASHES": "0"}, run, "no")
    assert "rc=0" in p.stdout, p.stdout + p.stderr
    assert "--headless-rendering" not in (run / "gz.log").read_text()
    run2 = run.parent / "run2"
    run2.mkdir()
    (st / "starts").unlink()
    p = start({**env, "CRASHES": "0"}, run2)
    assert "--headless-rendering" in (run2 / "gz.log").read_text()


def test_dead_is_false_for_a_group_still_being_made():
    # self-review: start_px4 and the run loops asked `gone` right after the
    # spawn and could call a healthy start failed
    p = bash("declare -F dead >/dev/null || exit 3; ( exec setsid sleep 3 ) & g=$!; if dead $g; then echo dead; else echo alive; fi; "
             "kill_group $g INT 2")
    assert p.returncode == 0, p.stderr
    assert p.stdout.strip() == "alive"


def test_kill_group_reports_a_process_it_could_not_stop(tmp_path):
    # self-review: the single-process fallback returned 0 after KILL without
    # checking; a process that never formed its group and survives must be
    # reported (here: a process that is not a group leader and ignores INT,
    # and `kill` is replaced so that KILL does not reach it)
    p = bash("trap '' INT; sleep 30 & g=$!; kill() { [[ $1 == -KILL ]] && return 0; builtin kill \"$@\"; }; "
             "rc=0; kill_group $g INT 1 || rc=$?; builtin kill -9 $g; echo rc=$rc")
    assert "rc=1" in p.stdout, p.stdout + p.stderr

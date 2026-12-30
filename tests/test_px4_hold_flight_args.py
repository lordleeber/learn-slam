"""tools/px4_hold_flight.py's stick options (ROADMAP step-21): --move
AT:DUR:PITCH:ROLL and --square AT:LEG:STICK become the mission's moves;
a bad or overlapping one is a usage error before anything starts (no ROS
graph is needed for that: argparse exits 2)."""
import json
import subprocess

import pytest

from conftest import REPO

SCRIPT = REPO / "tools" / "px4_hold_flight.py"


def run(*args, tmp_path):
    cmd = f"source {REPO}/scripts/px4_env.sh >/dev/null && exec python3 {SCRIPT} --out {tmp_path / 'f.json'} " \
          + " ".join(args)
    return subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=60)


@pytest.mark.parametrize("args, why", [(("--square", "0:3:0.3", "--move", "1:1:0:0.2"), "overlap"),
                                       (("--square", "0:3"), "AT:LEG:STICK"),
                                       (("--move", "0:3:0.3"), "AT:DUR:PITCH:ROLL"),
                                       (("--move", "0:3:1.5:0"), "[-1, 1]"),
                                       (("--move", "0:0:0.3:0"), "duration")])
def test_a_bad_stick_option_is_a_usage_error(args, why, tmp_path):
    r = run(*args, tmp_path=tmp_path)
    assert r.returncode == 2, r.stdout + r.stderr
    assert why in r.stderr, r.stderr
    assert not (tmp_path / "f.json").exists()

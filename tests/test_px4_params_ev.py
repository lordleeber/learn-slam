"""Spec for scripts/px4_params_ev.sh and scripts/px4_ev.params (ROADMAP
step-5: EKF2_EV_CTRL, EKF2_HGT_REF, EKF2_GPS_CTRL, EKF2_EV_DELAY,
EKF2_EV_NOISE_MD, each value with its reason; the parameter file is in the
repo).

px4_ev.params: one parameter per line, `NAME VALUE  # reason`; every line
has a reason. px4_params_ev.sh prints the values for one variant as
NAME=VALUE lines, which the run script turns into PX4_PARAM_<NAME>
environment variables (PX4's rcS sets them before the airframe):
  --gps boot-off  GPS fusion off from the start (EKF2_GPS_CTRL 0)
  --gps on        GPS fusion on at boot (EKF2_GPS_CTRL 7), cut in flight
  --ev-ctrl N     override EKF2_EV_CTRL (the negative test uses 0)
"""
import re

import pytest

from conftest import REPO, SCRIPTS, run

SCRIPT = SCRIPTS / "px4_params_ev.sh"
PARAMS = SCRIPTS / "px4_ev.params"
PX4 = REPO / "third_party" / "src" / "px4"
ROADMAP_NAMES = {"EKF2_EV_CTRL", "EKF2_HGT_REF", "EKF2_GPS_CTRL", "EKF2_EV_DELAY", "EKF2_EV_NOISE_MD"}


def lines():
    out = []
    for raw in PARAMS.read_text().splitlines():
        if not raw.strip() or raw.lstrip().startswith("#"):
            continue
        out.append(raw)
    return out


def values(*args):
    p = run(["bash", SCRIPT, *args])
    assert p.returncode == 0, p.stderr
    return dict(l.split("=", 1) for l in p.stdout.split())


def test_every_line_has_a_value_and_a_reason():
    for l in lines():
        m = re.fullmatch(r"([A-Z0-9_]+)\s+(-?[0-9.]+)\s+#\s*(.{20,})", l)
        assert m, f"not NAME VALUE # reason (20+ chars): {l!r}"


def test_the_roadmap_parameters_are_all_there():
    names = {l.split()[0] for l in lines()}
    assert ROADMAP_NAMES <= names


@pytest.mark.skipif(not (PX4 / "src").is_dir(), reason="PX4 source not fetched")
def test_every_name_exists_in_px4_v1_17_0():
    src = "".join(p.read_text(errors="ignore") for p in (PX4 / "src").rglob("*")
                  if p.suffix in (".yaml", ".c") and p.is_file())
    for l in lines():
        name = l.split()[0]
        assert re.search(rf"(\b{name}:|PARAM_DEFINE_\w+\({name},)", src), f"{name} not defined in PX4"


def test_boot_off_turns_gps_fusion_off_and_vision_on():
    v = values("--gps", "boot-off")
    assert v["EKF2_GPS_CTRL"] == "0"
    assert v["EKF2_EV_CTRL"] == "15"
    assert v["EKF2_HGT_REF"] == "3"
    assert v["EKF2_EV_DELAY"] == "0"


def test_gps_on_keeps_gps_fusion_for_the_in_flight_cut():
    v = values("--gps", "on")
    assert v["EKF2_GPS_CTRL"] == "7"
    assert v["SYS_FAILURE_EN"] == "1"


def test_ev_ctrl_override():
    assert values("--gps", "boot-off", "--ev-ctrl", "0")["EKF2_EV_CTRL"] == "0"


@pytest.mark.parametrize("args", [[], ["--gps"], ["--gps", "maybe"], ["--gps", "on", "--ev-ctrl", "16"],
                                  ["--gps", "on", "--ev-ctrl", "x"], ["--what"]])
def test_usage_errors(args):
    p = run(["bash", SCRIPT, *args])
    assert p.returncode == 2
    assert "Usage" in p.stderr


# ---- step-17: --slam, the overrides in scripts/px4_ev_slam.params ----
SLAM_PARAMS = SCRIPTS / "px4_ev_slam.params"


def slam_lines():
    return [l for l in SLAM_PARAMS.read_text().splitlines() if l.strip() and not l.lstrip().startswith("#")]


def test_slam_overrides_have_values_and_reasons():
    for l in slam_lines():
        assert re.fullmatch(r"([A-Z0-9_]+)\s+(-?[0-9.]+)\s+#\s*(.{20,})", l), l


@pytest.mark.skipif(not (PX4 / "src").is_dir(), reason="PX4 source not fetched")
def test_slam_names_exist_in_px4_v1_17_0():
    src = "".join(p.read_text(errors="ignore") for p in (PX4 / "src").rglob("*")
                  if p.suffix in (".yaml", ".c") and p.is_file())
    for l in slam_lines():
        name = l.split()[0]
        assert re.search(rf"(\b{name}:|PARAM_DEFINE_\w+\({name},)", src), f"{name} not defined in PX4"


def test_slam_variant():
    v = values("--gps", "on", "--slam")
    # position only: the SLAM node gives no velocity, and ev_yaw_control.cpp
    # refuses EV yaw in an FRD frame while GNSS is fused
    assert v["EKF2_EV_CTRL"] == "3"
    assert v["EKF2_HGT_REF"] == "1"           # GNSS stays the height reference
    assert v["EKF2_GPS_CTRL"] == "7"
    assert v["UXRCE_DDS_SYNCT"] == "0"        # timestamp_sample = Gazebo time = PX4 time
    assert v["SDLOG_PROFILE"] == "3"          # + estimator replay: vehicle_visual_odometry at full rate
    assert v["EKF2_EV_DELAY"] == "0" and v["EKF2_GPS_DELAY"] == "0"
    assert "SYS_FAILURE_EN" in v              # the step-5 lines stay
    assert values("--gps", "on", "--slam", "--ev-ctrl", "0")["EKF2_EV_CTRL"] == "0"   # the control batch
    assert len(values("--gps", "on", "--slam")) == len(set(values("--gps", "on", "--slam")))


def test_without_slam_nothing_changes():
    assert "UXRCE_DDS_SYNCT" not in values("--gps", "on")
    assert values("--gps", "on")["EKF2_EV_CTRL"] == "15"

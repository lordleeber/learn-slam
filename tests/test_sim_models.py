"""Spec for sim/models/x500_stereo (ROADMAP step-4, G10, G13, G14).

- based on PX4's x500 (included, merged), so PX4's x500 airframe parameters
  and its own imu_sensor stay as they are;
- two cameras left/right, the parameters written in the model and the docs:
  640 x 480, 20 Hz, L8, baseline 0.12 m, same orientation;
- an IMU of its own with explicit, non-zero noise AND bias (G10);
- no OdometryPublisher anywhere (G13: it would send the truth to PX4's
  vehicle_visual_odometry and fight the SLAM later);
- a model pose publisher for the truth (the GPS baseline).
"""
import xml.etree.ElementTree as ET

from conftest import REPO

MODEL = REPO / "sim" / "models" / "x500_stereo" / "model.sdf"


def root():
    return ET.parse(MODEL).getroot()


def pose_of(link):
    return [float(v) for v in link.find("pose").text.split()]


def test_includes_x500_merged():
    inc = root().find("model/include")
    assert inc.get("merge") == "true" and inc.find("uri").text.strip() == "x500"


def test_two_cameras_with_the_documented_parameters_and_baseline():
    m = root().find("model")
    cams = {s.get("name"): (l, s) for l in m.findall("link") for s in l.findall("sensor")
            if s.get("type") == "camera"}
    assert set(cams) == {"left", "right"}
    for name, (link, s) in cams.items():
        assert float(s.find("update_rate").text) == 20
        img = s.find("camera/image")
        assert (int(img.find("width").text), int(img.find("height").text)) == (640, 480)
        assert img.find("format").text == "L8"
        assert s.find("topic").text == f"/stereo/{name}/image_raw"
    pl, pr = pose_of(cams["left"][0]), pose_of(cams["right"][0])
    assert pl[1] - pr[1] == 0.12
    assert pl[0] == pr[0] and pl[2] == pr[2] and pl[3:] == pr[3:]
    assert "0.12 m" in MODEL.read_text()      # also written down for readers


def test_own_imu_has_explicit_noise_and_bias():
    imus = [s for s in root().iter("sensor") if s.get("type") == "imu"]
    assert len(imus) == 1 and imus[0].get("name") == "vio_imu"
    noises = list(imus[0].iter("noise"))
    assert len(noises) == 6
    for n in noises:
        assert float(n.find("stddev").text) > 0
        assert float(n.find("dynamic_bias_stddev").text) > 0
        assert float(n.find("dynamic_bias_correlation_time").text) > 0


# Kalibr's imu.yaml for EuRoC's ADIS16448 (the noise the model copies, G10):
# continuous-time white-noise densities and bias random walks.
KALIBR = {"angular_velocity": (1.6968e-4, 1.9393e-5), "linear_acceleration": (2.0e-3, 3.0e-3)}
RATE = 200.0


def test_imu_noise_follows_gazebos_own_formulas():
    # step-16: gz-sensors 8 (src/GaussianNoiseModel.cc, ApplyImpl) adds
    #   white noise N(0, stddev) per sample, and a bias that evolves as
    #   b <- exp(-dt/tau) b + N(0, sigma_b_d),
    #   sigma_b_d^2 = sigma_b^2 tau/2 (1 - exp(-2 dt/tau)) ~= sigma_b^2 dt,
    # so dynamic_bias_stddev (sigma_b) is the random walk's own density,
    # NOT the steady-state stddev. The step-4 model set sigma_rw*sqrt(tau/2)
    # (22x too big with tau = 1000 s): the accelerometer bias wandered
    # 0.4 m/s^2 in 30 s and ORB-SLAM3's stereo-inertial mode did worse than
    # its stereo mode.
    imu = next(s for s in root().iter("sensor") if s.get("type") == "imu")
    assert float(imu.find("update_rate").text) == RATE
    for kind, (density, walk) in KALIBR.items():
        for axis in "xyz":
            n = imu.find(f"imu/{kind}/{axis}/noise")
            assert abs(float(n.find("stddev").text) - density * RATE ** 0.5) < 1e-4 * density * RATE ** 0.5
            tau = float(n.find("dynamic_bias_correlation_time").text)
            sigma_b = float(n.find("dynamic_bias_stddev").text)
            dt = 1 / RATE
            import math
            per_step = math.sqrt(-sigma_b ** 2 * tau / 2 * math.expm1(-2 * dt / tau))
            # one sample's bias step = what a random walk of density `walk` takes in dt
            assert abs(per_step - walk * math.sqrt(dt)) < 1e-3 * walk * math.sqrt(dt), (kind, axis, sigma_b)
            assert tau >= 1000   # long enough to be a random walk over a flight


def test_no_odometry_publisher_and_a_pose_publisher():
    plugins = [p.get("name") for p in root().iter("plugin")]
    assert not any("OdometryPublisher" in (p or "") for p in plugins)
    assert "OdometryPublisher" not in MODEL.read_text().replace("NO OdometryPublisher", "")
    assert "gz::sim::systems::PosePublisher" in plugins


# ---- the airframe (ROADMAP step-4: "建立對應 airframe 並以 PX4_SIM_MODEL 啟動") ----
# PX4 v1.17.0 picks the startup script by PX4_SYS_AUTOSTART from
# ROMFS/px4fmu_common/init.d-posix/airframes/ (only the ones its CMakeLists
# lists are installed). x500_stereo flies with x500's parameters (same body,
# motors, mass within 0.05 kg), so its airframe sets the model and sources
# 4001_gz_x500, the way upstream's 4002_gz_x500_depth does. It comes in as
# a patch to PX4 (patches/px4/), never by hand in third_party/src/px4.
import re
import subprocess

PATCH = REPO / "patches" / "px4" / "0001-airframe-4090-gz-x500-stereo.patch"
PX4_SRC = REPO / "third_party" / "src" / "px4"


def added_files(patch_text):
    return re.findall(r"^\+\+\+ b/(\S+)", patch_text, re.M)


def test_px4_patch_adds_the_stereo_airframe_and_lists_it():
    text = PATCH.read_text()
    files = added_files(text)
    af = "ROMFS/px4fmu_common/init.d-posix/airframes/4090_gz_x500_stereo"
    assert af in files
    assert "ROMFS/px4fmu_common/init.d-posix/airframes/CMakeLists.txt" in files
    body = text.split(f"+++ b/{af}", 1)[1].split("diff --git", 1)[0]
    added = "\n".join(l[1:] for l in body.splitlines() if l.startswith("+"))
    i_model = added.index("PX4_SIM_MODEL=${PX4_SIM_MODEL:=x500_stereo}")
    i_src = added.index(". ${R}etc/init.d-posix/airframes/4001_gz_x500")
    assert i_model < i_src   # 4001's own := must not win
    assert "+\t4090_gz_x500_stereo" in text


def test_px4_patch_applies_to_the_pinned_tree():
    if not (PX4_SRC / ".git").exists():
        import pytest
        pytest.skip("PX4 not fetched")
    fwd = subprocess.run(["git", "-C", PX4_SRC, "apply", "--check", PATCH], capture_output=True)
    rev = subprocess.run(["git", "-C", PX4_SRC, "apply", "-R", "--check", PATCH], capture_output=True)
    assert fwd.returncode == 0 or rev.returncode == 0, fwd.stderr

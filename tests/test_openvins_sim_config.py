"""Spec for sim/openvins/x500_stereo/ (ROADMAP step-20): OpenVINS's settings
for the simulated stereo rig must say what the model says, the same numbers
sim/orbslam3/x500_stereo.yaml gives ORB-SLAM3, so that a difference between
the two engines on the step-18 chain is the engine's, not the calibration's.

- intrinsics and resolution of both cameras = ORB-SLAM3's Camera1/Camera2;
  no distortion;
- T_imu_cam (camera in the IMU frame, R_CtoI and p_CinI) = what
  tools/sim_truth.py builds from the model file (left from frame_offset,
  right from the right camera's link and sensor poses);
- IMU noise = ORB-SLAM3's IMU.Noise*/IMU.*Walk, 200 Hz;
- topics = the bridged Gazebo ones; online calibration off (the numbers are
  exact); the relative includes point at the files beside it.
"""
import importlib.util
import re

import numpy as np
import pytest
import yaml

from conftest import REPO

D = REPO / "sim" / "openvins" / "x500_stereo"
MODEL = REPO / "sim" / "models" / "x500_stereo" / "model.sdf"
ORB = REPO / "sim" / "orbslam3" / "x500_stereo.yaml"


def opencv_yaml(path):
    text = path.read_text().replace("%YAML:1.0", "", 1)
    text = re.sub(r"!!opencv-matrix", "", text)
    return yaml.safe_load(text)


@pytest.fixture(scope="module")
def st():
    spec = importlib.util.spec_from_file_location("sim_truth", REPO / "tools" / "sim_truth.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def T(R, t):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = R, t
    return out


def test_intrinsics_match_orbslam3():
    cam, orb = opencv_yaml(D / "kalibr_imucam_chain.yaml"), opencv_yaml(ORB)
    for k, c in (("cam0", "Camera1"), ("cam1", "Camera2")):
        assert cam[k]["intrinsics"] == [orb[f"{c}.fx"], orb[f"{c}.fy"], orb[f"{c}.cx"], orb[f"{c}.cy"]]
        assert cam[k]["resolution"] == [orb["Camera.width"], orb["Camera.height"]]
        assert cam[k]["distortion_coeffs"] == [0.0] * 4
        assert cam[k]["camera_model"] == "pinhole"


def test_extrinsics_match_the_model(st):
    sdf = MODEL.read_text()
    T_m_imu = T(*st.frame_offset(sdf, "imu"))
    T_m_c0 = T(*st.frame_offset(sdf, "cam0"))
    # the right camera: the same chain as frame_offset's, with its own link and sensor
    Rt = st.compose(st.link_pose(sdf, "stereo_link", "base_link"), st.link_pose(sdf, "right_camera_link", "stereo_link"))
    Rt = st.compose(Rt, st.sensor_pose(sdf, "right_camera_link", "right"))
    T_m_c1 = T(Rt[0] @ st.R_LINK_OPTICAL, Rt[1])
    cam = opencv_yaml(D / "kalibr_imucam_chain.yaml")
    for k, Tc in (("cam0", T_m_c0), ("cam1", T_m_c1)):
        want = np.linalg.inv(T_m_imu) @ Tc
        assert np.allclose(np.array(cam[k]["T_imu_cam"]), want, atol=1e-9), k
    # and the baseline is ORB-SLAM3's Stereo.T_c1_c2
    T_c0_c1 = np.linalg.inv(np.array(cam["cam0"]["T_imu_cam"])) @ np.array(cam["cam1"]["T_imu_cam"])
    assert np.allclose(T_c0_c1[:3, 3], [0.12, 0.0, 0.0])


def test_imu_noise_matches_orbslam3():
    imu, orb = opencv_yaml(D / "kalibr_imu_chain.yaml")["imu0"], opencv_yaml(ORB)
    assert imu["gyroscope_noise_density"] == orb["IMU.NoiseGyro"]
    assert imu["accelerometer_noise_density"] == orb["IMU.NoiseAcc"]
    assert imu["gyroscope_random_walk"] == orb["IMU.GyroWalk"]
    assert imu["accelerometer_random_walk"] == orb["IMU.AccWalk"]
    assert imu["update_rate"] == orb["IMU.Frequency"]


def test_estimator_settings():
    est = opencv_yaml(D / "estimator_config.yaml")
    assert est["max_cameras"] == 2 and est["use_stereo"] is True
    assert est["calib_cam_extrinsics"] is False and est["calib_cam_intrinsics"] is False
    assert est["calib_cam_timeoffset"] is False
    assert est["init_dyn_use"] is False          # static initialiser: waits for the take-off
    # its jerk test is the sample std of the accelerometer over 1 s: in the
    # step-16 bag 0.046-0.051 m/s^2 standing, 0.68-0.85 during PX4's offboard
    # take-off, 2.4-2.8 at the square's corners. EuRoC's 1.5 (hand-held)
    # waited for the first corner (seen 2026-12-30: 5.0 s after leaving the ground),
    # so a pure hover would never initialise it
    assert 0.051 * 3 < est["init_imu_thresh"] < 0.68
    assert (D / est["relative_config_imu"]).is_file() and (D / est["relative_config_imucam"]).is_file()
    cam, imu = opencv_yaml(D / "kalibr_imucam_chain.yaml"), opencv_yaml(D / "kalibr_imu_chain.yaml")
    assert cam["cam0"]["rostopic"] == "/stereo/left/image_raw"
    assert cam["cam1"]["rostopic"] == "/stereo/right/image_raw"
    assert imu["imu0"]["rostopic"] == "/stereo/imu"

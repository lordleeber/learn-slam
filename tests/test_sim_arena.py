"""Spec for the step-16 Gazebo world (sim/worlds/learn_slam_arena.sdf,
sim/models/learn_slam_arena, tools/make_arena_textures.py) and for
tools/sim_truth.py.

World: PX4 v1.17.0's default.sdf (same physics step, sun, spherical
coordinates, so PX4's home and the truth's origin stay those of step-4)
with the grey ground plane replaced by the textured arena: corners for a
feature tracker on every surface the forward camera sees, and no surface
textured like another (repeated patterns give false matches and loops).
Textures: drawn by a script, deterministic, not in git.
Truth: the model pose (base_link, ENU) moved to the frame ORB-SLAM3 reports
(imu = stereo_link, cam0 = the left camera's optical frame), the offsets
read from the model file, and resampled onto Gazebo's 4 ms grid so that
every image stamp has a pose at exactly its time.
"""
import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from conftest import REPO, run_tool

WORLD = REPO / "sim" / "worlds" / "learn_slam_arena.sdf"
ARENA = REPO / "sim" / "models" / "learn_slam_arena" / "model.sdf"
PX4_DEFAULT = REPO / "third_party" / "src" / "px4" / "Tools" / "simulation" / "gz" / "worlds" / "default.sdf"


def test_world_is_px4_default_with_the_arena_instead_of_the_grey_plane():
    w = ET.parse(WORLD).getroot().find("world")
    assert w.get("name") == "learn_slam_arena" == WORLD.stem   # start_gz_world needs name == stem
    assert w.find("physics/max_step_size").text.strip() == "0.004"
    assert w.find("spherical_coordinates/latitude_deg").text.strip() == "47.397971057728974"
    assert [m.get("name") for m in w.findall("model")] == []   # no grey ground plane left
    assert [i.find("uri").text for i in w.findall("include")] == ["model://learn_slam_arena"]
    if PX4_DEFAULT.is_file():
        d = ET.fromstring(PX4_DEFAULT.read_text(encoding="utf-8-sig")).find("world")
        def canon(e):
            e = ET.fromstring(ET.tostring(e))
            for x in e.iter():
                x.tail = None
                x.text = (x.text or "").strip() or None
            return ET.tostring(e)
        for tag in ("physics", "gravity", "magnetic_field", "light", "spherical_coordinates", "scene"):
            assert canon(w.find(tag)) == canon(d.find(tag)), tag


def arena_visuals():
    link = ET.parse(ARENA).getroot().find("model/link")
    return link.findall("visual"), link.findall("collision")


def test_every_arena_surface_but_the_outer_plane_has_its_own_texture_file():
    vis, col = arena_visuals()
    tex = {}
    for v in vis:
        m = v.find("material/pbr/metal/albedo_map")
        if v.get("name") == "ground_outside":
            assert m is None
            continue
        assert m is not None, v.get("name")
        tex[v.get("name")] = m.text.rsplit("/", 1)[1]
    walls = [tex[n] for n in tex if n.startswith("wall_")]
    assert len(walls) == 4 and len(set(walls)) == 4       # no two walls alike
    assert tex["ground"] == "ground.png"
    import importlib.util
    spec = importlib.util.spec_from_file_location("mat", REPO / "tools" / "make_arena_textures.py")
    mat = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mat)
    assert set(tex.values()) <= {f"{n}.png" for n in mat.TEXTURES}
    # every visual has a collision (the drone cannot fly through a pillar)
    assert {c.get("name") for c in col} >= {f"{n}_c" for n in tex if n != "ground"} | {"ground_c"}


def test_pillars_are_east_of_the_square_and_clear_of_it():
    vis, _ = arena_visuals()
    for v in vis:
        if not v.get("name").startswith("pillar_"):
            continue
        x, y, _z = [float(s) for s in v.find("pose").text.split()[:3]]
        sx, _sy, _sz = [float(s) for s in v.find("geometry/box/size").text.split()]
        assert x - sx / 2 > 21, v.get("name")      # the square ends at x = 20 m (+ overshoot)


def test_textures_are_deterministic_and_listed_with_their_hashes(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    assert run_tool("make_arena_textures.py", "--out", a, "--size", 256).returncode == 0
    assert run_tool("make_arena_textures.py", "--out", b, "--size", 256).returncode == 0
    meta = json.loads((a / "textures.json").read_text())
    assert meta == json.loads((b / "textures.json").read_text())
    for f, h in meta["files"].items():
        assert hashlib.sha256((a / f).read_bytes()).hexdigest() == h == hashlib.sha256((b / f).read_bytes()).hexdigest()
    # different textures differ
    assert len(set(meta["files"].values())) == len(meta["files"])


def test_check_says_whether_the_directory_is_up_to_date(tmp_path):
    d = tmp_path / "t"
    assert run_tool("make_arena_textures.py", "--out", d, "--size", 128, "--check").returncode == 1
    assert run_tool("make_arena_textures.py", "--out", d, "--size", 128).returncode == 0
    assert run_tool("make_arena_textures.py", "--out", d, "--size", 128, "--check").returncode == 0
    (d / "ground.png").write_bytes(b"x")
    assert run_tool("make_arena_textures.py", "--out", d, "--size", 128, "--check").returncode == 1
    assert run_tool("make_arena_textures.py", "--out", d, "--size", 256, "--check").returncode == 1


def test_textures_have_corners_at_every_scale(tmp_path):
    from PIL import Image
    d = tmp_path / "t"
    # at the size the world uses (the shape sizes scale with --size, the
    # count with the area, so a smaller texture is sparser)
    assert run_tool("make_arena_textures.py", "--out", d).returncode == 0
    g = np.asarray(Image.open(d / "ground.png"), dtype=float)
    assert g.shape == (4096, 4096)
    assert g.std() > 30                         # contrast
    # no flat area: every tile of 1/64 of the side (0.9 m of the 56 m ground)
    # has texture
    T = 4096 // 64
    tiles = g.reshape(64, T, 64, T).swapaxes(1, 2).reshape(64 * 64, -1)
    assert tiles.std(axis=1).min() > 5


def test_texture_usage_errors(tmp_path):
    assert run_tool("make_arena_textures.py").returncode == 2
    assert run_tool("make_arena_textures.py", "--out", tmp_path, "--size", 10).returncode == 2


# ---- sim_truth.py ----
import importlib.util

_spec = importlib.util.spec_from_file_location("sim_truth", REPO / "tools" / "sim_truth.py")
st = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(st)
MODEL = (REPO / "sim" / "models" / "x500_stereo" / "model.sdf").read_text()


PX4_MODELS = REPO / "third_party" / "src" / "px4" / "Tools" / "simulation" / "gz" / "models"
SEARCH = [REPO / "sim" / "models", PX4_MODELS]


def test_base_link_sits_where_the_merged_includes_put_it(tmp_path):
    # review: /model/<name>/pose is the MODEL frame; x500_stereo includes x500
    # (merged), which includes x500_base (merged) whose own <pose> is
    # 0 0 .24: base_link is 0.24 m above the model frame. Taking the model
    # pose as base_link put the cameras 0.24 m too low (a lever arm that SE(3)
    # cannot remove: ATE 0.111 -> 0.071 m on one replay once fixed).
    (tmp_path / "top").mkdir()
    (tmp_path / "mid").mkdir()
    (tmp_path / "base").mkdir()
    (tmp_path / "top" / "model.sdf").write_text('<sdf version="1.9"><model name="top"><include merge="true"><uri>mid</uri></include>'
                                               '<link name="stereo_link"><pose relative_to="base_link">0.1 0 0.2 0 0 0</pose></link></model></sdf>')
    (tmp_path / "mid" / "model.sdf").write_text('<sdf version="1.9"><model name="mid"><include merge="true"><uri>model://base</uri>'
                                               '<pose>1 0 0 0 0 0</pose></include></model></sdf>')
    (tmp_path / "base" / "model.sdf").write_text('<sdf version="1.9"><model name="base"><pose>0 0 5 0 0 0</pose>'
                                                '<link name="base_link"/></model></sdf>')
    R, t = st.base_link_in_model(tmp_path / "top" / "model.sdf", [tmp_path])
    assert np.allclose(t, [1, 0, 0])      # the include's <pose> replaces the model's own
    (tmp_path / "mid" / "model.sdf").write_text('<sdf version="1.9"><model name="mid"><include merge="true"><uri>model://base</uri>'
                                               '</include></model></sdf>')
    R, t = st.base_link_in_model(tmp_path / "top" / "model.sdf", [tmp_path])
    assert np.allclose(t, [0, 0, 5]) and np.allclose(R, np.eye(3))
    with pytest.raises(st.Fail):
        st.base_link_in_model(tmp_path / "top" / "model.sdf", [tmp_path / "nowhere"])


def test_a_pose_relative_to_an_unexpected_frame_is_refused():
    bad = MODEL.replace('<pose relative_to="base_link">0.12 0 0.242 0 0 0</pose>',
                        '<pose relative_to="rotor_0">0.12 0 0.242 0 0 0</pose>')
    assert bad != MODEL
    with pytest.raises(st.Fail):
        st.frame_offset(bad, "imu", base=(np.eye(3), np.zeros(3)))


@pytest.mark.skipif(not (PX4_MODELS / "x500_base" / "model.sdf").is_file(), reason="PX4 not fetched")
def test_frame_offsets_come_from_the_model_files():
    base = st.base_link_in_model(REPO / "sim" / "models" / "x500_stereo" / "model.sdf", SEARCH)
    assert np.allclose(base[1], [0, 0, 0.24]) and np.allclose(base[0], np.eye(3))
    R, t = st.frame_offset(MODEL, "imu", base=base)
    assert np.allclose(R, np.eye(3)) and np.allclose(t, [0.12, 0, 0.482])
    R, t = st.frame_offset(MODEL, "cam0", base=base)
    assert np.allclose(t, [0.12, 0.06, 0.482])
    # optical z (forward) = body x, optical x (right) = body -y, optical y (down) = body -z
    assert np.allclose(R[:, 2], [1, 0, 0]) and np.allclose(R[:, 0], [0, -1, 0]) and np.allclose(R[:, 1], [0, 0, -1])
    R, t = st.frame_offset(MODEL, "body", base=base)
    assert np.allclose(R, np.eye(3)) and np.allclose(t, [0, 0, 0.24])
    # the same numbers as the ORB-SLAM3 settings file's IMU.T_b_c1
    import re
    txt = (REPO / "sim" / "orbslam3" / "x500_stereo.yaml").read_text()
    data = re.search(r"IMU\.T_b_c1:.*?data:\s*\[([^\]]*)\]", txt, re.S).group(1)
    T = np.array([float(v) for v in data.split(",")]).reshape(4, 4)
    Ri, ti = st.frame_offset(MODEL, "imu", base=base)
    Rc, tc = st.frame_offset(MODEL, "cam0", base=base)
    assert np.allclose(T[:3, :3], Ri.T @ Rc) and np.allclose(T[:3, 3], Ri.T @ (tc - ti))


def test_offset_is_applied_in_the_body_frame():
    q = Rotation.from_euler("z", 90, degrees=True).as_quat()
    p, qq = st.apply_offset(np.array([[1.0, 2.0, 3.0]]), np.array([q]), np.eye(3), np.array([0.12, 0, 0]))
    assert np.allclose(p, [[1.0, 2.12, 3.0]])    # facing +y, 0.12 m ahead is +y
    assert np.allclose(np.abs(qq), np.abs([q]))


def test_resample_hits_the_grid_and_skips_gaps():
    t = np.array([0, 12, 24, 36, 100, 112], dtype=np.int64) * 1_000_000
    p = np.array([[0, 0, 0], [1.2, 0, 0], [2.4, 0, 0], [3.6, 0, 0], [10, 0, 0], [11.2, 0, 0]], float)
    q = Rotation.from_euler("z", [[a] for a in (0, 12, 24, 36, 100, 112)], degrees=True).as_quat()
    g, pp, qq = st.resample(t, p, q, 4_000_000, 30_000_000)
    assert list(g // 1_000_000) == [0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 100, 104, 108, 112]  # 36..100 is a gap
    assert np.allclose(pp[:10, 0], np.arange(0, 37, 4) / 10)
    ang = Rotation.from_quat(qq).as_euler("xyz", degrees=True)[:, 2]
    assert np.allclose(ang[:10], np.arange(0, 37, 4))


def test_cli_reads_a_bag_and_refuses_bad_input(tmp_path):
    assert run_tool("sim_truth.py").returncode == 2
    assert run_tool("sim_truth.py", "--bag", tmp_path, "--out", tmp_path / "x.tum").returncode == 1
    assert run_tool("sim_truth.py", "--bag", tmp_path, "--out", tmp_path / "x.tum", "--grid-ms", "-1").returncode == 2

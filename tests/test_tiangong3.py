"""Tiangong 3 mesh reductions, bind pose, motion and mass distribution against the source URDF."""
import csv
import hashlib
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from roto import collision, kin, load_robot
from roto.retarget.problem import REPO_ROOT


def test_tiangong3_mesh_report():
    """The reduction report covers the shipped meshes and their sampled surface and hull errors."""
    path = REPO_ROOT / "assets/tiangong3"
    with (path / "geometry.csv").open() as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 39
    assert sorted(row["mesh"] for row in rows) == sorted(p.name for p in (path / "meshes").glob("*.STL"))
    for row in rows:
        mesh = path / "meshes" / row["mesh"]
        assert hashlib.sha256(mesh.read_bytes()).hexdigest() == row["asset_sha256"]
        tol = .0005 if mesh.stem.startswith(("ankle_", "wrist_", "left_tcp", "right_tcp")) else .001
        for key in ("max_sample_distance_m", "max_hull_sample_distance_m"):
            assert 0. <= float(row[key]) <= tol, mesh.name
        assert float(row["bounds_max_m"]) == 0.


def tensors(model):
    """Inertias about the centres of mass in the link axes."""
    r = Rotation.from_quat(model.body_iquat, scalar_first=True).as_matrix()
    return (r * model.body_inertia[:, None]) @ r.transpose(0, 2, 1)


def test_tiangong3_bind_pose():
    robot = load_robot("tiangong3")
    model = kin.load_model(robot.model_path)
    data = mujoco.MjData(model)
    slots = robot.slots
    assert str(slots["center_body"]) == "waist_yaw_link"
    assert list(slots["foot_body_names"]) == ["ankle_roll_l_link", "ankle_roll_r_link"]
    assert list(slots["bind_joint_names"]) == [model.joint(i).name for i in range(1, model.njnt)]
    q = np.r_[slots["bind_root_pos"], slots["bind_root_quat"], slots["bind_joint_qpos"]]
    expected = np.zeros(model.nq)
    expected[3] = 1.
    for side, sign in (("l", 1), ("r", -1)):
        expected[model.joint(f"shoulder_roll_{side}_joint").qposadr] = sign * np.pi / 2
    np.testing.assert_allclose(q, expected, atol=1e-12, rtol=0.)
    lo, hi = model.jnt_range[1:].T
    assert np.all((lo <= q[7:]) & (q[7:] <= hi))
    geoms = {b: collision.collision_geoms(model, b)[0] for b in range(1, model.nbody)}
    for pose in (model.qpos0, q):
        kin.forward(model, data, pose)
        for a, b in collision.tree_pairs(model):
            assert mujoco.mj_geomDistance(model, data, geoms[a], geoms[b], .1, None) > 0.
    for side, sign in (("l", 1), ("r", -1)):
        foot = data.body(f"ankle_roll_{side}_link").xmat.reshape(3, 3)
        np.testing.assert_allclose(foot[:, 2], [0, 0, 1], atol=1e-8)
        assert foot[0, 0] > .999
        arm = data.body(f"wrist_roll_{side}_link").xpos - data.body(f"shoulder_roll_{side}_link").xpos
        # The URDF shoulder mount adds five degrees to the commanded roll.
        assert sign * arm[1] > .5
        np.testing.assert_allclose(np.rad2deg(np.arcsin(arm[2] / np.linalg.norm(arm))), 5., atol=.01)


def test_tiangong3_kinematics():
    """Have MuJoCo fuse the seven fixed leaves of the URDF independently of the MJCF builder.
    Compare all body frames at zero, the T-pose and 100 draws over the joint ranges, including the head.
    """
    path = REPO_ROOT / "assets/tiangong3"
    model = kin.load_model(str(path / "tiangong3_retarget.xml"))
    root = ET.parse(path / "urdf/tiangong3.urdf").getroot()
    hinges = [j.get("name") for j in root.findall("joint") if j.get("type") == "revolute"]
    assert (model.nq, model.nv, model.nbody) == (38, 37, 33)
    assert [model.joint(i).name for i in range(1, model.njnt)] == hinges
    for link in root.findall("link"):
        for geom in [*link.findall("visual"), *link.findall("collision")]:
            link.remove(geom)
    root.insert(0, ET.Element("link", name="world"))
    root.insert(1, ET.fromstring('<joint name="base" type="floating"><parent link="world"/>'
                                 '<child link="pelvis"/></joint>'))
    ref = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    assert [ref.body(i).name for i in range(ref.nbody)] == [model.body(i).name for i in range(model.nbody)]
    np.testing.assert_allclose(model.body_mass, ref.body_mass, atol=1e-12, rtol=0.)
    np.testing.assert_allclose(model.body_ipos, ref.body_ipos, atol=1e-12, rtol=0.)
    np.testing.assert_allclose(tensors(model), tensors(ref), atol=1e-12, rtol=0.)

    angles = np.random.default_rng(0).uniform(*model.jnt_range[1:].T, size=(102, 31))
    angles[:2] = 0.
    for side, sign in (("l", 1), ("r", -1)):
        angles[1, hinges.index(f"shoulder_roll_{side}_joint")] = sign * np.pi / 2
    actual, expected = mujoco.MjData(model), mujoco.MjData(ref)
    for row in angles:
        q = np.r_[np.zeros(3), 1., np.zeros(3), row]
        kin.forward(model, actual, q)
        kin.forward(ref, expected, q)
        assert np.linalg.norm(actual.xpos - expected.xpos, axis=1).max() < 1e-5
        a = Rotation.from_quat(actual.xquat, scalar_first=True)
        b = Rotation.from_quat(expected.xquat, scalar_first=True)
        assert (a.inv() * b).magnitude().max() < np.deg2rad(.001)

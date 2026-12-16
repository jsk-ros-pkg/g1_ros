# SPDX-License-Identifier: BSD-3-Clause
"""Compare the deployed real and fake descriptions against Unitree's fixed mounts."""

from pathlib import Path
import xml.etree.ElementTree as ET

import PyKDL as kdl
from ament_index_python.packages import get_package_share_path
import pytest
import xacro
import yaml

HW = get_package_share_path("g1_hardware") / "config"
MOVEIT = Path(__file__).resolve().parents[1] / "config"


def expand(path, **args):
    return ET.fromstring(xacro.process_file(str(path), mappings=args).toxml())


def origin(joint):
    pose = joint.find("origin")
    return kdl.Frame(
        kdl.Rotation.RPY(*map(float, pose.get("rpy", "0 0 0").split())),
        kdl.Vector(*map(float, pose.get("xyz").split())),
    )


@pytest.mark.parametrize("model", ["g1_inspire_dfq", "g1_no_hand"])
@pytest.mark.parametrize("real", [True, False])
def test_neck(model, real):
    """Check the pivot, both sensor mounts and the passive joint contract."""
    path = HW / f"{model}_real.urdf.xacro" if real else MOVEIT / f"{model}.urdf.xacro"
    robot = expand(path, use_pelvis_lift=str(real).lower())
    stock = ET.parse(
        get_package_share_path("g1_description") / (robot.get("name") + ".urdf")
    )
    joints = {j.get("name"): j for j in robot.findall("joint")}
    assert len(joints) == len(robot.findall("joint"))
    assert robot.find("ros2_control/joint[@name='neck_pitch_joint']") is None
    srdf = expand(MOVEIT / f"{model}.srdf", use_pelvis_lift=str(real).lower())
    assert srdf.find("passive_joint[@name='neck_pitch_joint']") is not None
    assert srdf.find("group/joint[@name='neck_pitch_joint']") is None

    for name, parent in {
        "neck_base": "torso_link",
        "neck_pitch": "neck_base_link",
        "head": "neck_moving_link",
        "d435": "head_link",
        "mid360": "head_link",
        "livox_frame": "mid360_link",
        "imu_in_torso": "torso_link",
        "left_shoulder_pitch": "torso_link",
        "right_shoulder_pitch": "torso_link",
    }.items():
        assert joints[name + "_joint"].find("parent").get("link") == parent
    for name, filename in (
        ("head_link", "head.stl"),
        ("neck_base_link", "neck_base.stl"),
    ):
        link = robot.find(f"link[@name='{name}']")
        for kind in ("visual", "collision"):
            mesh = link.find(f"{kind}/geometry/mesh")
            assert mesh.get("filename") == "package://g1_hardware/meshes/" + filename
            assert (HW.parent / "meshes" / filename).is_file()

    pivot = origin(joints["neck_base_joint"])
    pitch = joints["neck_pitch_joint"]
    assert pitch.get("type") == "revolute" and pitch.find("origin") is None
    assert pitch.find("child").get("link") == "neck_moving_link"
    axis = kdl.Vector(*map(float, pitch.find("axis").get("xyz").split()))
    base = robot.find("link[@name='neck_base_link']")
    for kind in ("visual", "collision"):
        assert kdl.Equal(origin(base.find(kind)), origin(joints["head_joint"]))
    for q in (0.0, 0.10, -0.60):
        head = (
            pivot * kdl.Frame(kdl.Rotation.Rot(axis, q)) * origin(joints["head_joint"])
        )
        expected = pivot * kdl.Frame(kdl.Rotation.RotY(q)) * pivot.Inverse()
        for name in ("head_joint", "d435_joint", "mid360_joint"):
            old = origin(stock.find(f"joint[@name='{name}']"))
            actual = head if name == "head_joint" else head * origin(joints[name])
            assert kdl.Equal(actual, expected * old, 1e-10)


def test_calibration(tmp_path):
    """Changing the pivot alone preserves the zero pose in both consumers."""
    data = yaml.safe_load((HW / "neck.yaml").read_text())
    cfg = data["/**"]["ros__parameters"]
    path = tmp_path / "custom.yaml"
    cfg["neck_pivot_xyz"]["rev_1_0"] = [0.01, 0.0, 0.32]
    cfg["neck_axis"] = [0.0, 0.96, 0.28]
    path.write_text(yaml.safe_dump(data))
    for name in (
        HW / "g1_inspire_dfq_real.urdf.xacro",
        MOVEIT / "g1_inspire_dfq.urdf.xacro",
    ):
        robot = expand(name, neck_config=str(path))
        base = origin(robot.find("joint[@name='neck_base_joint']"))
        assert kdl.Equal(base.p, kdl.Vector(0.01, 0, 0.32))
        assert (
            robot.find("joint[@name='neck_pitch_joint']/axis").get("xyz")
            == "0.0 0.96 0.28"
        )
        zero = base * origin(robot.find("joint[@name='head_joint']"))
        assert kdl.Equal(zero.p, kdl.Vector(0.0039635, 0, -0.044))
    cfg["neck_axis"] = [0.0, 0.0, 0.0]
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(xacro.XacroException, match="unit neck_axis"):
        expand(name, neck_config=str(path))

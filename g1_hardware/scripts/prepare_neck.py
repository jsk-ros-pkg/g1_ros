# Copyright 2026 The g1_ros contributors
#
# Use of this source code is governed by a BSD-style
# license that can be found in the LICENSE file or at
# https://developers.google.com/open-source/licenses/bsd

"""Adapt the fixed mounts in g1_description once, before xacro expansion."""

from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def prepare(source, target):
    """Keep the vendor model intact outside the head and its two mounts."""
    robot = ET.parse(source).getroot()

    def mount(name):
        joint = robot.find(f"joint[@name='{name}_joint']")
        if (
            joint is None
            or joint.get("type") != "fixed"
            or joint.find("parent").get("link") != "torso_link"
            or joint.find("child").get("link") != name + "_link"
        ):
            raise ValueError(f"{source}: expected a fixed torso mount for {name}")
        return joint

    head = mount("head")
    origin = head.find("origin")
    if any(map(float, origin.get("rpy").split())):
        raise ValueError(f"{source}: expected torso-aligned head_link axes")
    zero = list(map(float, origin.get("xyz").split()))
    for name in ("d435", "mid360"):
        sensor = mount(name)
        sensor.find("parent").set("link", "head_link")
        # inv(T_torso_head) * T_torso_sensor. The rotation stays unchanged.
        pose = sensor.find("origin")
        xyz = map(float, pose.get("xyz").split())
        pose.set("xyz", " ".join(str(s - h) for s, h in zip(xyz, zero, strict=True)))

    for kind in ("visual", "collision"):
        mesh = robot.find(f"link[@name='head_link']/{kind}/geometry/mesh")
        if mesh.get("filename") != "package://g1_description/meshes/head_link.STL":
            raise ValueError(f"{source}: check the head mesh before splitting")
        mesh.set("filename", "package://g1_hardware/meshes/head.stl")

    robot.remove(head)
    robot.set("xmlns:xacro", "http://www.ros.org/wiki/xacro")
    ET.SubElement(
        robot, "xacro:include", filename="$(find g1_hardware)/config/neck.xacro"
    )
    ET.SubElement(
        robot,
        "xacro:manual_neck",
        zero="${" + str(zero) + "}",
        profile="rev_1_0" if "rev_1_0" in source.name else "original",
    )
    ET.ElementTree(robot).write(target, encoding="utf-8")


if __name__ == "__main__":
    prepare(Path(sys.argv[1]), sys.argv[2])

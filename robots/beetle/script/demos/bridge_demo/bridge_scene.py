#!/usr/bin/env python3
"""Spawn an already docked, pitch-compliant Beetle bridge in Gazebo Classic."""

from copy import deepcopy
from math import isfinite
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import rospkg
import rospy
from gazebo_msgs.srv import SpawnModel
from geometry_msgs.msg import Pose
from std_srvs.srv import Empty


SUPPORT_TOP = 0.6
SUPPORT_LENGTH = 0.40
SUPPORT_INBOARD_REACH = 0.06
SUPPORT_WIDTH = 0.86
INITIAL_CLEARANCE = 0.001
DECK_JOINT_GAP = 0.02
DOCK_PIVOT_Z = 0.0  # Nominal contact_point frame in the standard Beetle URDF.


def model_sdf(name):
    sdf = ET.Element("sdf", version="1.7")
    return sdf, ET.SubElement(sdf, "model", name=name)


def module_from_urdf(urdf):
    # Use Gazebo's URDF conversion so that fixed-link lumping, inertias and
    # collision names match the normal Beetle simulation.
    with TemporaryDirectory(prefix="beetle_bridge_") as directory:
        path = Path(directory) / "beetle.urdf"
        path.write_text(urdf, encoding="utf-8")
        sdf = subprocess.run(
            ["gz", "sdf", "-p", str(path)], check=True, capture_output=True, text=True,
        ).stdout
    module = ET.fromstring(sdf).find("model")
    packages = rospkg.RosPack()
    for uri in module.findall(".//mesh/uri"):
        if uri.text.startswith(("model://", "package://")):
            package, relative_path = uri.text.split("://", 1)[1].split("/", 1)
            uri.text = (Path(packages.get_path(package)) / relative_path).as_uri()
    return module


def bridge_sdf(module, module_ids, pitch_stiffness, pitch_damping):
    root = module.find("link[@name='root']")
    body_size = next(
        collision.find("geometry/box/size") for collision in root.findall("collision")
        if "body_collision" in collision.get("name")
    )
    body_length, width, height = map(float, body_size.text.split())
    foot = next(
        collision for collision in root.findall("collision")
        if "foot_front_left" in collision.get("name")
    )
    foot_x, _, foot_z = map(float, foot.findtext("pose").split()[:3])
    foot_height = float(foot.findtext("geometry/cylinder/length"))
    foot_bottom = foot_z - foot_height / 2

    # Keep the standard docking pitch. Give the deck ends room to rotate.
    deck_length = body_length - DECK_JOINT_GAP
    body_size.text = f"{deck_length} {width} {height}"
    sdf, bridge = model_sdf("beetle_bridge")
    for index, module_id in enumerate(module_ids):
        child = deepcopy(module)
        name = f"beetle{module_id}"
        child.set("name", name)
        x = body_length * (index - (len(module_ids) - 1) / 2)
        ET.SubElement(child, "pose").text = f"{x} 0 0 0 0 0"
        bridge.append(child)
        if index == 0:
            continue
        joint = ET.SubElement(bridge, "joint", name=f"interface_{index}", type="revolute")
        ET.SubElement(joint, "parent").text = f"beetle{module_ids[index - 1]}::root"
        ET.SubElement(joint, "child").text = f"{name}::root"
        # The joint pose is expressed in the child module's root frame.
        ET.SubElement(joint, "pose").text = f"{-body_length / 2} 0 {DOCK_PIVOT_Z} 0 0 0"
        axis = ET.SubElement(joint, "axis")
        ET.SubElement(axis, "xyz").text = "0 1 0"
        dynamics = ET.SubElement(axis, "dynamics")
        ET.SubElement(dynamics, "spring_stiffness").text = str(pitch_stiffness)
        ET.SubElement(dynamics, "damping").text = str(pitch_damping)
        ode = ET.SubElement(ET.SubElement(joint, "physics"), "ode")
        ET.SubElement(ode, "implicit_spring_damper").text = "true"

    support_x = body_length * (len(module_ids) - 1) / 2 + foot_x
    return sdf, support_x, SUPPORT_TOP - foot_bottom + INITIAL_CLEARANCE, deck_length / 2


def supports_sdf(support_x, right_friction):
    sdf, supports = model_sdf("beetle_bridge_supports")
    ET.SubElement(supports, "static").text = "true"
    for side, sign, friction_x in (("left", -1, 0.8), ("right", 1, right_friction)):
        # Extend the platforms toward the banks while keeping the inner feet over the gap.
        x = sign * (support_x + SUPPORT_LENGTH / 2 - SUPPORT_INBOARD_REACH)
        link = ET.SubElement(supports, "link", name=side)
        ET.SubElement(link, "pose").text = f"{x} 0 {SUPPORT_TOP / 2} 0 0 0"
        collision = ET.SubElement(link, "collision", name="bearing")
        visual = ET.SubElement(link, "visual", name="pedestal")
        for element in (collision, visual):
            box = ET.SubElement(ET.SubElement(element, "geometry"), "box")
            ET.SubElement(box, "size").text = f"{SUPPORT_LENGTH} {SUPPORT_WIDTH} {SUPPORT_TOP}"
        surface = ET.SubElement(collision, "surface")
        friction = ET.SubElement(ET.SubElement(surface, "friction"), "ode")
        ET.SubElement(friction, "fdir1").text = "1 0 0"
        ET.SubElement(friction, "mu").text = str(friction_x)
        ET.SubElement(friction, "mu2").text = "0.8"
        sensor = ET.SubElement(link, "sensor", name=f"{side}_contact", type="contact")
        ET.SubElement(sensor, "always_on").text = "true"
        # Publish one physics step per message so summed wrenches are forces.
        ET.SubElement(sensor, "update_rate").text = "0"
        ET.SubElement(ET.SubElement(sensor, "contact"), "collision").text = "bearing"
        plugin = ET.SubElement(
            sensor, "plugin", name=f"{side}_bumper", filename="libgazebo_ros_bumper.so",
        )
        ET.SubElement(plugin, "bumperTopicName").text = f"/beetle_bridge/supports/{side}/contacts"
        ET.SubElement(plugin, "frameName").text = "world"
    return sdf


def spawn_model(spawn, sdf, z=0.0):
    pose = Pose()
    pose.position.z = z
    pose.orientation.w = 1.0
    name = sdf.find("model").get("name")
    result = spawn(name, ET.tostring(sdf, encoding="unicode"), "", pose, "world")
    if not result.success:
        raise RuntimeError(f"Could not spawn {name}: {result.status_message}")


def main():
    rospy.init_node("beetle_bridge_scene")
    module_ids = [int(value) for value in rospy.get_param("~module_ids").split(",")]
    stiffness = float(rospy.get_param("~pitch_stiffness"))
    damping = float(rospy.get_param("~pitch_damping"))
    right_friction = float(rospy.get_param("~right_support_friction"))
    if len(module_ids) < 2 or len(set(module_ids)) != len(module_ids) or min(module_ids) < 1:
        raise ValueError("module_ids must contain at least two distinct positive IDs")
    if not all(map(isfinite, (stiffness, damping))) or stiffness <= 0 or damping < 0:
        raise ValueError("Pitch stiffness must be positive and damping nonnegative")
    if not isfinite(right_friction) or right_friction < 0:
        raise ValueError("right_support_friction must be finite and nonnegative")

    module = module_from_urdf(rospy.get_param("~module_urdf"))
    bridge, support_x, bridge_z, deck_half_length = bridge_sdf(module, module_ids, stiffness, damping)
    rospy.set_param("~deck_half_length", deck_half_length)
    rospy.wait_for_service("/gazebo/spawn_sdf_model", timeout=30)
    rospy.wait_for_service("/gazebo/unpause_physics", timeout=30)
    spawn = rospy.ServiceProxy("/gazebo/spawn_sdf_model", SpawnModel)
    spawn_model(spawn, supports_sdf(support_x, right_friction))
    spawn_model(spawn, bridge, bridge_z)
    rospy.ServiceProxy("/gazebo/unpause_physics", Empty)()
    rospy.loginfo("Spawned the %d-module Beetle bridge on a %.3f m span",
                  len(module_ids), 2 * support_x)


if __name__ == "__main__":
    main()

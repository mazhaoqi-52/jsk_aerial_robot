#!/usr/bin/env python3
"""Join independently spawned standard Beetle models into the supported bridge."""

from math import isfinite, radians
import time
import xml.etree.ElementTree as ET

import rospy
import tf
from diagnostic_msgs.msg import KeyValue
from gazebo_msgs.srv import GetLinkState, GetWorldProperties, SpawnModel
from geometry_msgs.msg import Pose
from std_msgs.msg import Bool
from std_srvs.srv import Empty, Trigger


SUPPORT_TOP = 0.6
SUPPORT_LENGTH = 0.40
SUPPORT_INBOARD_REACH = 0.06
SUPPORT_WIDTH = 0.86
INITIAL_CLEARANCE = 0.001
MAX_MODULE_ID = 8  # BeetleNavigator subscribes to IDs 1 through 8 by default.
STARTUP_TIMEOUT = 45.0


def model_sdf(name):
    sdf = ET.Element("sdf", version="1.7")
    return sdf, ET.SubElement(sdf, "model", name=name)


def deck_geometry(urdf):
    base = ET.fromstring(urdf).find("link[@name='base_link']")
    body = base.find("collision[@name='body_collision']")
    deck_length = float(body.find("geometry/box").get("size").split()[0])
    foot = base.find("collision[@name='foot_front_left']")
    foot_x, _, foot_z = map(float, foot.find("origin").get("xyz").split())
    foot_length = float(foot.find("geometry/cylinder").get("length"))
    return deck_length / 2, foot_x, foot_z - foot_length / 2


def supports_sdf(support_x, right_friction, modules, spacing, stiffness, damping, pitch_limit):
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
    connector = ET.SubElement(supports, "plugin", name="bridge_connector", filename="libbeetle_bridge_connector.so")
    for name, value in (("spacing", spacing), ("pitch_stiffness", stiffness),
                        ("pitch_damping", damping), ("pitch_limit", pitch_limit)):
        ET.SubElement(connector, name).text = str(value)
    for module in modules:
        ET.SubElement(connector, "module").text = module
    return sdf


def spawn_model(spawn, sdf):
    pose = Pose()
    pose.orientation.w = 1.0
    name = sdf.find("model").get("name")
    result = spawn(name, ET.tostring(sdf, encoding="unicode"), "", pose, "world")
    if not result.success:
        raise RuntimeError(f"Could not spawn {name}: {result.status_message}")


def service(name, service_type):
    rospy.wait_for_service(name, timeout=STARTUP_TIMEOUT)
    return rospy.ServiceProxy(name, service_type)


def wait_for_models(modules):
    world = service("/gazebo/get_world_properties", GetWorldProperties)
    deadline = time.monotonic() + STARTUP_TIMEOUT
    while not rospy.is_shutdown():
        missing = set(modules).difference(world().model_names)
        if not missing:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Missing Beetle models: {', '.join(sorted(missing))}")
        time.sleep(0.1)
    raise rospy.ROSInterruptException()


def validate_pose(modules, spacing, spawn_z):
    get_link = service("/gazebo/get_link_state", GetLinkState)
    for index, name in enumerate(modules):
        response = get_link(name + "::root", "world")
        if not response.success:
            raise RuntimeError(f"Could not read {name}::root: {response.status_message}")
        pose = response.link_state.pose
        expected_x = spacing * (index - (len(modules) - 1) / 2)
        errors = (pose.position.x - expected_x, pose.position.y, pose.position.z - spawn_z,
                  pose.orientation.x, pose.orientation.y, pose.orientation.z)
        if max(map(abs, errors)) > 0.005:
            raise RuntimeError(f"{name} is not aligned with the supported bridge at its Gazebo spawn pose")


def wait_for_assembly_subscribers(publishers):
    deadline = time.monotonic() + STARTUP_TIMEOUT
    while not rospy.is_shutdown():
        if all(publisher.get_num_connections() >= len(publishers) for publisher in publishers):
            return
        if time.monotonic() >= deadline:
            raise RuntimeError("Not all Beetle navigators are subscribed to the assembly flags")
        time.sleep(0.1)
    raise rospy.ROSInterruptException()


def wait_for_module_transforms(modules):
    listener = tf.TransformListener()
    deadline = time.monotonic() + STARTUP_TIMEOUT
    while not rospy.is_shutdown():
        missing = [name for name in modules if not listener.canTransform("world", name + "/cog", rospy.Time(0))]
        if not missing:
            return
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Missing estimated CoG transforms for {', '.join(missing)}")
        time.sleep(0.1)
    raise rospy.ROSInterruptException()


def main():
    rospy.init_node("beetle_bridge_scene")
    module_ids = [int(value) for value in rospy.get_param("~module_ids").split(",")]
    if (len(module_ids) < 2 or len(set(module_ids)) != len(module_ids) or
            any(not 1 <= module_id <= MAX_MODULE_ID for module_id in module_ids)):
        raise ValueError(f"Use at least two distinct Beetle IDs in [1, {MAX_MODULE_ID}]")
    modules = [f"beetle{module_id}" for module_id in module_ids]
    spacing = float(rospy.get_param("~module_spacing"))
    stiffness = float(rospy.get_param("~pitch_stiffness"))
    damping = float(rospy.get_param("~pitch_damping"))
    pitch_limit = float(rospy.get_param("~pitch_limit_deg"))
    right_friction = float(rospy.get_param("~right_support_friction"))
    if (not all(map(isfinite, (spacing, stiffness, damping, pitch_limit, right_friction))) or
            spacing <= 0 or stiffness <= 0 or damping < 0 or not 0 < pitch_limit < 90 or right_friction < 0):
        raise ValueError("Invalid bridge spacing, spring, pitch limit or friction parameter")

    ready = rospy.Publisher("~ready", Bool, queue_size=1, latch=True)
    ready.publish(False)
    publishers = [rospy.Publisher(f"/{name}/assembly_flag", KeyValue, queue_size=1, latch=True)
                  for name in modules]
    wait_for_models(modules)
    half_length, foot_x, foot_bottom = deck_geometry(rospy.get_param(f"/{modules[0]}/robot_description"))
    support_x = spacing * (len(modules) - 1) / 2 + foot_x
    validate_pose(modules, spacing, SUPPORT_TOP - foot_bottom + INITIAL_CLEARANCE)
    rospy.set_param("~deck_half_length", half_length)

    spawn = service("/gazebo/spawn_sdf_model", SpawnModel)
    spawn_model(spawn, supports_sdf(support_x, right_friction, modules, spacing, stiffness, damping,
                                    radians(pitch_limit)))
    attach = service("/beetle_bridge/attach_interfaces", Trigger)()
    if not attach.success:
        raise RuntimeError(attach.message)
    service("/gazebo/unpause_physics", Empty)()
    wait_for_assembly_subscribers(publishers)
    wait_for_module_transforms(modules)
    for module_id, publisher in zip(module_ids, publishers):
        publisher.publish(KeyValue(key=str(module_id), value="1"))

    ready.publish(True)
    rospy.loginfo("Spawned the %d-module Beetle bridge on a %.3f m span. Arm and enable through normal Beetle controls.",
                  len(modules), 2 * support_x)
    rospy.spin()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
    except (rospy.ROSException, RuntimeError, ValueError) as error:
        rospy.logfatal("BEETLE bridge: %s", error)
        raise SystemExit(1)

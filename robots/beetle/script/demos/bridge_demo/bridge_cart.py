#!/usr/bin/env python3

import math
import threading
import time

import numpy as np
import rospy
from gazebo_msgs.msg import ODEJointProperties
from gazebo_msgs.srv import DeleteModel, GetLinkState, GetModelState, SetJointProperties, SpawnModel
from geometry_msgs.msg import Point, PointStamped, Pose, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from tf.transformations import quaternion_matrix


DECK_HALF_LENGTH = 0.26  # BEETLE base_link collision box
SUPPORTED_SCENE = "/beetle_bridge_scene"
WHEEL_RADIUS = 0.055
WHEEL_WIDTH = 0.024
WHEEL_OFFSET_Y = 0.105
WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


def cart_sdf(mass, wheelbase, encoder_namespace=None):
    body_mass, wheel_mass = 0.80 * mass, 0.05 * mass
    length, width, height = wheelbase + 0.08, 0.16, 0.05
    body_size = f"{length} {width} {height}"
    body_ixx = body_mass * (width**2 + height**2) / 12.0
    body_iyy = body_mass * (length**2 + height**2) / 12.0
    body_izz = body_mass * (length**2 + width**2) / 12.0
    wheel_axial_inertia = 0.5 * wheel_mass * WHEEL_RADIUS**2
    wheel_transverse_inertia = wheel_mass * (3 * WHEEL_RADIUS**2 + WHEEL_WIDTH**2) / 12.0
    wheel_shape = f"<cylinder><radius>{WHEEL_RADIUS}</radius><length>{WHEEL_WIDTH}</length></cylinder>"
    wheels = []
    for name in WHEELS:
        x = wheelbase / 2.0 if name.startswith("front") else -wheelbase / 2.0
        y = WHEEL_OFFSET_Y if name.endswith("left") else -WHEEL_OFFSET_Y
        wheels.append(f"""
      <link name="{name}">
        <pose>{x} {y} 0 0 0 0</pose>
        <inertial>
          <mass>{wheel_mass}</mass>
          <inertia><ixx>{wheel_transverse_inertia}</ixx><iyy>{wheel_axial_inertia}</iyy>
                   <izz>{wheel_transverse_inertia}</izz></inertia>
        </inertial>
        <collision name="tire">
          <pose>0 0 0 {-math.pi / 2} 0 0</pose>
          <geometry>{wheel_shape}</geometry>
          <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction></surface>
        </collision>
        <visual name="tire">
          <pose>0 0 0 {-math.pi / 2} 0 0</pose>
          <geometry>{wheel_shape}</geometry>
          <material><ambient>0.10 0.10 0.10 1</ambient><diffuse>0.14 0.14 0.14 1</diffuse></material>
        </visual>
      </link>
      <joint name="{name}_joint" type="revolute">
        <parent>chassis</parent><child>{name}</child>
        <axis><xyz>0 1 0</xyz></axis>
      </joint>""")

    encoder = ""
    if encoder_namespace:
        encoder = f"""<plugin name="encoders" filename="libgazebo_ros_joint_state_publisher.so">
          <robotNamespace>{encoder_namespace}</robotNamespace>
          <jointName>{','.join(name + '_joint' for name in WHEELS)}</jointName>
          <updateRate>40</updateRate></plugin>"""
    return f"""<sdf version="1.6">
  <model name="bridge_cart">
    <link name="chassis">
      <inertial>
        <pose>0 0 0.048 0 0 0</pose>
        <mass>{body_mass}</mass>
        <inertia><ixx>{body_ixx}</ixx><iyy>{body_iyy}</iyy><izz>{body_izz}</izz></inertia>
      </inertial>
      <collision name="body">
        <pose>0 0 0.048 0 0 0</pose>
        <geometry><box><size>{body_size}</size></box></geometry>
      </collision>
      <visual name="body">
        <pose>0 0 0.048 0 0 0</pose>
        <geometry><box><size>{body_size}</size></box></geometry>
        <material><ambient>0.85 0.35 0.08 1</ambient><diffuse>0.95 0.47 0.12 1</diffuse></material>
      </visual>
    </link>
    {''.join(wheels)}
    {encoder}
  </model>
</sdf>"""


def checked(response):
    if not response.success:
        raise RuntimeError(response.status_message)
    return response


def position_array(position):
    return np.array([position.x, position.y, position.z])


class BridgeCart:
    def __init__(self):
        ids = rospy.get_param("~module_ids", "").strip()
        self.deck_mode = rospy.get_param("~deck_mode", "auto")
        if self.deck_mode not in ("auto", "supported", "hover"):
            raise ValueError("deck_mode must be auto, supported, or hover")
        ready_topic = SUPPORTED_SCENE + "/ready"
        self.standard_supported = self.deck_mode == "supported" or (
            self.deck_mode == "auto" and any(topic == ready_topic for topic, _ in rospy.get_published_topics()))
        scene_ids = rospy.get_param(SUPPORTED_SCENE + "/module_ids", "")
        if not ids:
            if self.standard_supported:
                ids = scene_ids
            else:
                ids = rospy.get_param("/beetle/n_module_test/module_ids", "") or scene_ids
        module_ids = [part.strip() for part in ids.split(",")]
        if any(not part.isdecimal() or int(part) < 1 for part in module_ids):
            raise ValueError("Set module_ids to the docked BEETLE IDs, e.g. module_ids:=1,2,3")
        self.modules = [f"beetle{int(part)}" for part in module_ids]
        if len(self.modules) < 2 or len(set(self.modules)) != len(self.modules):
            raise ValueError("Set module_ids to at least two distinct docked BEETLE IDs")
        if self.standard_supported and (not scene_ids or set(self.modules) != {
                f"beetle{int(part)}" for part in scene_ids.split(",")}):
            raise ValueError("Start bridge_sim with the same complete module list as the supported cart")
        self.mass = float(rospy.get_param("~mass", 0.40))
        self.speed = float(rospy.get_param("~speed", 0.10))
        self.wheelbase = float(rospy.get_param("~wheelbase", 0.24))
        self.start_x = float(rospy.get_param("~start_x", -0.06))
        self.deck_z = float(rospy.get_param("~deck_z", 0.178))
        self.name = rospy.get_param("~model_name", "beetle_bridge_cart")
        if (not all(math.isfinite(v) for v in (self.mass, self.speed, self.wheelbase, self.start_x, self.deck_z)) or
                self.mass <= 0.0 or self.speed < 0.0 or self.wheelbase <= 2 * WHEEL_RADIUS or
                abs(self.start_x) + self.wheelbase / 2.0 >= DECK_HALF_LENGTH or not self.name):
            raise ValueError("Expected positive mass, nonnegative speed and four wheels that fit on the starting module")

        self.spawned = False
        self.encoder_namespace = None
        if rospy.get_param("~publish_wheel_odometry", False):
            self.encoder_namespace = rospy.get_name()
            self.midpoint_pub = rospy.Publisher("~wheel_midpoint", PointStamped, queue_size=1)
        self.pose_pub = rospy.Publisher("~pose", PoseStamped, queue_size=10)
        self.speed_pub = rospy.Publisher("~deck_speed", Float64, queue_size=10)
        self.get_state = self.service("get_model_state", GetModelState)
        self.get_link_state = self.service("get_link_state", GetLinkState)
        self.spawn = self.service("spawn_sdf_model", SpawnModel)
        self.delete = self.service("delete_model", DeleteModel)
        self.set_joint = self.service("set_joint_properties", SetJointProperties)
        rospy.on_shutdown(self.cleanup)

    @staticmethod
    def service(name, service_type):
        path = f"/gazebo/{name}"
        rospy.wait_for_service(path, timeout=10.0)
        return rospy.ServiceProxy(path, service_type)

    def cleanup(self):
        if self.spawned:
            self.spawned = False
            try:
                checked(self.delete(self.name))
            except (rospy.ServiceException, RuntimeError) as error:
                rospy.logwarn("BEETLE bridge: could not remove %s: %s", self.name, error)

    def find_supported_modules(self):
        if self.standard_supported:
            ready = threading.Event()

            def on_ready(message):
                if message.data:
                    ready.set()

            sub = rospy.Subscriber(SUPPORTED_SCENE + "/ready", Bool, on_ready, queue_size=1)
            try:
                deadline = time.monotonic() + 45
                while not ready.wait(0.1):
                    if rospy.is_shutdown():
                        raise rospy.ROSInterruptException()
                    if time.monotonic() >= deadline:
                        raise RuntimeError("The supported bridge scene did not finish starting")
            finally:
                sub.unregister()
            return {name: checked(self.get_link_state(name + "::root", "world")).link_state.pose
                    for name in self.modules}

        # Legacy supported scenes stored the module links under a single Gazebo model.
        deadline = time.monotonic() + 10.0
        while not rospy.is_shutdown():
            if all(self.get_state(name, "world").success for name in self.modules):
                return {}
            if self.deck_mode == "auto":
                scoped = [self.get_link_state(f"beetle_bridge::{name}::root", "world") for name in self.modules]
                if all(result.success for result in scoped):
                    return {name: result.link_state.pose for name, result in zip(self.modules, scoped)}
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Could not find bridge modules: {', '.join(self.modules)}")
            time.sleep(0.1)
        raise rospy.ROSInterruptException()

    def measure_deck(self):
        reference = self.modules[0]
        poses = {name: checked(self.get_state(name, reference)).pose for name in self.modules}
        ordered = sorted(self.modules, key=lambda name: poses[name].position.x)
        left = poses[ordered[0]].position
        right = poses[ordered[-1]].position
        for name in ordered:
            pose = poses[name]
            if (abs(pose.position.y - left.y) > 0.08 or abs(pose.position.z - left.z) > 0.035 or
                    abs(pose.orientation.w) < math.cos(math.radians(10.0) / 2.0)):
                raise RuntimeError(f"{name} is misaligned for the straight bridge cart run")
        for a, b in zip(ordered, ordered[1:]):
            gap = poses[b].position.x - poses[a].position.x - 2.0 * DECK_HALF_LENGTH
            if gap > WHEEL_RADIUS:
                raise RuntimeError(f"Deck gap {a}–{b} is {gap:.3f} m. Check docking before spawning the cart.")
            if gap > 0.01:
                rospy.logwarn("BEETLE bridge: deck gap %s–%s is %.3f m", a, b, gap)
        stop_x = right.x - left.x + DECK_HALF_LENGTH - self.wheelbase / 2.0 - 0.045
        rospy.loginfo("BEETLE bridge: deck order along +X is %s", ", ".join(ordered))
        return ordered[0], stop_x

    def measure_supported_deck(self, poses):
        half_length = float(rospy.get_param(SUPPORTED_SCENE + "/deck_half_length", DECK_HALF_LENGTH))
        if abs(self.start_x) + self.wheelbase / 2.0 >= half_length:
            raise ValueError("Both cart axles must start inside the supported deck's first section")
        rotations = {}
        for name, pose in poses.items():
            q = pose.orientation
            rotations[name] = quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3]
        forward = rotations[self.modules[0]][:2, 0].copy()
        forward /= np.linalg.norm(forward)
        centers = {name: position_array(pose.position) for name, pose in poses.items()}
        ordered = sorted(poses, key=lambda name: forward @ centers[name][:2])
        left = ordered[0]
        ends = {}
        for name in ordered:
            rotation = rotations[name]
            ends[name] = [centers[name] + rotation @ [x, 0.0, self.deck_z]
                          for x in (-half_length, half_length)]
        for a, b in zip(ordered, ordered[1:]):
            gap = forward @ (ends[b][0] - ends[a][1])[:2]
            if gap > WHEEL_RADIUS:
                raise RuntimeError(f"Deck gap {a}–{b} is {gap:.3f} m. Check docking before spawning the cart.")

        # Use a fixed world-horizontal direction for travel. Measuring against
        # the pitch of the left module makes progress and fall detection move with it.
        start = centers[left] + rotations[left] @ [self.start_x, 0.0, self.deck_z + WHEEL_RADIUS + 0.004]
        pose = Pose(position=Point(*start), orientation=poses[left].orientation)
        stop_x = forward @ ends[ordered[-1]][1][:2] - self.wheelbase / 2.0 - 0.045
        min_height = min(point[2] for pair in ends.values() for point in pair) - WHEEL_RADIUS / 2.0
        rospy.loginfo("BEETLE bridge: supported deck order along +X is %s", ", ".join(ordered))
        return left, pose, forward, stop_x, min_height

    def command_wheels(self, linear_speed):
        # An ODE velocity motor uses joint effort limited by fmax. The wheel's
        # contact with the deck supplies traction and carries the cart's weight.
        motor = ODEJointProperties(fmax=[0.5 * self.mass * 9.8 * WHEEL_RADIUS / len(WHEELS)],
                                   vel=[linear_speed / WHEEL_RADIUS])
        for wheel in WHEELS:
            checked(self.set_joint(f"{self.name}::{wheel}_joint", motor))

    def publish_midpoint(self, msg, deck_frame):
        # Gazebo's revolute joint positions are accumulated encoder angles from spawn.
        angles = dict(zip(msg.name, msg.position))
        try:
            travel = WHEEL_RADIUS * sum(angles[name + "_joint"] for name in WHEELS) / len(WHEELS)
        except KeyError:
            return
        if not math.isfinite(travel) or msg.header.stamp.is_zero():
            return
        point = PointStamped()
        point.header.stamp = msg.header.stamp
        point.header.frame_id = deck_frame
        point.point.x = self.start_x + travel
        point.point.z = self.deck_z
        self.midpoint_pub.publish(point)

    def run(self):
        supported = self.find_supported_modules()
        ready_topic = rospy.get_param("~observer_ready_topic", "")
        if ready_topic:
            if supported:
                raise ValueError("Observer load estimation is for hover. Use estimate_load:=false "
                                 "and compensate_load:=false for bridge_sim.")
            rospy.loginfo("BEETLE bridge: waiting for empty-bridge observer bias")
            try:
                rospy.wait_for_message(ready_topic, Bool, timeout=rospy.get_param("~observer_timeout", 31.0))
            except rospy.ROSInterruptException:
                raise
            except rospy.ROSException as error:
                raise RuntimeError("No unloaded observer baseline. Check that unified hover is publishing "
                                   "/assemble/formation_observer/est_ext_wrench, or use estimate_load:=false.") from error
        forward = None
        if supported:
            left, pose, forward, stop_x, min_height = self.measure_supported_deck(supported)
            reference = "world"
        else:
            left, stop_x = self.measure_deck()
            pose = Pose()
            pose.position.x = self.start_x
            pose.position.z = self.deck_z + WHEEL_RADIUS + 0.004
            pose.orientation.w = 1.0
            reference, min_height = left, self.deck_z
        if self.encoder_namespace:
            self.encoder_sub = rospy.Subscriber("~joint_states", JointState, self.publish_midpoint,
                                                callback_args=left + "/root", queue_size=1)
        checked(self.spawn(self.name, cart_sdf(self.mass, self.wheelbase, self.encoder_namespace), "", pose, reference))
        self.spawned = True
        self.command_wheels(0.0)
        rospy.loginfo("BEETLE bridge: spawned %.3f kg cart on %s with target speed %.3f m/s",
                      self.mass, left, self.speed)

        drive_at = rospy.Time.now() + rospy.Duration(0.75)
        rate = rospy.Rate(20)
        last_stamp = None
        last_x = None
        command = 0.0
        stopped = self.speed == 0.0
        while not rospy.is_shutdown():
            state = checked(self.get_state(self.name, reference))
            position = state.pose.position
            stamp = rospy.Time.now()
            if self.pose_pub.get_num_connections():
                world_state = state if supported else checked(self.get_state(self.name, "world"))
                self.pose_pub.publish(PoseStamped(header=world_state.header, pose=world_state.pose))
            x = position.x if forward is None else forward @ [position.x, position.y]
            if last_stamp is not None and stamp > last_stamp:
                self.speed_pub.publish((x - last_x) / (stamp - last_stamp).to_sec())
            last_stamp, last_x = stamp, x
            if not stopped and stamp >= drive_at:
                remaining = stop_x - x
                if remaining <= 0.01 or position.z < min_height:
                    stopped = True
                    self.command_wheels(0.0)
                    rospy.loginfo("BEETLE bridge: stopped wheel drive at x=%.3f m in %s", x, reference)
                else:
                    target = min(self.speed, 0.3 * (stamp - drive_at).to_sec(), 2.0 * remaining)
                    if abs(target - command) >= 0.002 or (command == 0.0 and target > 0.0):
                        self.command_wheels(target)
                        command = target
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("bridge_cart")
    cart = None
    try:
        cart = BridgeCart()
        cart.run()
    except rospy.ROSInterruptException:
        pass
    except (rospy.ROSException, rospy.ServiceException, RuntimeError, ValueError) as error:
        rospy.logfatal("BEETLE bridge: %s", error)
        raise SystemExit(1)
    finally:
        if cart is not None:
            cart.cleanup()

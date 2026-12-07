#!/usr/bin/env python3

import math

import rospy
import tf
from geometry_msgs.msg import Point, PointStamped, TransformStamped, WrenchStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64


def pressure_center(fx, fy, fz, tx, ty, deck_height, min_normal_force):
    """Intersect the resultant normal pressure with the nominal deck plane."""
    normal_force = -fz
    if normal_force < min_normal_force:
        return None
    return ((ty - deck_height * fx) / normal_force,
            -(tx + deck_height * fy) / normal_force)


class BridgeLoadEstimator:
    def __init__(self):
        self.bias_duration = float(rospy.get_param("~bias_duration", 3.0))
        self.deck_height = float(rospy.get_param("~deck_height_above_cog", 0.10))
        self.min_normal_force = float(rospy.get_param("~min_normal_force", 1.0))
        if (not math.isfinite(self.bias_duration) or self.bias_duration <= 0.0 or
                not math.isfinite(self.deck_height) or
                not math.isfinite(self.min_normal_force) or self.min_normal_force <= 0.0):
            raise ValueError("Expected a positive bias duration and normal-force threshold, and a finite deck height")

        self.first_stamp = None
        self.last_stamp = None
        self.samples = 0
        self.bias = [0.0] * 5
        self.ready = False
        self.ready_pub = rospy.Publisher("~ready", Bool, queue_size=1, latch=True)
        self.valid_pub = rospy.Publisher("~valid", Bool, queue_size=1, latch=True)
        self.force_pub = rospy.Publisher("~normal_force", Float64, queue_size=10)
        self.center_pub = rospy.Publisher("~pressure_center", PointStamped, queue_size=10)
        self.wheelbase = float(rospy.get_param("~wheelbase", 0.0))
        if not math.isfinite(self.wheelbase) or self.wheelbase < 0.0:
            raise ValueError("wheelbase must be finite and nonnegative")
        self.axle_bounds = None
        if self.wheelbase > 0:
            self.raw_center_pub = rospy.Publisher("~pressure_center_raw", PointStamped, queue_size=10)
            self.frames = tf.TransformListener()
            self.cog_sub = rospy.Subscriber("/assemble/cog/odom", Odometry, self.update_cog, queue_size=1)
            self.midpoint_sub = rospy.Subscriber("cart/wheel_midpoint", PointStamped,
                                                 self.update_axles, queue_size=1)
        self.support_pub = (rospy.Publisher("~support_wrench", WrenchStamped, queue_size=1)
                            if rospy.get_param("~compensate_load", False) else None)
        self.valid_pub.publish(False)
        rospy.Subscriber("/assemble/formation_observer/est_ext_wrench", WrenchStamped,
                         self.update, queue_size=10)

    def update_cog(self, msg):
        # Assembly odometry gives the observer frame. Add it only to this local TF buffer.
        if msg.child_frame_id != "assembly_cog" or msg.header.stamp.is_zero():
            return
        pose = msg.pose.pose
        transform = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.frames.setTransform(transform, "assembly_odometry")

    def update_axles(self, msg):
        if not msg.header.frame_id or msg.header.stamp.is_zero():
            return
        try:
            stamp = self.frames.getLatestCommonTime("assembly_cog", msg.header.frame_id)
            if abs((msg.header.stamp - stamp).to_sec()) > 0.2:
                return
            translation, orientation = self.frames.lookupTransform("assembly_cog", msg.header.frame_id, stamp)
        except tf.Exception:
            return
        # Project both axles onto assembly X, including the deck's orientation.
        x_axis = tf.transformations.quaternion_matrix(orientation)[0, :3]
        mid = translation[0] + x_axis.dot([msg.point.x, msg.point.y, msg.point.z])
        half = 0.5 * self.wheelbase * abs(x_axis[0])
        if math.isfinite(mid) and math.isfinite(half):
            self.axle_bounds = (min(stamp, msg.header.stamp), mid - half, mid + half)

    def update(self, msg):
        if msg.header.frame_id != "assembly_cog" or msg.header.stamp.is_zero():
            return
        force, torque = msg.wrench.force, msg.wrench.torque
        values = (force.x, force.y, force.z, torque.x, torque.y)
        if not all(math.isfinite(value) for value in values):
            self.valid_pub.publish(False)
            if self.support_pub:
                self.support_pub.publish(WrenchStamped(header=msg.header))
            return

        stamp = msg.header.stamp
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        previous_stamp, self.last_stamp = self.last_stamp, stamp
        if not self.ready:
            if previous_stamp is None or (stamp - previous_stamp).to_sec() > 0.5:
                self.first_stamp = stamp
                self.samples = 0
                self.bias = [0.0] * len(values)
            self.samples += 1
            self.bias = [mean + (value - mean) / self.samples
                         for mean, value in zip(self.bias, values)]
            if (stamp - self.first_stamp).to_sec() >= self.bias_duration:
                self.ready = True
                self.ready_pub.publish(True)
                rospy.loginfo("BEETLE bridge: froze unloaded observer bias after %d samples", self.samples)
            return

        fx, fy, fz, tx, ty = (value - mean for value, mean in zip(values, self.bias))
        self.force_pub.publish(-fz)
        center = pressure_center(fx, fy, fz, tx, ty, self.deck_height, self.min_normal_force)
        self.valid_pub.publish(center is not None)
        if center is not None:
            if self.wheelbase > 0:
                self.raw_center_pub.publish(PointStamped(header=msg.header, point=Point(*center, self.deck_height)))
                bounds = self.axle_bounds
                if bounds is not None and 0.0 <= (stamp - bounds[0]).to_sec() <= 0.2:
                    center = (max(bounds[1], min(bounds[2], center[0])), center[1])
            point = PointStamped(header=msg.header)
            point.point.x, point.point.y = center
            point.point.z = self.deck_height
            self.center_pub.publish(point)
        if self.support_pub:
            support = WrenchStamped(header=msg.header)
            if center is not None:
                normal = -fz
                support.wrench.force.z = normal
                support.wrench.torque.x = center[1] * normal
                support.wrench.torque.y = -center[0] * normal
            self.support_pub.publish(support)


if __name__ == "__main__":
    rospy.init_node("bridge_load_estimator")
    try:
        BridgeLoadEstimator()
        rospy.spin()
    except ValueError as error:
        rospy.logfatal("BEETLE bridge estimator: %s", error)
        raise SystemExit(1)

#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PointStamped, WrenchStamped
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
        self.valid_pub.publish(False)
        rospy.Subscriber("/assemble/formation_observer/est_ext_wrench", WrenchStamped,
                         self.update, queue_size=10)

    def update(self, msg):
        if msg.header.frame_id != "assembly_cog" or msg.header.stamp.is_zero():
            return
        force, torque = msg.wrench.force, msg.wrench.torque
        values = (force.x, force.y, force.z, torque.x, torque.y)
        if not all(math.isfinite(value) for value in values):
            self.valid_pub.publish(False)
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
            point = PointStamped(header=msg.header)
            point.point.x, point.point.y = center
            point.point.z = self.deck_height
            self.center_pub.publish(point)


if __name__ == "__main__":
    rospy.init_node("bridge_load_estimator")
    try:
        BridgeLoadEstimator()
        rospy.spin()
    except ValueError as error:
        rospy.logfatal("BEETLE bridge estimator: %s", error)
        raise SystemExit(1)

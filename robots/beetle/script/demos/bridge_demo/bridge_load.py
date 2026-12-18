#!/usr/bin/env python3

import math

import numpy as np
import rospy
from geometry_msgs.msg import Point, Pose, PoseStamped
from tf.transformations import quaternion_matrix

from beetle.msg import BridgeLoad


def axle_pose(pose, offset):
    """Move the tracked origin back to the axle midpoint in cart coordinates."""
    p, q = pose.position, pose.orientation
    rotation = quaternion_matrix((q.x, q.y, q.z, q.w))[:3, :3]
    center = np.array([p.x, p.y, p.z]) - rotation @ offset
    return Pose(Point(*center), q)


def main():
    rospy.init_node("bridge_load")
    mass = float(rospy.get_param("~mass"))
    wheelbase = float(rospy.get_param("~wheelbase"))
    front_axle_fraction = float(rospy.get_param("~front_axle_fraction"))
    offset = np.asarray(rospy.get_param("~mocap_offset", [0, 0, 0]), dtype=float)
    if offset.shape != (3,) or not np.isfinite(offset).all():
        raise ValueError("mocap_offset must be a finite XYZ vector in cart axes")
    if not all(map(math.isfinite, (mass, wheelbase, front_axle_fraction))) or not (
        mass > 0 and wheelbase > 0 and 0 <= front_axle_fraction <= 1
    ):
        raise ValueError("Bridge cart mass, wheelbase or axle load fraction is invalid")

    publisher = rospy.Publisher("/beetle_bridge/load", BridgeLoad, queue_size=1)

    def forward(pose):
        publisher.publish(BridgeLoad(pose.header, axle_pose(pose.pose, offset), mass, wheelbase, front_axle_fraction))

    rospy.Subscriber(rospy.get_param("~cart_pose_topic"), PoseStamped, forward, queue_size=1)
    rospy.spin()


if __name__ == "__main__":
    main()

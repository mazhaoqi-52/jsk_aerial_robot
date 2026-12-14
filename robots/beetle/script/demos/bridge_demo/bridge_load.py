#!/usr/bin/env python3

import math

import rospy
from geometry_msgs.msg import PoseStamped

from beetle.msg import BridgeLoad


def main():
    rospy.init_node("bridge_load")
    mass = float(rospy.get_param("~mass"))
    wheelbase = float(rospy.get_param("~wheelbase"))
    front_axle_fraction = float(rospy.get_param("~front_axle_fraction"))
    if not all(map(math.isfinite, (mass, wheelbase, front_axle_fraction))) or not (
        mass > 0 and wheelbase > 0 and 0 <= front_axle_fraction <= 1
    ):
        raise ValueError("Bridge cart mass, wheelbase or axle load fraction is invalid")

    publisher = rospy.Publisher("/beetle_bridge/load", BridgeLoad, queue_size=1)

    def forward(pose):
        publisher.publish(BridgeLoad(pose.header, pose.pose, mass, wheelbase, front_axle_fraction))

    rospy.Subscriber(rospy.get_param("~cart_pose_topic"), PoseStamped, forward, queue_size=1)
    rospy.spin()


if __name__ == "__main__":
    main()

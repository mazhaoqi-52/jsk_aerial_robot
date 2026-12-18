#!/usr/bin/env python3
import sys
import unittest
from pathlib import Path
from unittest.mock import MagicMock, patch

import rospy
from geometry_msgs.msg import PointStamped, Pose, WrenchStamped
from sensor_msgs.msg import JointState

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'script/demos/bridge_demo'))
from bridge_load_estimator import BridgeLoadEstimator
from bridge_load import axle_pose
from bridge_cart import BridgeCart, WHEELS, WHEEL_RADIUS, cart_sdf


class BridgeLoadTest(unittest.TestCase):
    def test_tracked_origin_to_axle_midpoint(self):
        pose = Pose()
        pose.orientation.w = 1.
        pose.position.z = .13125
        self.assertEqual(axle_pose(pose, [0., 0., 0.]), pose)
        self.assertAlmostEqual(axle_pose(pose, [0., 0., .09125]).position.z, .04)
        # +90 degrees about body Y rotates the vertical offset into world X.
        pose.orientation.y = pose.orientation.w = 0.5 ** 0.5
        center = axle_pose(pose, [.02, -.01, .09125])
        self.assertAlmostEqual(center.position.x, -.09125)
        self.assertAlmostEqual(center.position.y, .01)
        self.assertAlmostEqual(center.position.z, .15125)
        self.assertEqual(center.orientation, pose.orientation)

    def estimator(self, enabled, wheelbase=0.0):
        params = {'~compensate_load': enabled, '~bias_duration': 0.25, '~wheelbase': wheelbase}
        with patch('rospy.get_param', side_effect=params.get), patch('rospy.Subscriber'), \
                patch('rospy.Publisher', side_effect=lambda *a, **kw: MagicMock()), patch('tf.TransformListener'):
            return BridgeLoadEstimator()

    def sample(self, estimator, t, normal=0.0, tx=0.0, ty=0.0):
        m = WrenchStamped()
        m.header.frame_id = 'assembly_cog'
        m.header.stamp = rospy.Time.from_sec(t)
        # Fixed empty-bridge bias plus a horizontal reaction at deck height .10 m.
        m.wrench.force.z = -0.3 - normal
        m.wrench.force.x = 1.0 if normal else 0.0
        m.wrench.torque.x = tx
        m.wrench.torque.y = 0.2 + ty + 0.1*m.wrench.force.x
        estimator.update(m)
        return m.header

    def test_support_direction_bias_and_invalid_contact(self):
        estimator = self.estimator(True)
        self.sample(estimator, 1.0)
        self.sample(estimator, 1.25)
        estimator.support_pub.publish.assert_not_called()
        header = self.sample(estimator, 1.5, normal=4.0, tx=0.2, ty=-1.0)
        support = estimator.support_pub.publish.call_args.args[0]
        self.assertEqual(support.header, header)
        self.assertAlmostEqual(support.wrench.force.z, 4.0)
        self.assertAlmostEqual(support.wrench.torque.x, -0.2)
        self.assertAlmostEqual(support.wrench.torque.y, 1.0)
        self.assertEqual(support.wrench.force.x, 0.0)
        for t, normal in [(1.75, 0.5), (2.0, float('nan'))]:
            self.sample(estimator, t, normal=normal)
            self.assertEqual(estimator.support_pub.publish.call_args.args[0].wrench,
                             WrenchStamped().wrench)

    def test_diagnostics_only(self):
        estimator = self.estimator(False)
        self.assertIsNone(estimator.support_pub)
        for t in (1.0, 1.25):
            self.sample(estimator, t)
        self.sample(estimator, 1.5, normal=4.0)
        estimator.center_pub.publish.assert_called_once()

    def test_axle_projection_and_stale_fallback(self):
        # A half-turn maps a positive deck travel to decreasing assembly X.
        for length in (0.24, 0.32):
            with self.subTest(wheelbase=length):
                est = self.estimator(True, length)
                self.sample(est, 1.0)
                self.sample(est, 1.25)
                midpoint = PointStamped()
                midpoint.header.frame_id = 'beetle3/root'
                midpoint.header.stamp = rospy.Time.from_sec(1.5)
                midpoint.point.x = 0.20
                est.frames.getLatestCommonTime.return_value = midpoint.header.stamp
                est.frames.lookupTransform.return_value = ([0.5, 0, 0], [0, 0, 1, 0])
                est.update_axles(midpoint)
                for t, x, expected in [(1.5, -0.24, 0.3 - length/2), (1.55, 0.3, 0.3),
                                       (1.6, 0.7, 0.3 + length/2), (1.75, -0.24, -0.24)]:
                    self.sample(est, t, normal=4.0, ty=4*x)
                    self.assertAlmostEqual(est.raw_center_pub.publish.call_args.args[0].point.x, x)
                    self.assertAlmostEqual(est.center_pub.publish.call_args.args[0].point.x, expected)
                    self.assertAlmostEqual(est.support_pub.publish.call_args.args[0].wrench.torque.y, -4*expected)
                self.sample(est, 2.0, normal=0.0)
                self.assertEqual(est.support_pub.publish.call_args.args[0].wrench, WrenchStamped().wrench)

    def test_simulated_encoders_use_all_wheels_and_known_start(self):
        self.assertNotIn('encoders', cart_sdf(0.4, 0.24))
        self.assertIn('libgazebo_ros_joint_state_publisher.so', cart_sdf(0.4, 0.24, '/trial/cart'))
        cart = BridgeCart.__new__(BridgeCart)
        cart.start_x, cart.deck_z = -0.06, 0.178
        cart.midpoint_pub = MagicMock()
        joint = JointState()
        joint.header.stamp = rospy.Time.from_sec(2.0)
        joint.name = [w + '_joint' for w in reversed(WHEELS)]
        joint.position = [12, 14, 13, 13]
        cart.publish_midpoint(joint, 'beetle2/root')
        point = cart.midpoint_pub.publish.call_args.args[0]
        self.assertEqual(point.header.frame_id, 'beetle2/root')
        self.assertAlmostEqual(point.point.x, -0.06 + 13*WHEEL_RADIUS)
        joint.name.pop()
        cart.publish_midpoint(joint, 'beetle2/root')
        cart.midpoint_pub.publish.assert_called_once()

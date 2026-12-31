import math
import unittest

from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.time import Time
import rclpy

from sim_robot.livo_localization import LivoLocalization, quaternion_from_matrix, yaw_matrix


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeBroadcaster:
    def __init__(self):
        self.transforms = []

    def sendTransform(self, transform):
        self.transforms.append(transform)


def odom(stamp_ns, x, y, z, yaw):
    msg = Odometry()
    msg.header.frame_id = 'camera_init'
    msg.header.stamp = Time(nanoseconds=int(stamp_ns)).to_msg()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    q = quaternion_from_matrix(yaw_matrix(yaw))
    msg.pose.pose.orientation.x, msg.pose.pose.orientation.y = q[0], q[1]
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q[2], q[3]
    return msg


class LivoLocalizationTest(unittest.TestCase):
    def setUp(self):
        rclpy.init()
        self.node = LivoLocalization(parameter_overrides=[
            Parameter('initial_x', value=-6.5), Parameter('initial_y', value=-3.5),
            Parameter('initial_z', value=0.13), Parameter('initial_yaw', value=0.0),
        ])
        self.node.publisher = FakePublisher()
        self.node.tf_broadcaster = FakeBroadcaster()

    def tearDown(self):
        self.node.destroy_node()
        rclpy.try_shutdown()

    def test_latches_known_takeoff_pose_and_streams_odom(self):
        # FAST-LIVO2 reports its own origin while the quad sits on the pad.
        for i in range(30):
            self.node.on_livo(odom(i * 100_000_000, 0.0, 0.0, 0.0, 0.0))
        published = self.node.publisher.messages
        self.assertTrue(published, 'no /odom output after the stationary window')
        first = published[0]
        self.assertEqual(first.header.frame_id, 'odom')
        self.assertEqual(first.child_frame_id, 'base_link')
        self.assertAlmostEqual(first.pose.pose.position.x, -6.5, places=6)
        self.assertAlmostEqual(first.pose.pose.position.y, -3.5, places=6)
        self.assertAlmostEqual(first.pose.pose.position.z, 0.13, places=6)
        self.assertEqual(len(self.node.tf_broadcaster.transforms), len(published))

    def test_twist_and_pose_follow_livo_motion(self):
        for i in range(30):
            self.node.on_livo(odom(i * 100_000_000, 0.0, 0.0, 0.0, 0.0))
        start = len(self.node.publisher.messages)
        for i in range(1, 16):
            # 1 m/s along camera_init x, level attitude.
            self.node.on_livo(odom(3_000_000_000 + i * 100_000_000, 0.1 * i, 0.0, 0.0, 0.0))
        messages = self.node.publisher.messages[start:]
        self.assertTrue(messages)
        last = messages[-1]
        self.assertGreater(last.pose.pose.position.x, -6.5 + 1.0)
        self.assertAlmostEqual(last.twist.twist.linear.x, 1.0, delta=0.02)
        self.assertLess(abs(last.twist.twist.linear.y), 0.02)

    def test_yaw_rate_from_livo_rotation(self):
        for i in range(30):
            self.node.on_livo(odom(i * 100_000_000, 0.0, 0.0, 0.0, 0.0))
        start = len(self.node.publisher.messages)
        for i in range(1, 16):
            self.node.on_livo(odom(3_000_000_000 + i * 100_000_000, 0.0, 0.0, 0.0, 0.04 * i))
        messages = self.node.publisher.messages[start:]
        last = messages[-1]
        self.assertAlmostEqual(last.twist.twist.angular.z, 0.4, delta=0.02)
        self.assertAlmostEqual(last.pose.pose.orientation.z, math.sin(0.6 / 2), delta=0.01)

    def test_moving_livo_is_not_used_for_alignment(self):
        # A moving stream never latches until it settles.
        for i in range(40):
            self.node.on_livo(odom(i * 100_000_000, 0.2 * i, 0.0, 0.0, 0.0))
        self.assertIsNone(self.node.alignment)
        self.assertEqual(self.node.publisher.messages, [])

    def test_backwards_time_resets_alignment(self):
        for i in range(30):
            self.node.on_livo(odom(i * 100_000_000, 0.0, 0.0, 0.0, 0.0))
        self.assertIsNotNone(self.node.alignment)
        self.node.on_livo(odom(500_000_000, 0.0, 0.0, 0.0, 0.0))
        self.assertIsNone(self.node.alignment)


if __name__ == '__main__':
    unittest.main()

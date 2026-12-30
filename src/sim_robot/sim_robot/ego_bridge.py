"""Bridge between the Office simulation and the vendored EGO-Planner ROS 2 nodes.

The tracker keeps using the RGB-D target follower for visual tracking, but the
3D local trajectory is planned by EGO-Planner:

* /points_fastlio (lidar_link) + /wheel_odom -> /ego/cloud (odom frame)
* /office_demo/follow_goal|search_goal -> /move_base_simple/goal
* /position_cmd (quadrotor_msgs/PositionCommand) -> /cmd_vel (body frame)
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32

from .sensor_mounts import mounts


def rotation_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class EgoBridge(Node):
    def __init__(self):
        super().__init__('ego_bridge')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.lidar_offset = np.asarray(mounts('drone')['lidar_link'], dtype=float)
        self.odom_pos = None
        self.odom_rot = None
        self.odom_yaw = 0.0
        self.odom_stamp = None
        self.odom_receipt = None
        self.last_goal = None
        self.pending_goal = None
        self.last_goal_pub = None
        self.cloud_count = 0
        self.cloud_since = None
        self.target_z = None
        self.target_z_receipt = None
        self.uast_yaw = None
        self.uast_yaw_receipt = None

        self.cloud_pub = self.create_publisher(PointCloud2, '/ego/cloud', 2)
        self.goal_pub = self.create_publisher(PoseStamped, '/move_base_simple/goal', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.create_subscription(Odometry, '/wheel_odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/points_fastlio', self.on_cloud, 2)
        self.create_subscription(PoseStamped, '/office_demo/follow_goal', self.on_follow_goal, 10)
        self.create_subscription(PoseStamped, '/office_demo/search_goal', self.on_follow_goal, 10)
        self.create_subscription(PointStamped, '/office_demo/target_prediction', self.on_prediction, 5)
        self.create_subscription(PositionCommand, '/position_cmd', self.on_position_command, 10)
        self.create_subscription(PoseStamped, '/office_demo/uast_goal', self.on_uast_goal, 10)
        self.create_timer(0.2, self.publish_goal)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_pos = np.array([p.x, p.y, p.z])
        self.odom_rot = rotation_matrix(msg.pose.pose.orientation)
        self.odom_yaw = yaw_of(msg.pose.pose.orientation)
        self.odom_stamp = Time.from_msg(msg.header.stamp)
        self.odom_receipt = self.get_clock().now()

    def on_cloud(self, msg):
        if self.odom_pos is None or self.odom_rot is None:
            return
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return
        if any(fields[k].datatype != fields['x'].datatype for k in ('y', 'z')):
            return
        dt = np.dtype({'names': ['x', 'y', 'z'],
                       'formats': ['<f4', '<f4', '<f4'],
                       'offsets': [fields[k].offset for k in ('x', 'y', 'z')],
                       'itemsize': msg.point_step})
        pts = np.frombuffer(msg.data, dtype=dt)
        xyz = np.column_stack((pts['x'], pts['y'], pts['z'])).astype(np.float64)
        xyz += self.lidar_offset
        world = xyz @ self.odom_rot.T + self.odom_pos
        ok = (np.isfinite(world).all(axis=1) & (world[:, 2] >= 0.05)
              & (world[:, 2] <= 2.8))
        world = world[ok].astype(np.float32)
        if len(world) < 8:
            return
        out = create_cloud_xyz32(msg.header, world)
        out.header.frame_id = 'odom'
        self.cloud_pub.publish(out)
        self.cloud_count += 1
        if self.cloud_since is None:
            self.cloud_since = self.get_clock().now()

    def on_follow_goal(self, msg):
        if msg.header.frame_id not in ('odom', 'world', ''):
            return
        self.pending_goal = (float(msg.pose.position.x), float(msg.pose.position.y))

    def on_uast_goal(self, msg):
        q = msg.pose.orientation
        if abs(q.w) + abs(q.z) > 1e-6:
            self.uast_yaw = 2.0 * math.atan2(q.z, q.w)
            self.uast_yaw_receipt = self.get_clock().now()

    def on_prediction(self, msg):
        if msg.header.frame_id in ('odom', 'world') and math.isfinite(msg.point.z):
            self.target_z = float(msg.point.z)
            self.target_z_receipt = self.get_clock().now()

    def publish_goal(self):
        if self.pending_goal is None or self.odom_pos is None:
            return
        if self.odom_pos[2] < 0.45:
            return
        now = self.get_clock().now()
        if self.cloud_since is None or (now - self.cloud_since).nanoseconds < 500_000_000:
            return
        if self.last_goal_pub is not None and (now - self.last_goal_pub).nanoseconds < 500_000_000:
            return
        x, y = self.pending_goal
        if math.hypot(x - self.odom_pos[0], y - self.odom_pos[1]) < 0.5:
            return
        z = 1.0
        if self.target_z is not None and self.target_z_receipt is not None:
            if (now - self.target_z_receipt).nanoseconds < 2_000_000_000:
                z = max(0.75, min(1.45, self.target_z + 0.15))
        if self.last_goal is not None:
            lx, ly, lz = self.last_goal
            if math.hypot(x - lx, y - ly) < 0.25 and abs(z - lz) < 0.15:
                return
        msg = PoseStamped()
        msg.header.frame_id = 'odom'
        msg.header.stamp = now.to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.last_goal = (x, y, z)
        self.last_goal_pub = now

    def on_position_command(self, msg):
        if self.odom_pos is None:
            return
        v = msg.velocity
        if not all(math.isfinite(value) for value in (v.x, v.y, v.z, msg.yaw_dot)):
            return
        c, s = math.cos(self.odom_yaw), math.sin(self.odom_yaw)
        cmd = Twist()
        cmd.linear.x = float(c * v.x + s * v.y)
        cmd.linear.y = float(-s * v.x + c * v.y)
        cmd.linear.z = float(v.z)
        cmd.angular.z = float(msg.yaw_dot)
        if self.uast_yaw is not None and self.uast_yaw_receipt is not None:
            if (self.get_clock().now() - self.uast_yaw_receipt).nanoseconds < 500_000_000:
                error = math.atan2(math.sin(self.uast_yaw - self.odom_yaw),
                                   math.cos(self.uast_yaw - self.odom_yaw))
                cmd.angular.z = max(-1.8, min(1.8, 1.8 * error))
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = EgoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

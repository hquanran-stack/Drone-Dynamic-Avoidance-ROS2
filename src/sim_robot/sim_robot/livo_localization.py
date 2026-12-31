"""Use FAST-LIVO2 odometry as the flight controller's localisation source.

FAST-LIVO2 publishes ``/aft_mapped_to_init`` in its own ``camera_init`` frame at
the lidar rate (10 Hz) and leaves ``twist`` empty.  The flight controller, the
RGB-D follower and Nav2 all expect an ``odom -> base_link`` pose at 50 Hz, so
this node bridges the two without ever reading Gazebo ground truth:

* It waits for the vehicle to be stationary and for FAST-LIVO2's IMU
  initialisation (gravity alignment) to settle, then latches one fixed rigid
  transform ``camera_init -> odom`` from the *known takeoff pose*
  (``initial_x/y/z/yaw``).  That is an initial-pose setting, exactly like
  telling a localiser where the robot was placed; it is not a continuous
  truth correction.  Any drift after takeoff passes straight into ``/odom``.
* Every LIVO fix is transformed by that constant offset and republished as
  ``nav_msgs/Odometry`` on ``/odom`` with a body-frame twist estimated from
  consecutive poses (FAST-LIVO2's message twist is zero).
* It broadcasts ``odom -> base_link`` for the TF consumers.

The simulation's exact ``/wheel_odom`` stays published for evaluation only;
nothing in the control path subscribes to it.
"""
import math
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


def quaternion_to_matrix(x, y, z, w):
    """Rotation matrix from a quaternion, or ``None`` if it is not usable."""
    norm = x * x + y * y + z * z + w * w
    if not math.isfinite(norm) or norm < 1e-9:
        return None
    s = 2.0 / norm
    return np.array([
        [1.0 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1.0 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1.0 - s * (x * x + y * y)],
    ])


def quaternion_from_matrix(R):
    """Quaternion (x, y, z, w) from a rotation matrix."""
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return x, y, z, w


def pose_matrix(R, t):
    """4x4 homogeneous transform from rotation and translation."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def matrix_pose(T):
    return T[:3, :3], T[:3, 3]


def yaw_matrix(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rotation_angle(R):
    """Rotation magnitude of ``R`` in radians."""
    return math.acos(max(-1.0, min(1.0, (np.trace(R) - 1.0) * 0.5)))


def compose(a, b):
    Ra, ta = a[:3, :3], a[:3, 3]
    Rb, tb = b[:3, :3], b[:3, 3]
    return pose_matrix(Ra @ Rb, Ra @ tb + ta)


def inverse(a):
    R = a[:3, :3]
    return pose_matrix(R.T, -R.T @ a[:3, 3])


class LivoLocalization(Node):
    def __init__(self, **kwargs):
        super().__init__('livo_localization', **kwargs)
        self.set_parameters([rclpy.parameter.Parameter(
            'use_sim_time', rclpy.Parameter.Type.BOOL, True)])

        self.livo_topic = self.declare_parameter('livo_topic', '/aft_mapped_to_init').value
        self.odom_topic = self.declare_parameter('odom_topic', '/odom').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.livo_frame = self.declare_parameter('livo_frame', 'camera_init').value

        # Known vehicle pose in odom when the vehicle is resting at takeoff.
        self.initial_x = float(self.declare_parameter('initial_x', 0.0).value)
        self.initial_y = float(self.declare_parameter('initial_y', 0.0).value)
        self.initial_z = float(self.declare_parameter('initial_z', 0.0).value)
        self.initial_yaw = float(self.declare_parameter('initial_yaw', 0.0).value)
        # How long the LIVO stream must stay quiet before we trust it as the
        # initial pose (covers FAST-LIVO2's IMU init / gravity alignment).
        self.warmup = float(self.declare_parameter('warmup_seconds', 2.0).value)
        self.position_tolerance = float(self.declare_parameter('stationary_position_tolerance', 0.06).value)
        self.angle_tolerance = float(self.declare_parameter('stationary_angle_tolerance', 0.06).value)
        self.twist_alpha = float(self.declare_parameter('twist_alpha', 0.5).value)

        start = pose_matrix(
            yaw_matrix(self.initial_yaw),
            np.array([self.initial_x, self.initial_y, self.initial_z], dtype=float),
        )
        self.start_pose = start

        self.alignment = None       # T_odom_livo, latched once
        self.samples = deque()      # (stamp_ns, T_livo_body) while settling
        self.settled_since = None
        self.last_pose = None       # (stamp_ns, T_odom_body) for twist
        self.linear = np.zeros(3)
        self.angular = np.zeros(3)
        self.last_stamp_ns = None
        self.last_warning_ns = None
        self.latched_stamp_ns = None

        self.publisher = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Odometry, self.livo_topic, self.on_livo, qos_profile_sensor_data)
        self.create_timer(0.5, self.check_stale)
        self.get_logger().info(
            f'LIVO localisation: {self.livo_topic} -> {self.odom_topic} '
            f'(takeoff pose x={self.initial_x:.2f} y={self.initial_y:.2f} '
            f'z={self.initial_z:.2f} yaw={self.initial_yaw:.2f} rad)')

    # ------------------------------------------------------------------
    def on_livo(self, msg):
        if msg.header.frame_id != self.livo_frame:
            return
        stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp_ns <= 0:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
            return
        R = quaternion_to_matrix(q.x, q.y, q.z, q.w)
        if R is None:
            return
        T_livo_body = pose_matrix(R, np.array([p.x, p.y, p.z], dtype=float))

        # Sim time jumped backwards (world reset or bag loop): start over.
        if self.last_stamp_ns is not None and stamp_ns < self.last_stamp_ns:
            self.reset('LIVO timestamp jumped backwards; waiting for a fresh stationary window')
        self.last_stamp_ns = stamp_ns

        if self.alignment is None:
            if not self.collect_stationary(stamp_ns, T_livo_body):
                return
            # Latch: odom <- livo = (known takeoff pose) * inverse(current livo pose)
            self.alignment = compose(self.start_pose, inverse(self.samples[-1][1]))
            self.latched_stamp_ns = stamp_ns
            self.last_pose = None
            self.linear = np.zeros(3)
            self.angular = np.zeros(3)
            self.get_logger().info(
                f'LIVO aligned after {self.warmup:.1f}s stationary window; '
                'ground-truth odometry is no longer used for control')
            self.samples.clear()

        T_odom_body = compose(self.alignment, T_livo_body)
        self.publish(stamp_ns, T_odom_body)

    def reset(self, reason):
        self.get_logger().warning(reason)
        self.alignment = None
        self.samples.clear()
        self.last_pose = None
        self.latched_stamp_ns = None

    def collect_stationary(self, stamp_ns, T_livo_body):
        """Return True once the LIVO pose has been still for ``warmup`` seconds."""
        self.samples.append((stamp_ns, T_livo_body))
        horizon = int(self.warmup * 1e9)
        while self.samples and stamp_ns - self.samples[0][0] > horizon:
            self.samples.popleft()
        if stamp_ns - self.samples[0][0] < horizon:
            return False
        newest = self.samples[-1][1]
        for _, T in self.samples:
            if float(np.linalg.norm(T[:3, 3] - newest[:3, 3])) > self.position_tolerance:
                # Moving or still settling (e.g. gravity alignment just jumped):
                # restart the window from the newest sample.
                self.samples.clear()
                self.samples.append((stamp_ns, newest))
                return False
            if rotation_angle(T[:3, :3].T @ newest[:3, :3]) > self.angle_tolerance:
                self.samples.clear()
                self.samples.append((stamp_ns, newest))
                return False
        return True

    def publish(self, stamp_ns, T_odom_body):
        R, t = matrix_pose(T_odom_body)
        x, y, z, w = quaternion_from_matrix(R)

        linear = np.zeros(3)
        angular = np.zeros(3)
        if self.last_pose is not None:
            previous_ns, T_previous = self.last_pose
            dt = (stamp_ns - previous_ns) * 1e-9
            if 0.01 <= dt <= 0.35:
                R_previous, t_previous = matrix_pose(T_previous)
                world_velocity = (t - t_previous) / dt
                body_velocity = R.T @ world_velocity
                yaw = math.atan2(R[1, 0], R[0, 0])
                yaw_previous = math.atan2(R_previous[1, 0], R_previous[0, 0])
                yaw_rate = wrap_angle(yaw - yaw_previous) / dt
                a = self.twist_alpha
                self.linear = a * body_velocity + (1.0 - a) * self.linear
                self.angular = a * np.array([0.0, 0.0, yaw_rate]) + (1.0 - a) * self.angular
            elif dt > 0.35:
                # Skip a gap instead of differentiating across it.
                self.last_pose = None
                self.linear = np.zeros(3)
                self.angular = np.zeros(3)

        if self.last_pose is not None:
            linear, angular = self.linear, self.angular
        if self.last_pose is None or stamp_ns > self.last_pose[0]:
            self.last_pose = (stamp_ns, T_odom_body)

        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        pose = msg.pose.pose
        pose.position.x, pose.position.y, pose.position.z = float(t[0]), float(t[1]), float(t[2])
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = x, y, z, w
        twist = msg.twist.twist
        twist.linear.x, twist.linear.y, twist.linear.z = (float(v) for v in linear)
        twist.angular.x, twist.angular.y, twist.angular.z = (float(v) for v in angular)
        for i in range(6):
            msg.pose.covariance[i * 6 + i] = 0.01 if i < 3 else 0.02
            msg.twist.covariance[i * 6 + i] = 0.02 if i < 3 else 0.05
        self.publisher.publish(msg)

        transform = TransformStamped()
        transform.header.stamp = msg.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = float(t[0])
        transform.transform.translation.y = float(t[1])
        transform.transform.translation.z = float(t[2])
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def check_stale(self):
        if self.alignment is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        age = (now_ns - self.last_stamp_ns) * 1e-9
        if age > 0.6 and (self.last_warning_ns is None
                          or (now_ns - self.last_warning_ns) * 1e-9 > 2.0):
            self.last_warning_ns = now_ns
            self.get_logger().warning(
                f'No LIVO fix for {age:.2f}s; flight controller sees stale odometry and holds')


def main():
    rclpy.init()
    node = LivoLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

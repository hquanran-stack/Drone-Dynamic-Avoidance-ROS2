"""Sample the latest odometry at each planner command, without publishing control."""

import csv
import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node("check_ego_tracking")
    state = {}
    with open(sys.argv[1], "x", buffering=1) as stream:
        writer = csv.writer(stream)
        writer.writerow(
            [
                "odom_s",
                "owner",
                "trajectory_id",
                "position_error_m",
                "speed_mps",
                "cmd_stamp_s",
            ]
        )

        def sample(cmd):
            if "odom" not in state:
                return
            odom = state["odom"]
            p = odom.pose.pose.position
            v = cmd.velocity
            stamp = odom.header.stamp
            writer.writerow(
                [
                    stamp.sec + stamp.nanosec * 1e-9,
                    state.get("owner", ""),
                    cmd.trajectory_id,
                    math.dist(
                        [p.x, p.y, p.z],
                        [cmd.position.x, cmd.position.y, cmd.position.z],
                    ),
                    math.hypot(v.x, v.y, v.z),
                    cmd.header.stamp.sec + cmd.header.stamp.nanosec * 1e-9,
                ]
            )

        node.create_subscription(
            Odometry, "/wheel_odom", lambda m: state.update(odom=m), 10
        )
        node.create_subscription(
            String, "/office_demo/uast_status", lambda m: state.update(owner=m.data), 10
        )
        node.create_subscription(PositionCommand, "/position_cmd", sample, 10)
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()

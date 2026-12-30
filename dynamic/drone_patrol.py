#!/usr/bin/env python3
"""Continuously patrol the tracker drone through the dynamic office & gates using Nav2."""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

# Drone odom frame is aligned with Gazebo world frame (pad at (-6.5, -3.5))!
PATROL_GOALS = [
    ('W1_west_corridor',     -2.0, -3.5),
    ('W2_central_doorway',    1.5,  0.0),
    ('W3_east_annex_entry',   6.5,  1.5),
    ('W4_east_north_aisle',   4.0,  3.8),
    ('W5_return_home',       -6.5, -3.5),
]

STATUS = {
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
}


class DronePatrol(Node):
    def __init__(self):
        super().__init__('drone_dynamic_patrol')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.bt_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.gt = None
        self.create_subscription(Odometry, '/ground_truth', self.on_gt, 10)

    def on_gt(self, msg):
        p = msg.pose.pose.position
        self.gt = (p.x, p.y, p.z)

    def wait_ready(self):
        print('[patrol] Waiting for Nav2 bt_navigator ACTIVE and drone takeoff...', flush=True)
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.bt_state.service_is_ready():
                fut = self.bt_state.call_async(GetState.Request())
                t0 = time.monotonic()
                while not fut.done() and time.monotonic() - t0 < 1.5:
                    rclpy.spin_once(self, timeout_sec=0.05)
                if fut.done() and fut.result() and fut.result().current_state.id == 3:
                    break
        # Wait until drone reaches hover height (> 0.45 m)
        t0 = time.monotonic()
        while rclpy.ok() and time.monotonic() - t0 < 20.0:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.gt is not None and self.gt[2] >= 0.48:
                break
        time.sleep(1.5)
        print(f'[patrol] Ready! drone gt={self.gt}', flush=True)

    def run_loop(self):
        idx = 0
        while rclpy.ok():
            name, x, y = PATROL_GOALS[idx % len(PATROL_GOALS)]
            idx += 1
            goal = NavigateToPose.Goal()
            ps = PoseStamped()
            ps.header.frame_id = 'odom'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            goal.pose = ps
            print(f'[patrol] -> {name} odom=({x:.1f}, {y:.1f})', flush=True)
            f = self.client.send_goal_async(goal)
            while rclpy.ok() and not f.done():
                rclpy.spin_once(self, timeout_sec=0.1)
            gh = f.result()
            if not gh or not gh.accepted:
                print(f'[patrol] {name} REJECTED, retrying...', flush=True)
                time.sleep(1.5)
                continue
            rf = gh.get_result_async()
            while rclpy.ok() and not rf.done():
                rclpy.spin_once(self, timeout_sec=0.2)
            st = STATUS.get(rf.result().status, str(rf.result().status))
            print(f'[patrol] {name} => {st} | drone gt={tuple(round(v, 2) for v in self.gt) if self.gt else None}', flush=True)
            time.sleep(0.8)


def main():
    rclpy.init()
    node = DronePatrol()
    try:
        node.wait_ready()
        node.run_loop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

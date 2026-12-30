#!/usr/bin/env python3
"""Continuously patrol the tracker drone through the dynamic office & gates using Nav2.

The five named patrol waypoints are reached through intermediate via points.  The
route threads the fixed swept bands of the five moving obstacles instead of
entering the pinch gaps they leave between themselves and the walls, so a box
reversing course cannot trap the drone.  Nav2 still reacts to the moving
obstacles in its lidar costmaps on every segment.

Set PATROL_CYCLES=N to stop after N complete patrol rounds (0 = run forever).
"""
import os
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

# Drone odom frame is aligned with Gazebo world frame (pad at (-6.5, -3.5))!
# Named patrol waypoints (the five stops of one patrol round).
PATROL_GOALS = [
    ('W1_west_corridor',     -2.0, -3.5),
    ('W2_central_doorway',    1.5,  0.0),
    ('W3_east_annex_entry',  7.25,  1.4),
    ('W4_east_north_aisle',   4.0,  3.8),
    ('W5_return_home',       -6.5, -3.5),
]

# One patrol round, including via points.  Waypoint names in PATROL_GOALS mark
# the five stops; every other entry is a navigation via point.
ROUTE = [
    ('via_west_north',       -6.5, -0.2),   # north of the west-room sweeps
    ('via_west_entry',       -2.4, -0.2),
    ('W1_west_corridor',     -2.0, -3.5),
    ('via_door_corridor_s',  -0.65, -3.5),  # corridor between doorway box and wall
    ('via_door_corridor_n',  -0.65,  0.0),
    ('via_doorway_east',      0.65,  0.0),  # through the central doorway
    ('W2_central_doorway',    1.5,  0.0),
    ('via_east_north',        1.5,  3.5),   # north of the east-room sweeps
    ('via_annex_north',       7.25, 3.5),
    ('W3_east_annex_entry',   7.25, 1.4),
    ('via_annex_north_r',     7.25, 3.5),
    ('W4_east_north_aisle',   4.0,  3.8),
    ('via_east_north_r',      1.5,  3.5),
    ('via_east_center',       1.5,  0.0),
    ('via_doorway_east_r',    0.65, 0.0),
    ('via_door_corridor_n_r', -0.65, 0.0),
    ('via_door_corridor_s_r', -0.65, -3.5),
    ('via_west_corridor_r',   -2.4, -3.5),
    ('via_west_entry_r',      -2.4, -0.2),
    ('via_west_north_r',      -6.5, -0.2),
    ('W5_return_home',        -6.5, -3.5),
]

GOAL_NAMES = {name for name, _, _ in PATROL_GOALS}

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

    def _send_goal(self, name, x, y, attempt):
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = 'odom'
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.orientation.w = 1.0
        goal.pose = ps
        print(f'[patrol] -> {name} odom=({x:.2f}, {y:.2f})'
              + (f' (retry {attempt})' if attempt > 1 else ''), flush=True)
        f = self.client.send_goal_async(goal)
        while rclpy.ok() and not f.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        gh = f.result()
        if not gh or not gh.accepted:
            print(f'[patrol] {name} REJECTED', flush=True)
            return 'REJECTED'
        rf = gh.get_result_async()
        while rclpy.ok() and not rf.done():
            rclpy.spin_once(self, timeout_sec=0.2)
        if not rclpy.ok():
            return 'SHUTDOWN'
        return STATUS.get(rf.result().status, str(rf.result().status))

    def run_loop(self, cycles=0):
        completed = 0
        while rclpy.ok():
            reached = set()
            for step, (name, x, y) in enumerate(ROUTE, 1):
                if not rclpy.ok():
                    return
                status = 'REJECTED'
                for attempt in range(1, 4):
                    status = self._send_goal(name, x, y, attempt)
                    if status != 'REJECTED':
                        break
                    time.sleep(1.5)
                if status != 'SUCCEEDED':
                    pass
                elif name in GOAL_NAMES:
                    reached.add(name)
                print(f'[patrol] {name} => {status} | drone gt='
                      f'{tuple(round(v, 2) for v in self.gt) if self.gt else None}', flush=True)
                time.sleep(0.5)
            completed += 1
            print(f'[patrol] round {completed} done: {len(reached)}/{len(PATROL_GOALS)} patrol goals reached',
                  flush=True)
            if cycles > 0 and completed >= cycles:
                print(f'[patrol] stopping after {completed} round(s)', flush=True)
                return


def main():
    cycles = int(os.environ.get('PATROL_CYCLES', '0') or '0')
    rclpy.init()
    node = DronePatrol()
    try:
        node.wait_ready()
        node.run_loop(cycles)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

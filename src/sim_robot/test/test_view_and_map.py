import unittest

import numpy as np
from sim_robot.ego_local_map import nearest_pose, swept_returns, transform_registered
from sim_robot.gate_clearance import GateClearance
from sim_robot.vertical_avoidance import approach_floor, recovery_descent


class ViewAndMapTest(unittest.TestCase):
    def test_descent_limits(self):
        self.assertAlmostEqual(recovery_descent(1., 2., 1., 1.5), -.48)
        for below in (None, .6, np.nan):
            self.assertIsNone(recovery_descent(1., 2., 1., below))
        for age in (-1., .1, 9.):
            self.assertIsNone(recovery_descent(age, 2., 1., 1.5))
        self.assertIsNotNone(recovery_descent(6., 2., 1., 1.5))
        self.assertIsNone(recovery_descent(1., 1.1, 1., 1.5))

    def test_3d_corridor_obstacle_and_target_exclusion(self):
        clearance = GateClearance((0.203, 0.0, 0.032))
        clearance.rays = (np.zeros((1, 8)), np.zeros((6, 1)))
        clearance.depth = np.full((6, 8), np.inf, dtype=np.float32)
        clearance.depth[2, 2:6] = 0.6
        clearance.rays[0][0, 2:6] = -0.1
        clearance.rays[1][2, 0] = -0.2
        obstacle = clearance.corridor_obstacle(1.0)
        self.assertIsNotNone(obstacle)
        self.assertAlmostEqual(obstacle[0], 0.803, places=3)
        self.assertAlmostEqual(obstacle[1], -0.088, places=3)
        target_body = np.array([0.803, -0.06, -0.088])
        self.assertIsNone(clearance.corridor_obstacle(1.0, target_body))

    def test_3d_corridor_obstacle_below_body_envelope(self):
        clearance = GateClearance((0.203, 0.0, 0.032))
        clearance.rays = (np.zeros((1, 8)), np.zeros((6, 1)))
        clearance.depth = np.full((6, 8), np.inf, dtype=np.float32)
        clearance.rays[0][0, 2:6] = -0.1
        clearance.depth[2, 2:6] = 0.6
        clearance.rays[1][2, 0] = -0.2      # 0.088 m above the body
        clearance.depth[3, 2:6] = 0.6
        clearance.rays[1][3, 0] = -0.7      # 0.388 m below the body (pedestrian head)
        clearance.depth[4, 2:6] = 0.6
        clearance.rays[1][4, 0] = -1.5      # too far below the envelope
        body = clearance.corridor_obstacle(1.0)
        self.assertIsNotNone(body)
        self.assertAlmostEqual(body[1], 0.032 - 0.2 * 0.6, places=3)
        obstacle = clearance.corridor_obstacle(1.0, below_margin=.45)
        self.assertIsNotNone(obstacle)
        self.assertAlmostEqual(obstacle[1], 0.032 - 0.7 * 0.6, places=3)
        self.assertAlmostEqual(obstacle[2], 0.032 - 0.2 * 0.6, places=3)

    def test_floor_holds_descent_above_a_surface_top(self):
        # A gate overflight surface (top 2.0 m, required height 2.46 m) still
        # acts as a floor when the drone has already descended to 2.2 m above
        # the beam, but not when it is passing through the opening below it.
        history = [(100.0, np.array([0.6, -0.1]), 2.46)]
        self.assertAlmostEqual(
            approach_floor(history, 101.0, np.array([0.9, 0.2, 2.2]), np.zeros(3), 4.0), 2.46)
        self.assertEqual(
            approach_floor(history, 101.0, np.array([0.9, 0.2, 1.7]), np.zeros(3), 4.0), 0.0)

    def test_time_match_and_frames(self):
        lio = (np.array([3., 2., 1.]), np.array([[0,-1,0],[1,0,0],[0,0,1]]))
        odom = (np.array([-4., 2., 1.]), np.eye(3))
        hist = [(100, *lio)]
        self.assertIsNone(nearest_pose(hist, 150, 45))
        pts = transform_registered(np.array([[3.,3.,1.]]), nearest_pose(hist, 125, 45), odom)
        np.testing.assert_allclose(pts, [[-3.,2.,1.]])

    def test_forecast_geometry_and_target_exclusion(self):
        pts = np.array([[1.,2.,z] for z in (.2,.4,.6,.8)])
        mover = [(np.array([1.,2.]),np.array([.5,0.]))]
        swept = swept_returns(pts, mover)
        np.testing.assert_allclose(swept[-4:], pts + [.4,0.,0.])
        self.assertFalse(len(swept_returns(pts,mover,np.array([1.,2.]))))

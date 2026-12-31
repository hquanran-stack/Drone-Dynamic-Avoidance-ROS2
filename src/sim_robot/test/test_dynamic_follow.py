import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from geometry_msgs.msg import Point
from rclpy.time import Time

from sim_robot.gate_approach import approach
from sim_robot.attitude import pursuit_limits
from sim_robot.motion_cost import front_cost
from sim_robot.proximity import LocalAvoidance
from sim_robot.target_follower import TargetFollower
from sim_robot.target_prediction import TargetPrediction
from sim_robot.vertical_avoidance import crossing_height, visible_height, approach_floor


class DynamicFollowTest(unittest.TestCase):
    def test_low_confidence_image_hint_is_ignored(self):
        from builtin_interfaces.msg import Time as TimeMsg
        from sim_robot.target_follower import MIN_IMAGE_CONFIDENCE

        def hint(sec, bearing, confidence):
            return SimpleNamespace(
                header=SimpleNamespace(stamp=TimeMsg(sec=sec, nanosec=0)),
                vector=SimpleNamespace(x=bearing, y=0.0, z=confidence))

        node = SimpleNamespace(image_bearings=[], image_last_stamp=None,
                               image_blank_since=None, exit_search=None)
        TargetFollower.observe_image_target(
            node, hint(10, .40, MIN_IMAGE_CONFIDENCE - .01))
        self.assertEqual(node.image_bearings, [])
        self.assertEqual(node.image_blank_since, 10.0)
        self.assertIsNone(TargetFollower.live_image_bearing(node, 10.05, 0.0))
        TargetFollower.observe_image_target(
            node, hint(11, .40, MIN_IMAGE_CONFIDENCE))
        self.assertEqual(len(node.image_bearings), 1)
        self.assertIsNone(node.image_blank_since)

    def test_trail_chase_goal_follows_target_path_around_obstacle(self):
        fake = SimpleNamespace(target_trail=[
            (1.0, 0.0, 0.0), (1.5, 1.0, 0.0), (2.0, 1.0, 1.0), (2.5, 1.0, 2.0)])
        predicted = Point(x=1.0, y=3.0, z=1.5)
        goal = TargetFollower.trail_chase_goal(
            fake, SimpleNamespace(x=0.0, y=0.0), predicted, 2.6)
        self.assertAlmostEqual(goal.x, 1.0)
        self.assertAlmostEqual(goal.y, 1.0)
        self.assertIsNone(TargetFollower.trail_chase_goal(
            fake, SimpleNamespace(x=0.0, y=0.0), None, 2.6))

    def test_prediction_extrapolates_through_a_loss(self):
        predictor = TargetPrediction()
        for step in range(4):
            predictor.observe(10.0 + .1 * step, Point(x=1.0 + .13 * step, y=2.0, z=1.5))
        self.assertAlmostEqual(
            predictor.estimate(10.5, lead=.2, max_age=.95)[0],
            1.0 + .13 * 3 + .4 * (.13 / .1))
        self.assertIsNone(predictor.estimate(12.0, max_age=.95))
        extended = predictor.estimate(12.0, lead=.2, max_age=3.0)
        self.assertIsNotNone(extended)
        self.assertGreater(extended[0], 2.0)

    def test_gate_descent_with_moving_obstacle_below(self):
        seen = [(21.4,np.array([2.8,-.9]),2.12)]
        here = np.array([2.1,-.7,2.07])
        vel = np.array([.7,0.,0.])
        self.assertGreater(approach_floor(seen,22.7,here,vel,2.2),2.)
        self.assertEqual(approach_floor(seen,25.,here,vel,2.2),0.)
        here[0] = 4.2
        self.assertEqual(approach_floor(seen,22.7,here,vel,2.2),0.)

    def test_pinched_gate_approach(self):
        recover = approach(.66,1.25,1.,1.,.5,1.6,.84,0.,0.,0.,2.5)
        self.assertLess(recover[0],0.)
        self.assertEqual(recover[1],0.)

    def test_gate_center_and_drift(self):
        center = approach(1.,0.,1.,1.,.5,1.6,.84,0.,0.,0.,2.5)
        self.assertGreater(center[0],1.)
        self.assertEqual(center[1:], (0.,0.,0.))
        drift = approach(.45,.29,1.,1.,.5,1.6,.84,0.,.6,0.,2.5)
        self.assertEqual(drift[0],0.)
        self.assertLess(drift[1],0.)

    def test_gate_rejects_high_or_sideways_entry(self):
        high = approach(.50,0.,1.9,1.,.5,1.6,.84,0.,0.,0.,2.5)
        self.assertEqual(high[0],0.)
        self.assertLess(high[2],0.)
        turn = approach(.8,.1,1.,1.,.5,1.6,.84,1.45,0.,0.,2.5)
        self.assertEqual(turn[:2], (0.,0.))
        self.assertGreater(turn[3],0.)

    def test_angular_speed_and_view_limit(self):
        straight, _ = pursuit_limits(0.,0.,0.,2.5,0.,2.5,.05)
        turning, yaw = pursuit_limits(0.,0.,1.8,2.5,1.8,2.5,.05)
        self.assertEqual(straight,2.5)
        self.assertLess(turning,1.25)
        self.assertLess(abs(yaw),1.)
        for roll,pitch,edge in [(.38,0.,0.),(0.,-.38,0.),(0.,0.,.95)]:
            cap,_ = pursuit_limits(roll,pitch,0.,2.5,0.,2.5,edge)
            self.assertLess(cap,straight)

    def test_passing_behind_is_cheaper_and_reverses(self):
        times = np.array([.5, 1.])
        paths = np.array([[[0., .7], [0., .85]], [[0., -.7], [0., -.85]]])
        for direction in [-1., 1.]:
            costs = front_cost(paths, times, np.zeros(2), np.array([0., direction*.4]))
            self.assertGreater(direction*(costs[0]-costs[1]), 0)

    def test_transverse_cluster_and_missing_scan(self):
        planner = LocalAvoidance()
        origin = np.zeros(3)
        for i in range(6):
            cloud = np.array([[1.3, y+.04*i-.3, 0.] for y in np.linspace(-.18,.18,100)])
            planner.observe(i*.1,cloud,origin,origin,np.eye(3))
        self.assertEqual(len(planner.moving),1)
        self.assertAlmostEqual(planner.moving[0][1][1], .4, delta=.1)
        self.assertEqual(planner.select(1.,origin,origin,[1.,0.],0.), (0.,0.,'NO_SCAN'))

    def test_stationary_wall_during_ego_motion(self):
        planner = LocalAvoidance()
        for i in range(6):
            pos = np.array([i*.04,0.,0.])
            cloud = np.array([[1.3,y,0.] for y in np.linspace(-.23,.23,200)])
            planner.observe(i*.1,cloud-pos,np.zeros(3),pos,np.eye(3))
        self.assertFalse(planner.moving)

    def test_wall_behind_and_crossing_ahead(self):
        planner = LocalAvoidance()
        planner.hits = np.array([[-.47,0.],[.62,0.]])
        planner.flow = np.array([[0.,0.],[-.30,0.]])
        planner.stamp = 1.
        vx,vy,_ = planner.select(1., np.zeros(3), np.zeros(3), [.8,0.], 0.)
        self.assertGreaterEqual(vx,-.15)
        self.assertGreater(abs(vy),.10)

    def test_expired_target_stops_pursuit(self):
        p = SimpleNamespace(x=1.,y=2.,z=1.)
        node = SimpleNamespace(bounded_recovery=True, last_target=Point(x=5.,y=1.,z=1.),
             latest_trail_point=(1.,5.,1.), get_clock=lambda:SimpleNamespace(now=lambda:Time(seconds=31)),
             exit_search=None, set_phase=Mock(), uast_goal=Mock(), search_goals=Mock())
        TargetFollower.update_uast(node, (p,0.),None,None,31_000_000_000)
        goal = node.uast_goal.publish.call_args.args[0].pose.position
        self.assertEqual((goal.x,goal.y),(p.x,p.y))
        node.set_phase.assert_called_with('SEARCHING')

    def test_keep_close_low_target_in_view(self):
        mount = (.20,0.,0.)
        k = (381.,381.,320.,240.)
        self.assertLess(visible_height(.8,1.9,mount,k),1.7)
        self.assertGreater(visible_height(1.2,4.,mount,k),2.2)

    def test_no_overflight_if_top_clipped(self):
        camera = SimpleNamespace(depth=np.ones((90,90)),mount=(0.,0.,0.),
            rays=(np.zeros((1,90)),np.linspace(.6,-.6,90)[:,None]))
        self.assertIsNone(crossing_height(camera,np.eye(3),1.,2.2))
        camera.depth[:36] = np.inf
        self.assertGreater(crossing_height(camera,np.eye(3),1.,2.2),1.3)

    def test_floor_memory_above_drone_is_ignored(self):
        # A 2.0 m-top gate requires a 2.46 m overflight; a drone inside the
        # opening below the top must not be pushed up by that memory.
        seen = [(21.4, np.array([2.8, -.9]), 2.46)]
        here = np.array([2.1, -.7, 1.70])
        velocity = np.array([.7, 0., 0.])
        self.assertEqual(approach_floor(seen, 22.7, here, velocity, 4.0), 0.)

    def test_crossing_height_tolerates_sparse_depth_slab(self):
        depth = np.full((90, 90), np.inf)
        # Eight low points, but the nearest return is far from the 8th
        # percentile, so the distance slab would otherwise be empty.
        depth[4, 4] = 0.3
        depth[4, 5:12] = 1.5
        camera = SimpleNamespace(depth=depth, mount=(0., 0., 0.),
            rays=(np.zeros((1, 90)), np.zeros((90, 1))))
        self.assertIsNone(crossing_height(camera, np.eye(3), .6, 2.2))


if __name__ == '__main__':
    unittest.main()

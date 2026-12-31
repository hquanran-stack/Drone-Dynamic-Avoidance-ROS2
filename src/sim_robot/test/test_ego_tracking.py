import unittest

import numpy as np
from sim_robot.ego_bridge import tracking_velocity


class EgoTrackingTest(unittest.TestCase):
    def test_stop_and_disabled(self):
        for v, gain in ((np.zeros(3), 0.85), (np.ones(3), 0.0)):
            np.testing.assert_equal(tracking_velocity(v, np.ones(3), gain), v)

    def test_position_correction(self):
        v = tracking_velocity(
            np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.2, -0.1]), 0.85
        )
        np.testing.assert_allclose(v, [1.0, 0.17, -0.085])

    def test_limits_and_direction(self):
        for speed in (0.04, 0.5, 1.8):
            v = np.array([speed, 0.0, 0.0])
            for error in (np.ones(3), -np.ones(3)):
                result = tracking_velocity(v, error, 0.85)
                self.assertLessEqual(np.linalg.norm(result), 1.800001)
                self.assertLessEqual(np.linalg.norm(result - v), 0.450001)
                self.assertGreater(result[0], 0.0)

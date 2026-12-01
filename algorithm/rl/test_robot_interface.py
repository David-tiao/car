import math
import unittest
from robot_interface import Pose, observation, candidate_twist, integrate, MAX_V, MAX_W


class ContractTests(unittest.TestCase):
    def test_forward(self):
        self.assertEqual(candidate_twist((1, 0, 0)), (MAX_V, 0, 0))

    def test_diagonal_limit(self):
        x, y, w = candidate_twist((1, 1, -1))
        self.assertAlmostEqual(math.hypot(x, y), MAX_V)
        self.assertEqual(w, -MAX_W)

    def test_reject_invalid(self):
        for action in [(2, 0, 0), (0, float('nan'), 0), (0, 0), (0, 0, float('inf'))]:
            with self.subTest(action=action), self.assertRaises(ValueError):
                candidate_twist(action)

    def test_body_frame(self):
        x, y, _, _ = observation(Pose(1, 1, math.pi / 2), (1, 2))
        self.assertGreater(x, 0)
        self.assertAlmostEqual(y, 0)
        pose = integrate(Pose(1, 1, math.pi / 2), (1, 0, 0))
        self.assertAlmostEqual(pose.x, 1)
        self.assertGreater(pose.y, 1)

    def test_observation_range(self):
        for yaw in [0, math.pi / 4, math.pi / 2, -math.pi]:
            self.assertTrue(all(abs(v) <= 1.00000001 for v in observation(Pose(0, 0, yaw), (2.4, 2.4))))

    def test_outside_rejected(self):
        with self.assertRaises(ValueError):
            observation(Pose(-0.1, 1, 0), (1, 1))

    def test_zero(self):
        pose = Pose(1, 1, 0)
        self.assertEqual(integrate(pose, (0, 0, 0)), pose)


if __name__ == "__main__":
    unittest.main()

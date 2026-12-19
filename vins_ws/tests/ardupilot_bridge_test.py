"""Check the coordinate and reset conventions with ROS 2 Humble sourced."""

import math
from pathlib import Path
import sys
import unittest

import numpy as np
from geometry_msgs.msg import Pose
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from flight_odometry import PoseStream, WORLD_TO_FRD, convert_pose


class ArduPilotBridgeTest(unittest.TestCase):
    def test_body_offset_rotates_with_imu(self):
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = 1.0, 2.0, 3.0
        pose.orientation.z = pose.orientation.w = math.sqrt(0.5)
        mount = Rotation.from_quat([-0.5, -0.5, -0.5, 0.5])

        position, attitude = convert_pose(pose, mount, [0.2, 0.0, 0.0], WORLD_TO_FRD)

        np.testing.assert_allclose(position, [1.0, -2.2, -3.0], atol=1e-9)
        np.testing.assert_allclose(
            Rotation.from_quat(attitude).as_matrix(),
            [[0., 0., -1.], [0., -1., 0.], [-1., 0., 0.]], atol=1e-9,
        )

    def test_stale_duplicate_and_future_samples(self):
        stream = PoseStream(250_000_000)
        self.assertFalse(stream.is_fresh(1_000_000_000, 1_300_000_000))
        self.assertFalse(stream.is_fresh(1_000_000_000, 999_999_999))
        self.assertTrue(stream.is_fresh(1_000_000_000, 1_020_000_000))
        stream.observe(1_000_000_000)
        self.assertFalse(stream.is_fresh(1_000_000_000, 1_020_000_000))

    def test_warmup_and_counter_after_reset(self):
        stream = PoseStream(250_000_000)
        stamps = [1_000_000_000 + i * 260_000_000 for i in range(5)]
        self.assertEqual([stream.observe(stamp) for stamp in stamps],
                         [False, False, False, False, True])
        self.assertEqual(stream.publish(), 0)
        stream.reset(2_050_000_000)
        self.assertFalse(stream.is_fresh(2_045_000_000, 2_051_000_000))
        stamps = [2_100_000_000 + i * 50_000_000 for i in range(5)]
        self.assertEqual([stream.observe(stamp) for stamp in stamps],
                         [False, False, False, False, True])
        self.assertEqual(stream.publish(), 1)
        stream.reset(2_050_000_000)
        self.assertTrue(stream.observe(2_350_000_000))
        self.assertEqual(stream.publish(), 1)
        self.assertFalse(stream.observe(3_000_000_000))
        for i in range(1, 5):
            stream.observe(3_000_000_000 + i * 50_000_000)
        self.assertEqual(stream.publish(), 1)


if __name__ == "__main__":
    unittest.main()

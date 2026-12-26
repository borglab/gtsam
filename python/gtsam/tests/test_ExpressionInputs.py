"""Tests for simultaneous factor input substitution."""

import unittest

import numpy as np

import gtsam
from gtsam import expressions as e


class TestExpressionInputs(unittest.TestCase):
    def test_two_inputs(self):
        noise = gtsam.noiseModel.Unit.Create(3)
        original = gtsam.BetweenFactorPoint3(1, 2, np.zeros(3), noise)
        self.assertIs(e.bind(original, {}), original)
        factor = e.bind(original, {
            1: e.Vector3.constant(np.ones(3)),
            2: e.add(e.Vector3(3), e.Vector3(4)),
        })
        values = gtsam.Values()
        values.insert(3, 2 * np.ones(3))
        values.insert(4, 3 * np.ones(3))
        self.assertEqual(list(factor.keys()), [3, 4])
        self.assertAlmostEqual(factor.error(values), 24.0)
        A, _ = factor.linearize(values).jacobian()
        np.testing.assert_allclose(A, np.hstack([np.eye(3), np.eye(3)]))

    def test_camera_inputs(self):
        noise = gtsam.noiseModel.Unit.Create(2)
        obs = gtsam.GeneralSFMFactor2Cal3_S2(np.array([420., 240.]), noise, 1, 2, 3)
        K = gtsam.Cal3_S2(500., 500., 0., 320., 240.)
        camera = e.compose(e.Pose3(1), e.Pose3(4))
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3())
        values.insert(2, np.array([1., 0., 5.]))
        values.insert(4, gtsam.Pose3())
        fixed = e.bind(obs, {1: camera, 3: e.Cal3_S2.constant(K)})
        self.assertAlmostEqual(fixed.error(values), 0.)
        self.assertEqual(fixed.linearize(values).jacobian()[0].shape, (2, 15))
        joint = e.bind(obs, {1: camera})
        values.insert(3, K)
        self.assertAlmostEqual(joint.error(values), 0.)
        self.assertEqual(joint.linearize(values).jacobian()[0].shape, (2, 20))
        projection = gtsam.GenericProjectionFactorCal3_S2
        for intrinsics in (K, 3):
            for mount in (gtsam.Pose3(), 4):
                factor = projection(np.array([420., 240.]), noise, 1, 2,
                                    intrinsics, mount)
                self.assertAlmostEqual(factor.error(values), 0.)
                dim = 9 + 5 * isinstance(intrinsics, int) + 6 * isinstance(mount, int)
                self.assertEqual(factor.linearize(values).jacobian()[0].shape, (2, dim))

    def test_nhc_pitch_yaw(self):
        noise = gtsam.noiseModel.Unit.Create(2)
        omega = np.array([.1, .2, .3])
        arm = np.array([.5, .2, .1])
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3())
        values.insert(2, np.array([3., 4., 1.]))
        values.insert(3, arm)
        values.insert(4, np.array([.1, -.2]))
        expected = gtsam.NhcFactorCalib(1, 2, 4, omega, arm, noise)
        for offset, dim in [(arm, 11), (3, 14)]:
            factor = gtsam.NhcFactor(1, 2, omega, offset, 4, noise)
            self.assertAlmostEqual(factor.error(values), expected.error(values))
            self.assertEqual(factor.linearize(values).jacobian()[0].shape, (2, dim))

        # Optimizer updates change only the value. Rekeying a warmed factor
        # changes its input while keeping the original graph independent.
        values.insert(5, np.zeros(2))
        other = factor.rekey([1, 2, 3, 5])
        current = factor.error(values)
        self.assertNotAlmostEqual(other.error(values), current)
        values.update(5, values.atVector(4))
        self.assertAlmostEqual(other.error(values), current)
        self.assertEqual(list(factor.keys()), [1, 2, 3, 4])

    def test_mount_keys(self):
        noise = gtsam.noiseModel.Unit.Create(3)
        pixel = gtsam.StereoPoint2(420., 400., 240.)
        K = gtsam.Cal3_S2Stereo(500., 500., 0., 320., 240., .2)
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3())
        values.insert(2, np.array([1., 0., 5.]))
        values.insert(3, K)
        values.insert(4, gtsam.Pose3())
        stereo = gtsam.GenericStereoFactor3D(pixel, noise, 1, 2, 3, 4)
        self.assertAlmostEqual(stereo.error(values), 0.)
        self.assertEqual(stereo.linearize(values).jacobian()[0].shape, (3, 21))
        arm = gtsam.gnss.LeverArm(2)
        code = gtsam.DoubleDifferencePseudorangeFactorArm(1, arm)
        self.assertEqual(list(code.keys()), [1, 2])

    def test_rotation_only(self):
        noise = gtsam.noiseModel.Unit.Create(6)
        original = gtsam.PriorFactorPose3(1, gtsam.Pose3(), noise)
        mount = e.pose(e.Rot3(2), e.Vector3.constant(np.zeros(3)))
        factor = e.bind(original, {1: e.compose(e.Pose3(1), mount)})
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3())
        values.insert(2, gtsam.Rot3.Rz(0.1))
        self.assertAlmostEqual(factor.error(values), 0.005)
        self.assertEqual(factor.linearize(values).jacobian()[0].shape, (6, 9))


if __name__ == "__main__":
    unittest.main()

"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for the MEKF biased-INS filter wrapper.
Author: Arihant Lunawat
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase
from gtsam_unstable import mekf

# Error-state block order: attitude, velocity, position, gyro bias,
# accelerometer bias.
ATTITUDE = slice(0, 3)
VELOCITY = slice(3, 6)
POSITION = slice(6, 9)
Z_INDEX = 8
GRAVITY = np.array([0.0, 0.0, -9.81])


def physical_covariance():
    """15x15 initial covariance over [R, v, p, b_w, b_a]."""
    return np.diag([0.05**2] * 3 + [0.1**2] * 3 + [0.2**2] * 3 +
                   [1e-3**2] * 3 + [1e-2**2] * 3)


def imu_noise():
    """Small per-axis IMU noise densities."""
    noise = mekf.ImuNoise()
    noise.gyro = np.full(3, 1e-4)
    noise.accel = np.full(3, 1e-3)
    noise.gyro_rw = np.full(3, 1e-6)
    noise.accel_rw = np.full(3, 1e-5)
    return noise


def process_psd(noise):
    """The tangent-chart PSD the ImuNoise overload builds at identity R."""
    return np.diag(np.concatenate([noise.gyro, noise.accel, np.zeros(3),
                                   noise.gyro_rw, noise.accel_rw]))


class TestMEKF(GtsamTestCase):
    """Construct, propagate and update the filter through the wrapper."""

    def setUp(self):
        self.X0 = mekf.MEKFState.identity()
        self.P0 = mekf.MEKF.initialCovariance(self.X0, physical_covariance())
        self.filter = mekf.MEKF(self.X0, self.P0)

    def test_state(self):
        """MEKFState exposes its blocks as read-write fields."""
        R = gtsam.Rot3.Yaw(0.3)
        state = mekf.MEKFState(R, np.array([1.0, 0.0, 0.0]),
                               np.array([0.0, 2.0, 0.0]), np.full(3, 1e-3),
                               np.full(3, 1e-2))
        self.gtsamAssertEquals(state.R, R)
        np.testing.assert_allclose(state.p, [0.0, 2.0, 0.0])
        state.v = np.array([0.0, 0.0, 3.0])
        np.testing.assert_allclose(state.v, [0.0, 0.0, 3.0])

        identity = mekf.MEKFState()
        self.gtsamAssertEquals(identity.R, gtsam.Rot3())
        np.testing.assert_allclose(identity.b_accel, np.zeros(3))

    def test_initial_covariance(self):
        """Only the attitude block is rotated into the body-frame chart."""
        np.testing.assert_allclose(self.P0, physical_covariance())

        R0 = gtsam.Rot3.Yaw(0.5)
        X0 = mekf.MEKFState(R0, np.zeros(3), np.zeros(3), np.zeros(3),
                            np.zeros(3))
        Sigma = physical_covariance()
        Sigma[ATTITUDE, ATTITUDE] = np.diag([1e-2, 4e-2, 9e-2])
        P0 = mekf.MEKF.initialCovariance(X0, Sigma)

        Rt = R0.matrix().T
        np.testing.assert_allclose(P0[ATTITUDE, ATTITUDE],
                                   Rt @ Sigma[ATTITUDE, ATTITUDE] @ Rt.T,
                                   atol=1e-12)
        np.testing.assert_allclose(P0[3:, 3:], Sigma[3:, 3:])

    def test_construction(self):
        """A new filter starts at X0 with P0."""
        self.assertIsInstance(self.filter.attitude(), gtsam.Rot3)
        self.gtsamAssertEquals(self.filter.attitude(), gtsam.Rot3())
        for accessor in (self.filter.velocity, self.filter.position,
                         self.filter.biasGyro, self.filter.biasAccel):
            np.testing.assert_allclose(accessor(), np.zeros(3))
        np.testing.assert_allclose(self.filter.covariance(), self.P0)
        self.assertEqual(self.filter.dimension(), 15)

    def test_propagate_at_rest(self):
        """A body at rest stays put while its covariance grows."""
        for _ in range(100):
            self.filter.propagate(np.zeros(3), -GRAVITY, GRAVITY, imu_noise(),
                                  0.01)

        np.testing.assert_allclose(self.filter.position(), np.zeros(3),
                                   atol=1e-9)
        np.testing.assert_allclose(self.filter.velocity(), np.zeros(3),
                                   atol=1e-9)
        P = self.filter.covariance()
        self.assertGreater(P[Z_INDEX, Z_INDEX], self.P0[Z_INDEX, Z_INDEX])
        np.testing.assert_allclose(P, P.T, atol=1e-12)

    def test_propagate_overloads(self):
        """At identity attitude, the ImuNoise and Qc overloads agree."""
        omega = np.array([0.01, -0.02, 0.03])
        accel = np.array([0.1, 0.0, 9.81])
        with_psd = mekf.MEKF(self.X0, self.P0)

        self.filter.propagate(omega, accel, GRAVITY, imu_noise(), 0.01)
        with_psd.propagate(omega, accel, GRAVITY, process_psd(imu_noise()),
                           0.01)

        np.testing.assert_allclose(with_psd.covariance(),
                                   self.filter.covariance(), atol=1e-15)
        np.testing.assert_allclose(with_psd.velocity(), self.filter.velocity())

    def test_predict_from_dynamics(self):
        """propagateMean, transitionJacobian and predict rebuild propagate."""
        u = mekf.ImuInput()
        u.omega = np.array([0.01, -0.02, 0.03])
        u.accel = np.array([0.1, 0.0, 9.81])
        u.g_vec = GRAVITY
        dt = 0.01
        Qc = process_psd(imu_noise())

        X_next = mekf.propagateMean(self.X0, u, dt)
        F = mekf.transitionJacobian(self.X0, u, dt)
        self.assertEqual(F.shape, (15, 15))
        manual = mekf.MEKF(self.X0, self.P0)
        manual.predict(X_next, F, Qc * dt)
        self.filter.propagate(u.omega, u.accel, u.g_vec, Qc, dt)

        np.testing.assert_allclose(manual.velocity(), self.filter.velocity())
        np.testing.assert_allclose(manual.covariance(),
                                   self.filter.covariance())

    def test_update_position(self):
        """A position fix pulls the estimate toward it and shrinks variance."""
        measured = np.array([0.1, -0.05, 0.2])
        # covariance() is a live view, so keep a copy of the prior.
        before = np.diag(self.filter.covariance())[POSITION].copy()
        self.filter.updatePosition(measured, 1e-4 * np.eye(3))

        np.testing.assert_allclose(self.filter.position(), measured, atol=0.01)
        after = np.diag(self.filter.covariance())[POSITION]
        self.assertTrue(np.all(after < before))

    def test_update_with_vector(self):
        """updateWithVector with the position output matches updatePosition."""
        measured = np.array([0.1, -0.05, 0.2])
        R_pos = 1e-4 * np.eye(3)
        generic = mekf.MEKF(self.X0, self.P0)
        H = mekf.PositionOutput.jacobian()
        self.assertEqual(H.shape, (3, 15))

        generic.updateWithVector(mekf.PositionOutput.predict(generic.state()),
                                 H, measured, R_pos)
        self.filter.updatePosition(measured, R_pos)

        np.testing.assert_allclose(generic.position(), self.filter.position())
        np.testing.assert_allclose(generic.covariance(),
                                   self.filter.covariance())

    def test_update_dvl(self):
        """A DVL measurement shrinks the velocity variance."""
        before = np.diag(self.filter.covariance())[VELOCITY].copy()
        self.filter.updateDvl(np.array([0.05, 0.0, 0.0]), 1e-4 * np.eye(3))

        self.assertGreater(self.filter.velocity()[0], 0.0)
        after = np.diag(self.filter.covariance())[VELOCITY]
        self.assertTrue(np.all(after < before))
        np.testing.assert_allclose(
            mekf.BodyVelocityOutput.predict(self.filter.state()),
            self.filter.velocity(), atol=1e-12)
        self.assertEqual(
            mekf.BodyVelocityOutput.jacobian(self.filter.state()).shape,
            (3, 15))

    def test_depth_updates(self):
        """Both depth models move z toward the measured depth."""
        R_depth = np.array([[1e-4]])
        explicit = mekf.MEKF(self.X0, self.P0)
        direct = mekf.MEKF(self.X0, self.P0)

        # horizontal_variance defaults to the header's 1e6.
        self.filter.updateDepth(0.3, R_depth)
        explicit.updateDepth(0.3, R_depth, 1e6)
        direct.updateDepthDirect(0.3, R_depth)

        np.testing.assert_allclose(self.filter.covariance(),
                                   explicit.covariance())
        for filt in (self.filter, direct):
            self.assertAlmostEqual(filt.position()[2], 0.3, delta=0.01)
            self.assertLess(filt.covariance()[Z_INDEX, Z_INDEX],
                            self.P0[Z_INDEX, Z_INDEX])
        self.assertAlmostEqual(mekf.DepthOutput.predict(direct.state()),
                               direct.position()[2])
        # pybind11 returns the fixed 1x15 row Jacobian as a 1-D array.
        expected_H = np.zeros(15)
        expected_H[Z_INDEX] = 1.0
        np.testing.assert_array_equal(mekf.DepthOutput.jacobian(), expected_H)

    def test_depth_update_with_vector(self):
        """updateWithVector with the depth row matches updateDepthDirect."""
        R_depth = np.array([[1e-4]])
        # Correlate the error state so the update moves more than z.
        root = np.eye(15) + 0.1 * np.tri(15)
        P0 = 0.01 * root @ root.T
        generic = mekf.MEKF(self.X0, P0)
        direct = mekf.MEKF(self.X0, P0)

        # The Jacobian arrives as a 1-D array; the update needs a 1x15 row.
        H = mekf.DepthOutput.jacobian().reshape(1, -1)
        prediction = np.array([mekf.DepthOutput.predict(generic.state())])
        generic.updateWithVector(prediction, H, np.array([0.3]), R_depth)
        direct.updateDepthDirect(0.3, R_depth)

        np.testing.assert_allclose(generic.errorStateVector(direct.state()),
                                   np.zeros(15), atol=1e-12)
        np.testing.assert_allclose(generic.covariance(), direct.covariance(),
                                   atol=1e-12)

    def test_error_state_vector(self):
        """The error is body-multiplicative on attitude, additive elsewhere."""
        error = np.linspace(-0.05, 0.05, 15)
        X_true = mekf.MEKFState(gtsam.Rot3.Expmap(error[ATTITUDE]),
                                error[VELOCITY], error[POSITION], error[9:12],
                                error[12:])

        np.testing.assert_allclose(self.filter.errorStateVector(X_true), error,
                                   atol=1e-12)
        np.testing.assert_allclose(self.filter.errorStateVector(self.X0),
                                   np.zeros(15))

    def test_reset_jacobian(self):
        """The reset Jacobian is the SO(3) right Jacobian on attitude only."""
        np.testing.assert_allclose(mekf.MEKF.resetJacobian(np.zeros(15)),
                                   np.eye(15))
        eta = np.linspace(-0.1, 0.1, 15)
        B = mekf.MEKF.resetJacobian(eta)
        np.testing.assert_allclose(B[ATTITUDE, ATTITUDE],
                                   gtsam.Rot3.ExpmapDerivative(eta[ATTITUDE]))
        np.testing.assert_allclose(B[3:, 3:], np.eye(12))

    def test_state_is_snapshot(self):
        """state() returns a copy, independent of the filter."""
        state = self.filter.state()
        state.R = gtsam.Rot3.Yaw(0.3)
        for field in ("v", "p", "b_gyro", "b_accel"):
            setattr(state, field, np.array([10.0, 0.0, 0.0]))

        # Modifying the returned state leaves the filter unchanged.
        np.testing.assert_allclose(self.filter.errorStateVector(self.X0),
                                   np.zeros(15))
        np.testing.assert_allclose(self.filter.covariance(), self.P0)

        # Updating the filter leaves an earlier snapshot unchanged.
        before = self.filter.state()
        self.filter.updatePosition(np.array([1.0, 0.0, 0.0]), np.eye(3))
        self.assertGreater(self.filter.state().p[0], 0.0)
        np.testing.assert_allclose(before.p, np.zeros(3))

    def test_repeated_retrieval(self):
        """covariance() is a read-only view that tracks the filter."""
        covariance = self.filter.covariance()
        snapshot = covariance.copy()
        self.assertFalse(covariance.flags.writeable)
        self.filter.updatePosition(np.array([1.0, 0.0, 0.0]), np.eye(3))

        # The earlier view follows the update; the copy does not.
        np.testing.assert_allclose(covariance, self.filter.covariance())
        self.assertFalse(np.allclose(covariance, snapshot))
        np.testing.assert_allclose(snapshot, self.P0)

        # Value-returning accessors are independent copies.
        position = self.filter.position()
        self.filter.updatePosition(np.array([2.0, 0.0, 0.0]), np.eye(3))
        self.assertFalse(np.allclose(position, self.filter.position()))

        # The view outlives the Python handle to the filter.
        del self.filter
        self.assertEqual(covariance.shape, (15, 15))


if __name__ == "__main__":
    unittest.main()

"""Runtime coverage of EKF correction recentering through the Python bridge."""

import unittest

import numpy as np

import gtsam


class TestManifoldEKF(unittest.TestCase):
    def test_rotation_update_recenters_covariance(self):
        initial_state = gtsam.Rot3.RzRyRx(0.3, -0.2, 0.1)
        prior_covariance = np.diag([4e-4, 1e-4, 1.8e-3])
        correction = np.array([0.0, 0.0, 0.2])
        updated_state = initial_state.retract(correction)
        step = 1e-5
        perturbations = np.eye(3) * step
        transport = np.column_stack([
            (
                updated_state.localCoordinates(initial_state.retract(correction + d))
                - updated_state.localCoordinates(initial_state.retract(correction - d))
            ) / (2.0 * step)
            for d in perturbations
        ])
        expected_covariance = (
            transport @ np.diag([4e-4, 1e-4, 9e-4]) @ transport.T
        )

        for filter_type in (gtsam.ManifoldEKFRot3, gtsam.LieGroupEKFRot3):
            with self.subTest(filter_type=filter_type):
                ekf = filter_type(initial_state, prior_covariance)
                ekf.updateWithVector(
                    np.zeros(1), np.array([[0.0, 0.0, 1.0]]),
                    np.array([0.4]), np.array([[1.8e-3]])
                )
                self.assertTrue(updated_state.equals(ekf.state(), 1e-12))
                np.testing.assert_allclose(
                    ekf.covariance(), expected_covariance, rtol=0.0, atol=1e-10
                )

    def test_unit_direction_update_uses_numerical_transport(self):
        initial_state = gtsam.Unit3(0.0, 1.0, 0.0)
        prior_covariance = np.diag([0.01, 0.04])
        correction = np.array([0.2, -0.3])
        updated_state = initial_state.retract(correction)
        step = 1e-5
        transport = np.column_stack([
            (
                updated_state.localCoordinates(initial_state.retract(correction + d))
                - updated_state.localCoordinates(initial_state.retract(correction - d))
            ) / (2.0 * step)
            for d in np.eye(2) * step
        ])
        ekf = gtsam.ManifoldEKFUnit3(initial_state, prior_covariance)
        ekf.updateWithVector(
            np.zeros(2), np.eye(2), 2.0 * correction, prior_covariance
        )
        self.assertTrue(updated_state.equals(ekf.state(), 1e-12))
        np.testing.assert_allclose(
            ekf.covariance(), transport @ (prior_covariance / 2.0) @ transport.T,
            rtol=0.0, atol=1e-10
        )

    def test_update_rejects_removed_transport_flag(self):
        ekf = gtsam.ManifoldEKFRot3(gtsam.Rot3(), np.eye(3))
        with self.assertRaises(TypeError):
            ekf.updateWithVector(np.zeros(3), np.eye(3), np.zeros(3), np.eye(3), False)


if __name__ == "__main__":
    unittest.main()

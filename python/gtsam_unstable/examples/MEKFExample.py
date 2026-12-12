"""
Minimal end-to-end example of the MEKF biased-INS baseline
(gtsam_unstable.mekf.MEKF): build an initial state and covariance, construct
the filter, propagate a few IMU steps, apply position, DVL and depth updates,
and compare the estimate with the true state through the filter's error
vector and covariance.
"""
import numpy as np

import gtsam
from gtsam_unstable import mekf


def main():
    # 1. Initial estimate X0 = [R, v, p, b_w, b_a], here at the origin.
    X0 = mekf.MEKFState.identity()

    # 2. Initial covariance over physical navigation errors, ordered
    # [R, v, p, b_w, b_a] with the attitude error on world axes.
    # MEKF.initialCovariance() expresses it in the filter's chart, whose
    # attitude error is body-frame (R_true = R_hat * Exp(delta)).
    Sigma_physical = np.diag([
        (0.05)**2, (0.05)**2, (0.05)**2,  # attitude, rad
        0.1**2, 0.1**2, 0.1**2,           # velocity, m/s
        0.2**2, 0.2**2, 0.2**2,           # position, m
        (1e-3)**2, (1e-3)**2, (1e-3)**2,  # gyro bias, rad/s
        (1e-2)**2, (1e-2)**2, (1e-2)**2,  # accel bias, m/s^2
    ])
    P0 = mekf.MEKF.initialCovariance(X0, Sigma_physical)
    filt = mekf.MEKF(X0, P0)

    # 3. Propagate a few IMU steps. A body at rest under gravity measures
    # zero angular rate and specific force -g_vec.
    g_vec = np.array([0.0, 0.0, -9.81])
    w_meas = np.array([0.0, 0.0, 0.0])
    a_meas = -g_vec
    noise = mekf.ImuNoise()
    noise.gyro = np.full(3, 1e-4)
    noise.accel = np.full(3, 1e-3)
    noise.gyro_rw = np.full(3, 1e-6)
    noise.accel_rw = np.full(3, 1e-5)
    dt = 0.01

    for _ in range(100):
        filt.propagate(w_meas, a_meas, g_vec, noise, dt)

    print("After 1s of propagation:")
    print("  attitude:", filt.attitude())
    print("  position:", filt.position())
    print("  velocity:", filt.velocity())

    # 4. Position, DVL and depth updates.
    filt.updatePosition(np.array([0.1, -0.05, 0.0]), 0.01 * np.eye(3))
    filt.updateDvl(np.array([0.0, 0.0, 0.0]), 0.001 * np.eye(3))
    filt.updateDepth(0.0, np.array([[1e-4]]))

    print("\nAfter position, DVL and depth updates:")
    print("  attitude:", filt.attitude())
    print("  position:", filt.position())
    print("  velocity:", filt.velocity())
    print("  gyro bias:", filt.biasGyro())
    print("  accel bias:", filt.biasAccel())

    # 5. Normalized estimation error squared (NEES) against the true state,
    # here a body at rest at the origin. errorStateVector() and covariance()
    # share the filter's chart. covariance() is a read-only view into the
    # filter, so copy it to keep a snapshot.
    X_true = mekf.MEKFState(gtsam.Rot3(), np.zeros(3), np.zeros(3),
                            np.zeros(3), np.zeros(3))
    error = filt.errorStateVector(X_true)
    P = filt.covariance().copy()
    print("  NEES:", error @ np.linalg.solve(P, error))


if __name__ == "__main__":
    main()

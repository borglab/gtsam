This directory contains a number of examples that illustrate the use of unstable components in GTSAM:

FixedLagSmootherExample: a 2D Pose SLAM example fusing measurements from multiple odometry-type sensors
ConcurrentFilteringAndSmoothingExample: a 2D Pose SLAM example demonstrating the Concurrent Filtering and Smoothing architecture
TGEqFScenarioExample, TFGInEKFScenarioExample, MEKFScenarioExample: biased inertial navigation with optional position, DVL and depth aiding on a simulated trajectory chosen with --scenario (Vertical, TypicalNavigation or WaypointSpline), using the TG-EqF, TFG-InEKF and MEKF filters respectively. They share the simulation and CSV logging in scenario_harness/.

### DvlCalibrationExample

The example uses the reusable `gtsam::DvlCalibrationFactor` from
`<gtsam_unstable/navigation/DvlCalibrationFactor.h>`. Link against `gtsam_unstable`
to use it without the scenario harness.

Can a trajectory identify the pose of a bottom-track Doppler velocity log
(DVL) relative to the IMU? Build with `GTSAM_BUILD_UNSTABLE=ON` and run:

```sh
cmake --build build --target DvlCalibrationExample
./build/gtsam_unstable/examples/DvlCalibrationExample
```

The example fits a single `body_T_dvl = (R, r)` to 150 synchronized samples at
5 Hz. The IMU frame is the body frame. Given independent reference velocity
`v` at its origin and angular rate `w`, both expressed in body axes, the
predicted DVL velocity is `R.transpose() * (v + w.cross(r))`. Only the DVL
is noisy (0.01 m/s per axis). Raw IMU samples alone do not provide `v`.

The example projects the whitened lever-arm Jacobian off the rotation
Jacobian's column space before computing singular values. This removes
changes that a small rotation adjustment can explain. No prior or solver
damping enters this diagnostic. The reported ranks describe the local fit.

- With no rotation, even a curved translation cannot identify the lever arm.
- With yaw alone, the vertical lever arm remains unobservable.
- Compare the last two runs. Scaling the attitude waypoints down to 5%
  preserves full rank but increases the worst linearized standard deviation
  (reciprocal smallest strength, in metres). A weak axis has arbitrary sign.

These uncertainties assume exact reference motion, synchronization and known
scale. They do not cover gyro bias, time offset or water-relative velocity.

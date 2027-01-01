# Navigation Factors

This directory contains factors related to navigation, including various IMU factors.

## IMU Factor:

![IMU Factor Diagram](https://www.mathworks.com/help/examples/shared_positioning/win64/FactorGraphPedestrianIMUGPSLocalizationExample_02.png)

The `ImuFactor` is a 5-ways factor involving previous state (pose and velocity of
the vehicle at previous time step), current state (pose and velocity at
current time step), and the bias estimate.
Following the preintegration
scheme proposed in [2], the `ImuFactor` includes many IMU measurements, which
are "summarized" using the PreintegratedIMUMeasurements class.
For details on the additional position-integration uncertainty represented by
`PreintegrationParams::integrationCovariance`, see
[IMU integration covariance](doc/IMUIntegrationCovariance.md).
The figure above, courtesy of [Mathworks' navigation toolbox](https://www.mathworks.com/help/nav/index.html), which are also using our work, shows the factor graph fragment for two time slices.

Note that this factor does not model "temporal consistency" of the biases
(which are usually slowly varying quantities), which is up to the caller.
See also `CombinedImuFactor` for a class that does this for you.

If you are using the factor, please cite:
> Christian Forster, Luca Carlone, Frank Dellaert, and Davide Scaramuzza, "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry", IEEE Transactions on Robotics, 2017.

### Simpson preintegration for coning and sculling

[SimpsonPreintegration](SimpsonPreintegration.h) integrates a batch of uniformly
spaced IMU samples in C++. Use it when the rotation axis or specific force
changes during a sampling interval. The coning correction accounts for the order
of rotations about different axes. The sculling correction accounts for how
rotation changes the direction of specific force during velocity integration.

Supply two 3 × N matrices with one sensor-frame sample per column, in time order.
Use instantaneous specific force in m/s² and angular rate in rad/s. Device-integrated
delta velocities and delta angles already span intervals and are unsuitable as
point samples. Include both endpoints and at least three samples. The elapsed
time is `(N - 1) * samplePeriod` seconds.

The following example integrates three samples over one second. With zero
angular rate and X acceleration increasing linearly from 0 to 2 m/s², the
preintegrated X velocity and position increments are 1 m/s and 1/3 m.

```cpp
#include <gtsam/navigation/SimpsonPreintegration.h>

int main() {
  const auto params = gtsam::PreintegrationParams::MakeSharedD();
  const gtsam::Matrix3 forces{{0.0, 1.0, 2.0},
                              {0.0, 0.0, 0.0},
                              {0.0, 0.0, 0.0}};
  const gtsam::Matrix3 rates = gtsam::Matrix3::Zero();
  const double samplePeriod = 0.5;
  const gtsam::SimpsonPreintegration pim(params, forces, rates, samplePeriod);
  const gtsam::Key stateI = 1, stateJ = 2, biasKey = 3;
  const gtsam::GalileanImuFactor2 factor(stateI, stateJ, biasKey, pim);
}
```

Choose one factor for each batch to avoid counting the same gyro data twice.

- `GalileanImuFactor2` connects two `NavState` keys and an IMU bias key.
- `GalileanImuFactor` uses separate pose and velocity keys at each endpoint
  and an IMU bias key.
- For rotation only, pass `pim.ahrs()` to `AHRSFactor` with two `Rot3` keys and
  a three-axis gyro bias key.

The constructor accepts an optional fifth argument, `imuBias::ConstantBias`,
for the bias linearization point. It defaults to zero. Only the batch
constructor applies Simpson's rule. Inherited `integrateMeasurement` calls
hold each input constant over its interval.

The [implementation](SimpsonPreintegration.cpp) interpolates each midpoint
with a cubic polynomial in the interior and a quadratic at the boundaries.
A leading Lie bracket corrects the rotation, velocity and position increments.
Covariance propagation combines all contributions from each sample within
the batch. Separate batches that share an endpoint have correlated noise
that independent factors do not capture.

See the [C++ tests](tests/testSimpsonPreintegration.cpp) for a rotating
sensor with sinusoidal specific force and checks of the bias Jacobian and
measurement covariance.

## REFERENCES:
1. G.S. Chirikjian, "Stochastic Models, Information Theory, and Lie Groups",
    Volume 2, 2008.
2. T. Lupton and S.Sukkarieh, "Visual-Inertial-Aided Navigation for
    High-Dynamic Motion in Built Environments Without Initial Conditions",
    TRO, 28(1):61-76, 2012.
3. L. Carlone, S. Williams, R. Roberts, "Preintegrated IMU factor:
    Computation of the Jacobian Matrices", Tech. Report, 2013.
    Available in this repo as "PreintegratedIMUJacobians.pdf".
4. C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza, "IMU Preintegration on
    Manifold for Efficient Visual-Inertial Maximum-a-Posteriori Estimation",
    Robotics: Science and Systems (RSS), 2015.

## The Attitude Factor

The `AttitudeFactor` in GTSAM is a factor that constrains the orientation
(attitude) of a robot or sensor platform based on directional measurements.
Both `Rot3` and `Pose3` versions are available.

Written up in detail in the
[AttitudeFactor notebook](doc/AttitudeFactor.ipynb).

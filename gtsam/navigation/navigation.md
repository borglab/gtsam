# Navigation

The `navigation` module in GTSAM provides specialized tools for inertial navigation, GPS integration, and sensor fusion. Here's an overview of key components organized by category:

## Contents

- [Classes](#classes)
  - [Core Navigation Types](#core-navigation-types)
  - [Invariant Kalman Filtering](#invariant-kalman-filtering)
  - [Attitude Estimation](#attitude-estimation)
  - [IMU Preintegration](#imu-preintegration-see-also-below)
  - [Position and altitude](#position-and-altitude)
  - [Body-Frame Velocity](#body-frame-velocity)
  - [Magnetic Field Integration](#magnetic-field-integration)
  - [Simulation Tools](#simulation-tools)
- [AHRSFactor and Preintegration](#ahrsfactor-and-preintegration)
- [IMU Factor and Preintegration](#imu-factor-and-preintegration)
  - [Important notes](#important-notes)

## Classes
### Core Navigation Types

- **[NavState](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/NavState.h)**: Represents the complete navigation state $\mathcal{SE}_2(3)$, i.e., attitude, position, and velocity. It also implements the group ${SE}_2(3)$. See the [NavState user guide](doc/NavState.ipynb).
- **[ImuBias](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/ImuBias.h)**: Models constant biases in IMU measurements (accelerometer and gyroscope).

### Invariant Kalman Filtering

- **[ManifoldEKF](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/ManifoldEKF.h)**: Implements an EKF for states that operate on a differentiable manifold.
- **[LieGroupEKF](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/LieGroupEKF.h)**: Implements an EKF for states that operate on a Lie group with state dependent dynamics.
- **[InvariantEKF](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/InvariantEKF.h)**: Implements an EKF for states that operate on a Lie group with group composition (state independent) dynamics. See the [InvariantEKF user guide](doc/InvariantEKF.ipynb).

- **[EquivariantFilter](doc/EquivariantFilter.ipynb)**: User guide to filtering with state actions, lifts, and covariance in reference error coordinates.

### Attitude Estimation

- **[PreintegrationParams](doc/PreintegrationParams.ipynb)**: Parameters for IMU preintegration.
- **[PreintegratedRotation](doc/PreintegratedRotation.ipynb)**: Handles gyroscope measurements to track rotation changes.
- **[AHRSFactor](doc/AHRSFactor.ipynb)**: Attitude and Heading Reference System factor for orientation estimation.
- **[AttitudeFactor](doc/AttitudeFactor.ipynb)**: Factors for attitude estimation from reference directions.
- **[HeadingFactor](doc/HeadingFactor.ipynb)**: Heading-only factor for compass or dual-antenna GNSS headings, with `HeadingFactorCalib` for estimating a heading offset.

Unary factors on a rotation, or on a state that contains one such as `Pose3` or `NavState`, differ in how many of its three degrees of freedom they constrain:

| Factor | Constrains | DOF | Typical measurement |
|---|---|---|---|
| [`HeadingFactor`](doc/HeadingFactor.ipynb) | the azimuth of a body direction | 1 | compass; dual-antenna GNSS heading |
| [`AttitudeFactor`](doc/AttitudeFactor.ipynb) | a body direction | 2 | gravity from an accelerometer; dual-antenna GNSS heading and tilt |
| [`PriorFactor<Rot3>`](../nonlinear/doc/PriorFactor.ipynb) | the full rotation | 3 | attitude from an AHRS |

`PriorFactor<Rot3>` applies to a `Rot3` variable; on a `Pose3`, `PoseRotationPrior` constrains the rotation alone.

The constraints nest for a single direction: the heading is the azimuth part of the direction that `AttitudeFactor` constrains, and no factor constrains the elevation part alone. Factors on different directions complement each other: gravity through `AttitudeFactor` fixes roll and pitch, and a compass heading through `HeadingFactor` adds yaw, so together they constrain the full rotation unless the heading direction points straight up or down.

### IMU Preintegration (See also below)

- **[PreintegrationBase](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/PreintegrationBase.h)**: Base class for IMU preintegration classes.
- **[ManifoldPreintegration](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/ManifoldPreintegration.h)**: Implements IMU preintegration using manifold-based methods as in the Forster et al paper.
- **[TangentPreintegration](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/TangentPreintegration.h)**: Implements IMU preintegration using tangent space methods, developed at Skydio.
- **LieGroupPreintegration**: Integrates IMU increments with the `NavState`
  $SE_2(3)$ group exponential described by [Brossard, Barrau, and
  Bonnabel](https://arxiv.org/abs/2007.14097).
- **[GalileanImuFactor](doc/GalileanImuFactor.ipynb)**: Develops Galilean
  IMU preintegration on a direct-product state, with left-invariant
  errors and right-applied updates consistent with GTSAM conventions.
- **[GalileanImuFactor NEES comparison](doc/GalileanImuFactorNEES.ipynb)**:
  Compares Manifold, Tangent, Lie-group, and Galilean preintegration accuracy
  and Logmap statistical consistency under identical high-dynamic IMU samples;
  see the [executed results](doc/Logmap_IMU_NEES.md).
- **[ImuFactor](doc/ImuFactor.ipynb)**: IMU factor.
- **[CombinedImuFactor](doc/CombinedImuFactor.ipynb)**: IMU factor with built-in bias evolution.

### Position and altitude

- The [GNSS module](../gnss/gnss.md) covers [GPS position fixes](../gnss/doc/GPSFactor.ipynb), raw satellite observations and ambiguity resolution.
- [TwoStateClockFactor and TwoStateClockFactorScalar](TwoStateClockFactor.h) model clock bias and drift between epochs.
- **[BarometricFactor](doc/BarometricFactor.ipynb)**: Incorporates barometric altitude measurements.

### Body-Frame Velocity

- **[BodyVelocityFactor](doc/BodyVelocityFactor.ipynb)**: Velocity over ground, measured by a body-fixed sensor such as a Doppler radar, a Doppler velocity log (DVL), or wheel odometry, with `BodyVelocityFactorCalib` for estimating the pose of the sensor and its scale.
- **[NhcFactor](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/NhcFactor.h)**: Non-holonomic constraint in a vehicle constraint frame, with optional lever arm and orientation calibration.

These factors connect a `Pose3` and a navigation-frame velocity, the variables of `ImuFactor`. They share the rigid-body kinematics function [`VelocityAtFrame`](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/VelocityAtFrame.h), which computes velocity at the origin of a rigidly attached frame in its axes. NHC constrains the lateral and vertical velocity in the vehicle constraint frame, typically at the midpoint of the rear axle, independently of how the body velocity and angular velocity were obtained.

They differ in what they measure and which inputs they estimate:

| Factor | Measurement | Also estimates |
|---|---|---|
| [`BodyVelocityFactor`](doc/BodyVelocityFactor.ipynb) | velocity; the noise model says which components | |
| [`BodyVelocityFactorCalib`](doc/BodyVelocityFactor.ipynb) | the same | sensor pose and scale |
| `NhcFactor` | zero lateral and vertical velocity | fixed or estimated vehicle frame, including reduced calibration modes |

Pass a body-frame `Vector3` or its key for the lever arm. For the mounting,
pass a fixed `Rot3` or a key for a `Vector2` correction in radians, ordered
as pitch and yaw. An optional reference rotation follows the correction key.
The effective rotation is `reference * Rz(yaw) * Ry(pitch)`.

```python
graph.add(gtsam.NhcFactor(x, v, omega, arm_key, pitch_yaw_key, reference, noise))
```

In C++, choose the degrees of freedom with `Pose3Calibration`. For example,
to estimate a shared pitch/yaw correction with a known lever arm, initialize
a single two-dimensional variable and reuse the calibration across poses.

```cpp
const Pose3 nominal(reference, leverArm);
const auto frame = Pose3Calibration::PitchYaw(mountKey, nominal);
initial.insert(mountKey, Vector2{0.0, 0.0});
graph.emplace_shared<NhcFactor>(x, v, omega, frame, noise);
```

`frame.resolve(values)` rebuilds the vehicle pose from the reference and
the current angles. Translation stays fixed in body coordinates. Zero roll
applies to the correction relative to the reference. The absolute Euler
roll may change for a tilted reference.

| Factory | State in Values | Dimension |
| --- | --- | --- |
| `Fixed(frame)` | none | 0 |
| `Yaw(key, frame)` | double in radians | 1 |
| `PitchYaw(key, frame)` | Vector2 in radians | 2 |
| `Translation(key, rotation)` | Vector3 in body coordinates [m] | 3 |
| `Rotation(key, translation)` | Rot3 | 3 |
| `TranslationPitchYaw(armKey, anglesKey, rotation)` | Vector3 and Vector2 | 5 |
| `Full(key)` | Pose3 | 6 |

For full calibration, use `Pose3Calibration::Full(key)` explicitly. Passing
a raw key continues to select a Vector3 lever arm. NHC alone cannot identify
roll about the forward axis. Supply independent observations or priors for
unobservable components when using a free rotation.

To reuse the calibration in a C++ factor, append `frame.keys()` in order.
Evaluate the observation at the resolved pose. When the optimizer requests
Jacobians, pass its derivative with respect to that pose to `applyJacobian`.
For example, with pose and velocity in slots 0 and 1, the calibration
blocks start at slot 2.

```cpp
const Pose3 sensor = frame.resolve(values);
Matrix36 D_sensor;
const Vector3 predicted = VelocityAtFrame(
    pose, velocity, omega, sensor, {}, {}, D_sensor);
frame.applyJacobian(sensor, D_sensor, H, 2);
```

Here `H` has one matrix per factor key. The projection only writes the
calibration slots. It uses the right-local derivative at the same pose,
so no intermediate vector of 6-row Jacobians is needed. To inspect those
Jacobians directly, use `frame.resolve(values, &blocks)`.

The NHC archive format changed. Factors saved by earlier
`develop` builds may need to be rebuilt from the original measurements and
calibration parameters.

Reuse the same `arm_key` across epochs to estimate one fixed lever arm.
For aligned body and vehicle frames, yaw alone constrains only the longitudinal
offset. Roll motion also constrains the lateral and vertical offsets.

### Magnetic Field Integration

- **[MagFactor](doc/MagFactor.ipynb)**: Factor for incorporating magnetic field measurements.
- **[MagPoseFactor](doc/MagPoseFactor.ipynb)**: Factor for incorporating magnetic field measurements with pose constraints.

### Simulation Tools

- **[Scenario](doc/Scenario.ipynb)**: Base class for defining motion scenarios.
- **[ConstantTwistScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constant twist (angular and linear velocity) motion.
- **[AcceleratingScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constantly accelerating motion.
- **[ChebyshevScenario](doc/ChebyshevScenario.ipynb)** fits a continuous trajectory to timestamped navigation states. In the [figure-eight example](../../doc/images/chebyshev-scenario.png), a rover passes the same point twice with opposite yaw rates.
- **[ScenarioRunner](doc/ScenarioRunner.ipynb)**: Executes scenarios and generates IMU measurements.
- **[GnssScenarioRunner](../gnss/doc/GnssScenarioRunner.ipynb)**: Simulates multifrequency code, carrier phase, and Doppler from moving [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) satellites and one or more antenna trajectories.

## AHRSFactor and Preintegration

This section describes the classes primarily involved in Attitude and Heading Reference Systems (AHRS), which rely on gyroscope measurements for orientation preintegration.

```mermaid
classDiagram
    direction LR

    class PreintegratedRotationParams {
        +Matrix3 gyroscopeCovariance
        +Vector3 omegaCoriolis
        +Pose3 body_P_sensor
    }

    class PreintegratedRotation {
        +double deltaTij_
        +Rot3 deltaRij_
        +Matrix3 delRdelBiasOmega_
        +integrateGyroMeasurement()
        +biascorrectedDeltaRij()
    }
    PreintegratedRotation ..> PreintegratedRotationParams : uses

    class PreintegratedAhrsMeasurements {
       +Matrix3 preintMeasCov_
    }
    PreintegratedAhrsMeasurements --|> PreintegratedRotation : inherits

    class AHRSFactor {
        +evaluateError(...) Vector3
    }
    AHRSFactor ..> PreintegratedAhrsMeasurements : uses
```

The key components are:

1.  **Parameters (`PreintegratedRotationParams`)**:
    *   Stores parameters specific to gyroscope integration, including gyro noise covariance, optional Coriolis terms, and the sensor's pose relative to the body frame.

2.  **Rotation Preintegration ([PreintegratedRotation](doc/PreintegratedRotation.ipynb))**:
    *   Handles the core logic for integrating gyroscope measurements over time to estimate the change in orientation (`deltaRij`).
    *   Calculates the Jacobian of this integrated rotation with respect to gyroscope bias (`delRdelBiasOmega`).

3.  **AHRS Preintegrated Measurements (`PreintegratedAhrsMeasurements`)**:
    *   Inherits from `PreintegratedRotation` and adds the calculation and storage of the covariance matrix (`preintMeasCov_`) associated with the preintegrated rotation.
    *   This class specifically accumulates the information needed by the `AHRSFactor`.

4.  **AHRS Factor ([AHRSFactor](doc/AHRSFactor.ipynb))**:
    *   A factor that constrains two `Rot3` orientation variables and a `Vector3` bias variable using the information accumulated in a `PreintegratedAhrsMeasurements` object.
    *   It effectively measures the consistency between the orientation change predicted by the integrated gyro measurements and the orientation change implied by the factor's connected state variables.

## IMU Factor and Preintegration

This section describes the classes involved in preintegrating full IMU measurements (accelerometer and gyroscope) for use in factors like `ImuFactor` and `CombinedImuFactor`.

```mermaid
classDiagram
    direction TD

    class PreintegrationBase {
        <<Abstract>>
        +imuBias::ConstantBias biasHat_
        +double deltaTij_
        +resetIntegration()*
        +integrateMeasurement()*
        +biasCorrectedDelta()*
        +predict()
    }

    class ManifoldPreintegration {
        +NavState deltaXij_
        +update()
    }
    ManifoldPreintegration --|> PreintegrationBase : implements

    class TangentPreintegration {
        +Vector9 preintegrated_
        +update()
    }
    TangentPreintegration --|> PreintegrationBase : implements

    class LieGroupPreintegration {
        +NavState deltaXij_
        +update()
    }
    LieGroupPreintegration --|> ManifoldPreintegration : specializes

    class GalileanPreintegration {
        +Gal3 deltaXij_
        +update()
    }
    GalileanPreintegration --|> PreintegrationBase : implements

    class PreintegratedImuMeasurements {
        +Matrix9 preintMeasCov_
    }
    PreintegratedImuMeasurements --|> ManifoldPreintegration : inherits
    PreintegratedImuMeasurements --|> TangentPreintegration : inherits
    PreintegratedImuMeasurements --|> LieGroupPreintegration : inherits
    PreintegratedImuMeasurements --|> GalileanPreintegration : inherits

    class PreintegratedCombinedMeasurements {
       +Matrix preintMeasCov_ (15x15)
    }
    PreintegratedCombinedMeasurements --|> ManifoldPreintegration : inherits
    PreintegratedCombinedMeasurements --|> TangentPreintegration : inherits
    PreintegratedCombinedMeasurements --|> LieGroupPreintegration : inherits
    PreintegratedCombinedMeasurements --|> GalileanPreintegration : inherits

    class ImuFactor {
        Pose3, Vector3, Pose3, Vector3, ConstantBias
        +evaluateError(...) Vector9
    }
    ImuFactor ..> PreintegratedImuMeasurements : uses
    class ImuFactor2 {
        NavState, NavState, ConstantBias
        +evaluateError(...) Vector9
    }
    ImuFactor2 ..> PreintegratedImuMeasurements : uses


    class CombinedImuFactor {
        Pose3, Vector3, Pose3, Vector3, ConstantBias, ConstantBias
         +evaluateError(...) Vector (15)
    }
    CombinedImuFactor ..> PreintegratedCombinedMeasurements : uses
```

```mermaid
classDiagram
    direction LR

    class PreintegratedRotationParams {
        +Matrix3 gyroscopeCovariance
        +Vector3 omegaCoriolis
        +Pose3 body_P_sensor
    }
    class PreintegrationParams {
     +Matrix3 accelerometerCovariance
     +Vector3 n_gravity
    }
    PreintegrationParams --|> PreintegratedRotationParams : inherits

    class PreintegrationCombinedParams {
     +Matrix3 biasAccCovariance
     +Matrix3 biasOmegaCovariance
    }
    PreintegrationCombinedParams --|> PreintegrationParams : inherits
```

The key components are:

1.  **Parameters (`...Params`)**:
    *   `PreintegratedRotationParams`: Base parameter class (gyro noise, Coriolis, sensor pose).
    *   `PreintegrationParams`: Adds accelerometer noise, gravity vector, integration noise.
    *   `PreintegrationCombinedParams`: Adds parameters for bias random walk covariance.

2.  **Preintegration Interface (`PreintegrationBase`)**:
    *   An abstract base class defining the common interface for different IMU preintegration methods. It manages the bias estimate used during integration (`biasHat_`) and the time interval (`deltaTij_`).
    *   Defines pure virtual methods for integration, bias correction, and state access.

3.  **Preintegration Implementations**:
    *   `ManifoldPreintegration`: Concrete implementation of `PreintegrationBase`. Integrates directly on the `NavState` manifold, storing the result as a `NavState`. Corresponds to Forster et al. RSS 2015.
    *   `TangentPreintegration`: Concrete implementation of `PreintegrationBase`. Integrates increments in the 9D tangent space of `NavState`, storing the result as a `Vector9`.
    *   `LieGroupPreintegration`: Specializes the manifold implementation by
        applying increments with the `NavState` $SE_2(3)$ exponential and by
        using the corresponding nonlinear group bias correction. It stores the
        result as a `NavState`.
    *   `GalileanPreintegration`: Integrates the IMU mean on `Gal3` and uses a
        left-invariant Galilean error. The deterministic clock coordinate is
        projected out when forming the public `(R,p,v)` covariance.

4.  **Preintegrated Measurements Containers**:
    *   `PreintegratedImuMeasurements`: Stores the result of standard IMU preintegration along with its 9x9 covariance (`preintMeasCov_`). The named Galilean specialization is `PreintegratedImuMeasurementsG`.
    *   `PreintegratedCombinedMeasurements`: Similar, but designed for the `CombinedImuFactor`. Stores the larger 15x15 covariance matrix (`preintMeasCov_`) that includes correlations with the bias terms. The named Galilean specialization is `PreintegratedCombinedMeasurementsG`.

5.  **IMU Factors (`...Factor`)**:
    * [ImuFactor](doc/ImuFactor.ipynb): A 5-way factor connecting previous pose/velocity, current pose/velocity, and a single (constant during the interval) bias estimate. Does *not* model bias evolution between factors.
    * [ImuFactor2](doc/ImuFactor.ipynb): A 3-way factor connecting previous `NavState`, current `NavState`, and a single bias estimate. Functionally similar to `ImuFactor` but uses the combined `NavState` type.
    * [CombinedImuFactor](doc/CombinedImuFactor.ipynb): A 6-way factor connecting previous pose/velocity, current pose/velocity, previous bias, and current bias. *Includes* a model for bias random walk evolution between the two bias states. `GalileanCombinedImuFactor` provides the same model with Galilean preintegration.

### Important notes
- The compiled `DefaultPreintegrationType` used by `ImuFactor`s and
  `Preintegrated*Measurements` is selected by two CMake options:
    - `GTSAM_LIEGROUP_PREINTEGRATION=ON` selects `LieGroupPreintegration` and
      takes precedence if both options are enabled.
    - Otherwise, `GTSAM_TANGENT_PREINTEGRATION=ON` (the default) selects
      `TangentPreintegration`.
    - With both options disabled, `ManifoldPreintegration` is used. Select this
      backend for the implementation from
      {cite:t}`https://doi.org/10.1109/TRO.2016.2597321`.
- If you wish to use any preintegration type other than the default, you can
  template your PIMs and factors on the desired preintegration type using the
  template-supporting classes `PreintegratedImuMeasurementsT`, `ImuFactorT`,
  `ImuFactor2T`, `PreintegratedCombinedMeasurementsT`, or
  `CombinedImuFactorT`. Public named specializations are available for the
  standard PIM backends, and the Galilean standard and Combined types are
  available in C++, Python, and MATLAB.
- `NavState` stores tangent blocks in `(R,p,v)` order, whereas Brossard et al.
  write the $SE_2(3)$ matrix in `(R,v,p)` order. Translate the position and
  velocity blocks when comparing equations.
- `LieGroupPreintegration` applies IMU increments with `NavState::expmap` and
  evaluates IMU-factor errors with the $SE_2(3)$ logarithm. This does not change
  the chart used by optimization: `NavState::retract` and `localCoordinates`
  retain GTSAM's component-wise chart for variable updates and for the other
  preintegration backends.
- `omegaCoriolis` is the angular velocity of the navigation frame, expressed
  in navigation-frame coordinates in radians per second. When it is set,
  `PreintegrationBase::predict` and AHRS prediction use the exact rotating-Earth
  transition from Brossard, Barrau, and Bonnabel rather than an additive
  Coriolis approximation. The covariance recursion is unchanged because Earth
  rotation changes prediction and residual assembly, not the preintegrated IMU
  measurement.
- For $w=-\Omega\Delta t$, GTSAM evaluates the exact transition with stable
  SO(3) kernels. In GTSAM's kernel conventions, Brossard's position term is
  $\Gamma^p=(J_l(w)-\Gamma_{2,l}(w))g\Delta t^2$; using
  `DexpFunctor::Gamma()` alone would have the wrong small-angle coefficients.
  AHRS uses the corresponding exact attitude law
  $R_j=\operatorname{Exp}(w)R_i\Delta R_{ij}$.
- `use2ndOrderCoriolis` remains in `PreintegrationParams` and its serialized
  layout for compatibility, but it is ignored: the exact model is used for
  every nonzero `omegaCoriolis`. `NavState::coriolis`, `NavState::correctPIM`,
  and `PreintegratedRotation::integrateCoriolis` are retained behind the GTSAM
  4.3 deprecation guard and are no longer used internally. Use a concrete
  PIM's `predict` method instead.
- `n_gravity` must be the gravity vector consistent with the chosen
  navigation-frame origin. If a local frame is translated, absorb the constant
  centrifugal contribution associated with that origin shift into
  `n_gravity`.
- Using the combined IMU factor is not recommended. Typically biases evolve slowly, and hence a separate, lower frequency Markov chain on the bias is more appropriate.
- For short-duration experiments it is even recommended to use a single constant bias. Bias estimation is notoriously hard to tune/debug, and also acts as a "sink" for any modeling errors. Hence, starting with a constant bias is a good idea to get the rest of the pipeline working.

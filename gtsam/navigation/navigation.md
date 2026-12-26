# Navigation

The `navigation` module in GTSAM provides specialized tools for inertial navigation, GPS integration, and sensor fusion. Here's an overview of key components organized by category:

## Contents

- [Classes](#classes)
  - [Core Navigation Types](#core-navigation-types)
  - [Invariant Kalman Filtering](#invariant-kalman-filtering)
  - [Attitude Estimation](#attitude-estimation)
  - [IMU Preintegration](#imu-preintegration-see-also-below)
  - [GNSS Integration](#gnss-integration)
  - [Body-Frame Velocity](#body-frame-velocity)
  - [Magnetic Field Integration](#magnetic-field-integration)
  - [Simulation Tools](#simulation-tools)
- [AHRSFactor and Preintegration](#ahrsfactor-and-preintegration)
- [IMU Factor and Preintegration](#imu-factor-and-preintegration)
  - [Important notes](#important-notes)
- [GNSS](#gnss)
  - [1. Standalone positioning](#gnss-standalone)
  - [2. Velocity from Doppler](#gnss-doppler)
  - [3. Differential positioning](#gnss-differential)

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

### GNSS Integration

- [GNSS factor architecture](doc/gnss/GnssArchitecture.md) connects the [raw observation tables](#gnss) to the C++ factors.
- [GNSS examples walkthrough](../../python/gtsam/examples/navigation/gnss/GnssExamples.md) maps all eight GNSS Python notebooks onto the three tables below.
- **[GPSFactor](doc/GPSFactor.ipynb)**: Factor for incorporating GPS position measurements.
- **[BarometricFactor](doc/BarometricFactor.ipynb)**: Incorporates barometric altitude measurements.

### Body-Frame Velocity

- **[BodyVelocityFactor](doc/BodyVelocityFactor.ipynb)**: Velocity over ground, measured by a body-fixed sensor such as a Doppler radar, a Doppler velocity log (DVL), or wheel odometry, with `BodyVelocityFactorCalib` for estimating the pose of the sensor and its scale.
- **[NhcFactor](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/NhcFactor.h)**: Non-holonomic constraint of a wheeled vehicle, with `NhcFactorCalib` for estimating the pitch and yaw of its mounting.

These factors connect a `Pose3` and a navigation-frame velocity, the variables of `ImuFactor`. They share one model, the velocity of a body-fixed point in a frame fixed to the body, and differ in what they measure and which constants they estimate:

| Factor | Measurement | Also estimates |
|---|---|---|
| [`BodyVelocityFactor`](doc/BodyVelocityFactor.ipynb) | velocity; the noise model says which components | |
| [`BodyVelocityFactorCalib`](doc/BodyVelocityFactor.ipynb) | the same | sensor pose and scale |
| `NhcFactor` | zero lateral and vertical velocity | |
| `NhcFactorCalib` | the same | mounting pitch and yaw |

### Sensor mounting calibration

Pass constants for known parameters and keys for parameters to estimate.
Initialize each key in `Values` and reuse it across epochs for a rigid mount.
These constructors work in C++ and Python.

```cpp
graph.add(NhcFactor(X(k), V(k), omega, arm, reference, noise));
graph.add(NhcFactor(X(k), V(k), omega, L(0), reference, noise));
graph.add(NhcFactor(X(k), V(k), omega, arm, M(0), reference, noise));
graph.add(NhcFactor(X(k), V(k), omega, L(0), M(0), reference, noise));
```

Choose one of these alternatives per observation. The lever arm `L(0)` is a
body-frame Vector3 in meters. The mounting key `M(0)` is a Vector2 containing
pitch and yaw in radians. The rotation is
`reference * Rz(yaw) * Ry(pitch)`, with identity as the default reference.
NHC alone cannot observe roll about the forward axis. Use
`unwhitenedError(values)` to evaluate factors with calibration keys.

For a camera, supply a calibration object or its key and a fixed Pose3 or
its key. Here both intrinsics and the camera pose in the body are estimated.

```python
graph.add(gtsam.GenericProjectionFactorCal3_S2(
    pixel, noise, body_key, landmark_key, calibration_key, mount_key))
graph.add(gtsam.NhcFactor(
    body_key, velocity_key, omega, arm_key, pitch_yaw_key, nhc_noise))
```

Fixed parameters keep the direct observation model. For calibration keys,
the factor builds its expression on first evaluation and reuses the structure
and Jacobian block order. Each evaluation reads the current state from
`Values`. Calling `rekey` with different keys creates a copy that builds a
new expression on its next evaluation. GNSS batches share the expression
across satellite rows in the same epoch.

#### Sensor calibration keys

Use the same argument slot for a fixed parameter and its key.

| Factor | Parameter | Value stored in the graph |
|---|---|---|
| `GenericProjectionFactor` | Intrinsics, camera pose in body | Calibration type, Pose3 |
| `GenericStereoFactor` | Intrinsics, left camera pose in body | Cal3_S2Stereo, Pose3 |
| `AttitudeFactor` | Sensor-to-body rotation | Rot3 |
| `RangeFactorWithTransform`, `RangeFactorWithTransformBias` | Sensor pose in body | Pose2 or Pose3 |
| `GPSFactorArm`, `GPSFactor2Arm` | Antenna offset in body | Point3 |
| Raw GNSS Arm factors | First argument of `gnss::LeverArm` | Point3 |

```cpp
graph.add(AttitudeFactor<Pose3>(X(k), gravity, direction, R(0), noise2));
graph.add(RangeFactorWithTransform<Pose3, Point3>(
    X(k), landmark, distance, E(0), noise1));
graph.add(GPSFactorArm(X(k), position, L(0), noise3));
```

One direction cannot determine all three angles. Point ranges constrain only
the origin of the sensor. Rectified stereo projection ignores skew. Supply
independent constraints for these unobservable components. For a random walk,
use a different key each epoch and connect consecutive values with a between
factor. For partial mounting calibration, see
[composing inputs](../nonlinear/nonlinear.md#binding-factor-inputs).

#### Body velocity and nonholonomic constraints

Use the world velocity at the body origin and bias-corrected body rate
`omega` (rad/s). Choose the mounting of the point where velocity is measured.
For a vehicle with x forward, constrain the lateral and vertical speeds at
the rear axle. Choose the applicable measurement for each sensor.

```cpp
const Pose3_ body(X(k));
const Rot3_ mount(R(0));
const Point3_ arm(P(0));
const auto v = unrotate(rotation(body), Vector3_(V(k)));
const auto speed = unrotate(mount, v + cross(Vector3_(omega), arm));
graph.addExpressionFactor(noise3, measured, Double_(S(0)) * speed);
const Vector2 zero = Vector2::Zero();
graph.addExpressionFactor(noise2, zero, segment<1, 2>(speed));
```

Without an IMU, place the body origin at the rear axle. Approximate motion
by a constant body twist over a positive interval `dt` in seconds. The last
two components of the Pose3 logarithm give the lateral and vertical motion.

```cpp
const auto motion = logmap(body, Pose3_(X(k + 1)));
graph.addExpressionFactor(noise2, zero, (1.0 / dt) * segment<4, 2>(motion));
```

Both constraints use velocity noise in m/s. Monocular vision and these
zero-speed constraints alone leave metric scale undetermined.

### Magnetic Field Integration

- **[MagFactor](doc/MagFactor.ipynb)**: Factor for incorporating magnetic field measurements.
- **[MagPoseFactor](doc/MagPoseFactor.ipynb)**: Factor for incorporating magnetic field measurements with pose constraints.

### Simulation Tools

- **[Scenario](doc/Scenario.ipynb)**: Base class for defining motion scenarios.
- **[ConstantTwistScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constant twist (angular and linear velocity) motion.
- **[AcceleratingScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constantly accelerating motion.
- **[ChebyshevScenario](doc/ChebyshevScenario.ipynb)** fits a continuous trajectory to timestamped navigation states. In the [figure-eight example](../../doc/images/chebyshev-scenario.png), a rover passes the same point twice with opposite yaw rates.
- **[ScenarioRunner](doc/ScenarioRunner.ipynb)**: Executes scenarios and generates IMU measurements.
- **[GnssScenarioRunner](doc/gnss/GnssScenarioRunner.ipynb)**: Simulates multifrequency code, carrier phase, and Doppler from moving [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) satellites and one or more antenna trajectories.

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

(gnss)=
## GNSS

Use [GPSFactor](doc/GPSFactor.ipynb) when a receiver supplies a position fix directly.
For raw GNSS observations, GTSAM provides 14 factor families (28 classes including `Arm` variants), and the [GNSS factor architecture](doc/gnss/GnssArchitecture.md) documents their underlying measurement models, antenna coordinates, and noise handling.
Select a table based on the estimated state and available data.
Select a row by which shared nuisance terms are eliminated, and select a column by the observable.

For position measurements, the first key represents the antenna phase-center position (`Point3`) in Earth-centered, Earth-fixed (ECEF) coordinates.
An `Arm` variant replaces that position key with a body pose (`Pose3`) using a fixed body-frame offset $b$ from the body origin to the antenna, so $p = t + Rb$.
Supply `ecef_T_nav` when the pose is expressed in a local navigation frame; otherwise, the factor assumes ECEF coordinates.
In C++, Python, and MATLAB, pass one `gnss::LeverArm` (or `gtsam.gnss.LeverArm`) object rather than separate offset, frame, and angular-velocity arguments, and inspect it later with `arm()`.

| Body state frame | Position measurements | Doppler with body rate |
| --- | --- | --- |
| ECEF | `LeverArm(b)` | `LeverArm(b, omega)` |
| Local navigation | `LeverArm(b, ecef_T_nav)` | `LeverArm(b, omega, ecef_T_nav)` |

Both `b` (meters) and `omega` (rad/s) are expressed in body coordinates, while `ecef_T_nav` maps local coordinates into ECEF.
Note that a single `LeverArm` instance can be shared across [code and phase factors](doc/gnss/UndifferencedGnssFactors.ipynb) and [Doppler observations](doc/gnss/DopplerFactors.ipynb) at an epoch; construct a new instance whenever the angular velocity changes.

#### Fixed or estimated antenna offset in C++

Pass a body-frame Point3 in meters or its key to `gnss::LeverArm`. For a
shared offset, initialize `L(0)` once. Supply the current body rate in rad/s
for Doppler. The optional last argument is the navigation-to-ECEF transform.

```cpp
const auto mode = gnss::ClockElimination::Projection;
const gnss::LeverArm arm(L(0), omega);
DoubleDifferencePseudorangeFactorArm code(X(k), arm, mode);
DoubleDifferenceCarrierPhaseFactorArm phase(X(k), arm, mode);
SingleDifferenceDopplerFactorArm rate(X(k), V(k), arm, mode);
// Append observations before adding each batch to the graph.
graph.add(code);
graph.add(phase);
graph.add(rate);
```

The same offset key works with explicit clocks. Each epoch evaluates its
antenna geometry once. The body origin needs independent constraints to
separate its translation from the offset. Doppler senses the offset through
body rotation.

(gnss-standalone)=
### 1. Standalone positioning

Four factor families (eight classes including `Arm` variants) process observations from a single receiver for independent positioning and precise point positioning (PPP).
Every factor in this table estimates receiver position in meters and receiver clock bias in **seconds**, given each satellite's ECEF position, clock bias in seconds, and observation in **meters**.
Their common geometric prediction is $P(p, b_r) = \rho(s, p) + c(b_r - b_s)$, where $\rho$ includes the first-order Sagnac correction, and each residual equals the prediction minus the measurement.

![Factor graphs for standalone pseudorange and carrier phase, with and without atmospheric delays.](doc/gnss/fgz/table-1-standalone-positioning.svg)

| Model | Pseudorange | Carrier phase |
| --- | --- | --- |
| [Standalone](doc/gnss/GnssFactors.ipynb) | `PseudorangeFactor` batches satellites at one epoch. | `CarrierPhaseFactor` batches phase rows with one ambiguity $N$ in **cycles** per signal. |
| [Undifferenced (PPP)](doc/gnss/UndifferencedGnssFactors.ipynb) | `UndifferencedPseudorangeFactor` batches rows with a shared zenith wet delay $Z$ and per-satellite ionosphere $I$. | `UndifferencedCarrierPhaseFactor` uses the same batch layout with $m_w Z-\mu I+\lambda N$. |

In PPP, code and phase share a zenith wet delay $Z$ and a satellite-specific slant ionospheric delay $I$ (both in meters), parameterized by a known wet mapping $m_w$, ionospheric coefficient $\mu$, and wavelength $\lambda$.
When $Z = I = 0$, the standalone and PPP factors produce identical residuals and Jacobians on their shared variables.
Both phase factors take measurements in meters and carry ambiguity derivative $\lambda$ (meters per cycle).
Migrating from the deprecated meter-valued standalone constructor therefore requires passing $\lambda$ after the satellite clock bias and dividing the old ambiguity estimate and standard deviation by $\lambda$.
The model `gnss.CarrierPhase` has named constructors that supply $\lambda$ for each signal, such as `gnss.CarrierPhase.WithGpsL1(satellite)` and `gnss.CarrierPhase.WithGlonassG1(channel, satellite)`.
For a real-data comparison of five single-receiver trajectory estimators on GPS measurements, see the [GNSS carrier-phase odometry example](../../python/gtsam/examples/navigation/gnss/GnssOdometryExample.ipynb).

#### Receiver clock dynamics

[TwoStateClockFactorScalar](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/TwoStateClockFactor.h) links the receiver bias $b$ in seconds and drift $d$ in seconds per second across epochs. It predicts $b_k=b_{k-1}+\Delta t\,d_{k-1}$ and $d_k=d_{k-1}$, then weighs the two prediction errors jointly. Random changes in frequency affect the final drift and accumulate into the bias, so the process covariance contains a cross term $S_d\Delta t^2/2$.

Use the same bias keys in the code or carrier-phase factors and the clock transitions. Initialize the bias and drift states, add observations or priors that anchor them, and start a new clock segment after a receiver reset. Each transition uses its own elapsed time.

```cpp
graph.emplace_shared<gtsam::TwoStateClockFactorScalar>(
    previousBiasKey, previousDriftKey, currentBiasKey, currentDriftKey,
    deltaTime, biasSpectralDensity, driftSpectralDensity);
```

The spectral densities describe white frequency noise and random-walk frequency noise. Use `FromAllan` with the oscillator's fitted $h_0$ and $h_{-2}$ coefficients, or supply a two-dimensional noise model directly. `TwoStateClockFactor` provides the same transition for graphs that store each epoch's clock as a single `Vector2` in bias-then-drift order.

The [Standalone GNSS notebook](doc/gnss/GnssFactors.ipynb) shows how the clock factor estimates bias and drift through a gap in pseudorange observations.

(gnss-doppler)=
### 2. Velocity from Doppler

Two factor families (four classes including `Arm` variants) batch epoch observations to estimate receiver velocity in m/s.
For `DopplerFactor`, construct a `RangeRate` model from the satellite position, velocity, and clock drift together with the nominal receiver position, then pass it with the measured range rate $-\lambda D$ (m/s) and optional `sigma` to `DopplerFactor.add(...)`, where $D$ is the Doppler shift in Hz.
For `SingleDifferenceDopplerFactor`, pass the same per-satellite models, measured rates and sigmas to `add(...)`.
Weighted projection removes receiver drift by default. Select `ClockElimination::DoubleDifference` to difference against the first satellite.
Huber applies one weight to the whole epoch by default. For a separate weight per satellite, use the scalar reweighting scheme with projection.

```python
estimator = gtsam.noiseModel.mEstimator
huber = estimator.Huber.Create(1.345, estimator.Base.ReweightScheme.Scalar)
factor = gtsam.SingleDifferenceDopplerFactor(velocity_key, gtsam.ClockElimination.Projection, huber)
for range_rate, measured, sigma in observations:
    factor.add(range_rate, measured, sigma)
```

See the [single-difference velocity example](../../python/gtsam/examples/navigation/gnss/SingleDifferenceDopplerExample.ipynb).

![Factor graphs for standalone and single-difference Doppler.](doc/gnss/fgz/table-2-velocity-from-doppler.svg)

| Model | Doppler | Clock treatment |
| --- | --- | --- |
| [Standalone](doc/gnss/DopplerFactors.ipynb) | `DopplerFactor` | Supply the clock keys in chronological order. The range-rate term is $c(b_k-b_{k-1})/\Delta t$. |
| [Single difference](doc/gnss/SingleDifferenceDopplerFactors.ipynb) | `SingleDifferenceDopplerFactor` | Eliminate receiver clock drift by projection or satellite differencing. |

The `Arm` variants order keys as body pose, body velocity, and any clock keys, with pose and velocity expressed in the same frame.
The predicted antenna velocity is $v_o + R(\omega \times b)$ for body-origin velocity $v_o$, whereas omitting $\omega$ assumes zero rotational velocity.
Under `ecef_T_nav`, only the rotation affects the range rate.

(gnss-differential)=
### 3. Differential positioning

Eight factor families (16 classes including `Arm` variants) cover all four combinations of estimating or eliminating satellite corrections and receiver clocks.
`Differential` and `SatelliteDifference` keep per-satellite corrections $\delta_s$ as explicit shared keys across receivers, while `ReceiverDifference` and `DoubleDifference` consume rover-minus-base single differences against a known base position to cancel those corrections directly.
When the receiver clock difference $\Delta b = b_r - b_B$ is estimated explicitly, it is stored in seconds and contributes $c\,\Delta b$ meters to the range prediction.

![Factor graphs for Double Difference, Receiver Difference, Satellite Difference and Differential positioning.](doc/gnss/fgz/table-3-differential-positioning.svg)

| Model | Pseudorange | Carrier phase | Satellite correction | Receiver clock |
| --- | --- | --- | --- | --- |
| [Double difference](doc/gnss/DoubleDifferenceGnssFactors.ipynb) | `DoubleDifferencePseudorangeFactor` | `DoubleDifferenceCarrierPhaseFactor` | Eliminated | Differenced out or projected out |
| [Receiver difference](doc/gnss/ReceiverDifferenceGnssFactors.ipynb) | `ReceiverDifferencePseudorangeFactor` | `ReceiverDifferenceCarrierPhaseFactor` | Eliminated | Estimated |
| [Satellite difference](doc/gnss/SatelliteDifferenceGnssFactors.ipynb) | `SatelliteDifferencePseudorangeFactor` | `SatelliteDifferenceCarrierPhaseFactor` | Estimated | Differenced out or projected out |
| [Differential](doc/gnss/DifferentialGnssFactors.ipynb) | `DifferentialPseudorangeFactor` | `DifferentialCarrierPhaseFactor` | Estimated | Estimated |

`Differential` and `SatelliteDifference` batch raw observations per receiver and epoch and subtract $\delta_s$ in meters.
This means base and rover factors share each satellite correction key and can link those corrections across epochs, as demonstrated in the [differential code example](../../python/gtsam/examples/navigation/gnss/DifferentialPseudorangeExample.ipynb).
Several satellites can also share one correction key to estimate a receiver bias, such as the offset between Galileo and GPS, as shown in the [receiver bias example](../../python/gtsam/examples/navigation/gnss/GnssBiasExample.ipynb).
`Differential` keeps each receiver clock explicit, whereas `SatelliteDifference` eliminates the receiver clock internally per observable.
Like `DoubleDifference`, it defaults to reference differencing (row 0 as reference), with weighted clock projection selectable via `ClockElimination`.

The known-base rows batch single differences instead of raw observations.
Use `ReceiverDifference` when connecting clock differences across epochs or sharing a clock difference between code and phase, and use `DoubleDifference` when each observable should eliminate its own clock.
By default, `DoubleDifference` subtracts each target from the first observation and models the induced covariance; alternatively, [weighted clock projection](doc/gnss/ClockProjectionGnssFactors.ipynb) requires no reference satellite.
Both modes yield the same information matrix under Gaussian noise or `Block` robust weighting.

**Satellite outliers.** If you supply Huber or Cauchy with its default `Block` setting, `DoubleDifference` and `SatelliteDifference` apply one weight to the entire batch. One bad satellite can downweight all the others.
`Scalar` gives each satellite its own weight, as an explicit clock in `ReceiverDifference` or `Differential` does. See [clock elimination](doc/gnss/GnssArchitecture.md#gnss-clock-elimination).

For `DoubleDifference` and `SatelliteDifference`, check `factor.epoch().size() >= 2` before adding the factor to the graph.
A single satellite gives zero residuals in reference mode (`dim() == 0`). Projection retains one row but removes all its information.

Every carrier-phase family estimates one ambiguity in cycles per signal or tracking arc.
For known-base factors, those ambiguities represent between-receiver differences, and `DoubleDifference` contributes $\lambda_{\mathrm{ref}} N_{\mathrm{ref}} - \lambda_{\mathrm{target}} N_{\mathrm{target}}$ per target row.
For integer ambiguity resolution and complete multi-epoch graphs, see [AmbiguityGraph](doc/gnss/AmbiguityGraph.ipynb), the [RTK and PPP example](../../python/gtsam/examples/navigation/gnss/RtkAndPppExample.ipynb), the [multi-epoch ambiguity tracking example](../../python/gtsam/examples/navigation/gnss/GnssAmbiguityTrackingExample.ipynb) (comparing all four Table 3 families with temporal links and a cycle slip), and the [GNSS hybrid ambiguity example](../../python/gtsam/examples/navigation/gnss/GnssHybridAmbiguityExample.ipynb).

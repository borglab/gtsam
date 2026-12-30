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

### Selecting calibration coordinates

Pass a fixed `Pose3` to `NhcFactor` to keep the whole vehicle frame fixed.
To estimate part of the transform, pass a `Pose3Calibration` with one key,
a reference pose, and a list of distinct axes. The list sets the variable
order and the Jacobian column order. For example, estimate pitch and the
longitudinal lever arm with a two-dimensional state.

```cpp
using Calib = gtsam::Pose3Calibration;
const gtsam::Pose3 body_P_vehicle(mountRotation, leverArm);
const Calib calibration(key, body_P_vehicle, {Calib::Pitch, Calib::Tx});
initial.insert(key, gtsam::Vector2{0.0, 0.0});
graph.add(gtsam::NhcFactor(x, v, omega, calibration, noise));
```

```python
Calib = gtsam.Pose3Calibration
body_P_vehicle = gtsam.Pose3(mount_rotation, lever_arm)
calibration = Calib(key, body_P_vehicle, [Calib.Pitch, Calib.Tx])
initial.insert(key, np.zeros(2))
graph.add(gtsam.NhcFactor(x, v, omega, calibration, noise))
```

`body_P_vehicle` describes the vehicle constraint frame in body coordinates.
It is the reference pose at zero correction. The state holds corrections.
For a reference arm of 1.2 m along x,
`[0.05, -0.1]` applies 0.05 rad of pitch and gives a 1.1 m arm along x.
The y and z lever arms stay fixed. Reuse the key across epochs for one
shared calibration. Turning helps constrain the longitudinal offset.

Within each group, use a `double` for one axis and a vector of the selected
length for two through six axes. Omitted corrections stay zero. The physical composition
order stays the same for every ordering of the state.

```text
R = R_reference * Rz(Yaw) * Ry(Pitch) * Rx(Roll)
t = t_reference + [Tx, Ty, Tz]
```

Angular corrections are in radians. Translation corrections are in metres
along body axes. Fixed roll means zero roll correction relative to the
reference. Absolute Euler roll can change for a tilted reference.
Use a nearby reference orientation to avoid the Euler singularity at a pitch
correction of 90 degrees in either direction. NHC alone cannot determine
roll about the forward axis during ideal forward motion.

### Sharing a lever arm while angles drift

Build the frame configuration once. Give each group one key when adding a
factor. Here `E(i)` holds two angle corrections for epoch i, and `L(0)` holds
one longitudinal offset shared by every epoch. The remaining corrections
stay zero. Initialize `L(0)` once and add a random walk only between the
angle variables.

```cpp
using namespace gtsam::symbol_shorthand;
using Calib = gtsam::Pose3Calibration;
Calib calib(body_P_vehicle);
calib.add({Calib::Pitch, Calib::Yaw});
calib.add({Calib::Tx});
initial.insert(L(0), 0.0);

for (size_t i = 0; i < samples.size(); ++i) {
  initial.insert(E(i), gtsam::Vector2{0.0, 0.0});
  graph.add(gtsam::NhcFactor(X(i), V(i), {E(i), L(0)},
                             samples[i].omega, calib, noise));
  if (i > 0) {
    graph.add(gtsam::BetweenFactor<gtsam::Vector2>(
        E(i - 1), E(i), gtsam::Vector2::Zero(), rwNoise));
  }
}
```

The example assumes body states and their measurements are in the graph.
Choose `rwNoise` for the time between samples. Add an initial angle prior
or independent observations if the motion leaves the calibration ambiguous.
Recover a frame with `calib.resolve(result, {E(i), L(0)})`.

If all keys are known when constructing the calibration, use
`calib.add(key, axes)` for every group and omit the key list from the
factor. Each axis and key can occur at most once per configuration. Each
factor copies its configuration, so editing the original later leaves
previously added measurements unchanged.

For a custom factor, `calibration.resolve(values, &J)` returns the pose and fills
a right-local 6-by-N derivative in a `Pose3Calibration::Jacobian`. Multiply
the observation's pose Jacobian by `J` to obtain the N calibration columns.
Split them in insertion order using `calibration.widths()`.

The previous keyed NHC constructors and calibration presets have been
removed. Grouped calibrations use NHC archive version 4. Rebuild earlier
archives from the measurements and reference poses. When migrating absolute lever-arm states, subtract the reference
translation to obtain the new offsets.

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

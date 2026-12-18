# Navigation

The `navigation` module in GTSAM provides specialized tools for inertial navigation, GPS integration, and sensor fusion. Here's an overview of key components organized by category:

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
- **[GPSFactor](doc/GPSFactor.ipynb)**: Factor for incorporating GPS position measurements.
- **[BarometricFactor](doc/BarometricFactor.ipynb)**: Incorporates barometric altitude measurements.

### Magnetic Field Integration

- **[MagFactor](doc/MagFactor.ipynb)**: Factor for incorporating magnetic field measurements.
- **[MagPoseFactor](doc/MagPoseFactor.ipynb)**: Factor for incorporating magnetic field measurements with pose constraints.

### Simulation Tools

- **[Scenario](doc/Scenario.ipynb)**: Base class for defining motion scenarios.
- **[ConstantTwistScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constant twist (angular and linear velocity) motion.
- **[AcceleratingScenario](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/Scenario.h)**: Implements constantly accelerating motion.
- **[ScenarioRunner](doc/ScenarioRunner.ipynb)**: Executes scenarios and generates IMU measurements.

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

## GNSS

[GNSS factor architecture](doc/gnss/GnssArchitecture.md) explains how the three tables map to C++ measurement models, antenna coordinates and noise handling.

Use [GPSFactor](doc/GPSFactor.ipynb) when the receiver supplies a position fix. GTSAM provides 9 factor families for raw GNSS observations, or 18 factors including the `Arm` variants. Choose a **table** by the state you want to estimate and the data you pass to each factor. Choose a **row** by how the model handles shared errors and a **column** by the observable. Append `Arm` to the class name when the antenna is offset from the body origin.

For position measurements, the first key holds the antenna phase-center position (`Point3`) in Earth-centered, Earth-fixed (ECEF) coordinates. An `Arm` factor replaces it with a body pose (`Pose3`). The fixed body-frame offset $b$ from the body origin to the antenna gives $p=t+Rb$. Supply `ecef_T_nav` when the pose is in a local navigation frame.

Pass one `gnss::LeverArm` in C++ or `gtsam.gnss.LeverArm` in Python and MATLAB. The factor's `arm()` accessor returns the stored configuration. In Python and MATLAB, replace separate offset, frame and angular velocity arguments with this single object.

| Body state frame | Position measurements | Doppler with body rate |
| --- | --- | --- |
| ECEF | `LeverArm(b)` | `LeverArm(b, omega)` |
| Local navigation | `LeverArm(b, ecef_T_nav)` | `LeverArm(b, omega, ecef_T_nav)` |

Express `b` in meters and `omega` in rad/s, both in body coordinates. `ecef_T_nav` maps local coordinates into ECEF. Reuse one arm across the [code and phase factors](doc/gnss/UndifferencedGnssFactors.ipynb) and [Doppler observations](doc/gnss/DopplerFactors.ipynb) at an epoch. Construct a new arm when the angular velocity changes.

### 1. Standalone positioning

Four factor families (eight factors including `Arm` variants) take observations from one receiver for independent positioning, including precise point positioning (PPP).

All factors in this table estimate receiver position in meters and receiver clock bias in **seconds**. For each satellite, supply its ECEF position, its clock bias in seconds and a measurement in **meters**. The common prediction is $P(p,b_r)=\rho(s,p)+c(b_r-b_s)$, where $\rho$ includes the Sagnac correction. Each residual is the prediction minus the measurement.

![Factor graphs for standalone pseudorange and carrier phase, with and without atmospheric delays.](doc/gnss/fgz/table-1-standalone-positioning.svg)

| Model | Pseudorange | Carrier phase |
| --- | --- | --- |
| [Standalone](doc/gnss/GnssFactors.ipynb) | `PseudorangeFactor` batches satellites at one epoch. | `CarrierPhaseFactor` batches phase rows with one ambiguity $N$ in **cycles** per signal. |
| [Undifferenced (PPP)](doc/gnss/UndifferencedGnssFactors.ipynb) | `UndifferencedPseudorangeFactor` batches rows with a shared zenith wet delay $Z$ and per-satellite ionosphere $I$. | `UndifferencedCarrierPhaseFactor` uses the same batch layout with $m_w Z-\mu I+\lambda N$. |

In precise point positioning (PPP), code and phase share a zenith wet delay $Z$ and a satellite-specific slant ionospheric delay $I$, both in meters. The wet mapping $m_w$, ionospheric coefficient $\mu$ and wavelength $\lambda$ are known. The phase ambiguity $N$ is in **cycles**. A code and phase pair can share the same clock and delay keys.

With $Z=I=0$, standalone and PPP factors predict the same residuals and Jacobians for their shared variables. Both phase factors take observations in meters and have ambiguity derivative $\lambda$. When migrating a standalone factor from the deprecated meter-valued constructor, pass the wavelength after the satellite clock bias and divide the old ambiguity estimate and its standard deviation by $\lambda$.

The [GNSS carrier-phase odometry example](../../python/gtsam/examples/navigation/GnssOdometryExample.ipynb) compares four single-receiver trajectory estimators on real GPS measurements.

### 2. Velocity from Doppler

Two factor families (four factors including `Arm` variants) estimate receiver velocity in m/s and batch observations by epoch. Supply the satellite position, velocity and clock drift, the nominal receiver position and the measured range rate $-\lambda D$ in m/s to `ObservationRangeRate`. Here $D$ is the Doppler shift in Hz and $\lambda$ is the wavelength in meters per cycle.

Construct an `InterSatRangeRate` from the reference and target `RangeRate` models, then supply it and the reference minus target measurement to `ObservationInterSatRangeRate`. Construct both models at the same nominal receiver position and reuse the reference across pairs. See the [velocity example](../../python/gtsam/examples/navigation/SingleDifferenceDopplerExample.ipynb) for a complete batch.

![Factor graphs for standalone and single-difference Doppler.](doc/gnss/fgz/table-2-velocity-from-doppler.svg)

| Model | Doppler | Clock treatment |
| --- | --- | --- |
| [Standalone](doc/gnss/DopplerFactors.ipynb) | `DopplerFactor` | Supply the clock keys in chronological order. The range-rate term is $c(b_k-b_{k-1})/\Delta t$. |
| [Single difference](doc/gnss/SingleDifferenceDopplerFactors.ipynb) | `SingleDifferenceDopplerFactor` | Difference two satellites observed by one receiver to cancel its clock drift. |

The `Arm` variants take the body pose key first, then the body velocity key, followed by any clock keys. Express the pose and velocity in the same frame. The antenna velocity is $v_o+R(\omega\times b)$, where $v_o$ is the velocity of the body origin. Omitting $\omega$ assumes zero rotational velocity. With `ecef_T_nav`, only its rotation affects the range rate.

### 3. Differential positioning

Three factor families (six factors including `Arm` variants) support differential positioning. `DifferentialPseudorangeFactor` estimates satellite corrections $\delta_s$ and receiver clock biases explicitly. Double Difference factors take observations from both receivers and a known base position, subtracting base from rover for each satellite to cancel the shared satellite correction and eliminating the receiver clock difference internally.

| Model | Pseudorange | Carrier phase | Satellite correction | Receiver clock |
| --- | --- | --- | --- | --- |
| Differential | `DifferentialPseudorangeFactor` | — | Estimated | Estimated |
| [Double difference](doc/gnss/DoubleDifferenceGnssFactors.ipynb) | `DoubleDifferencePseudorangeFactor` | `DoubleDifferenceCarrierPhaseFactor` | Eliminated | Differenced out or projected out |

`DifferentialPseudorangeFactor` batches raw pseudorange observations per receiver and epoch, subtracting $\delta_s$ in meters so a base and rover can share each satellite correction key while using their own position and clock keys. The [differential code example](../../python/gtsam/examples/navigation/DifferentialPseudorangeExample.ipynb) shows how to share satellite correction keys.

`DoubleDifference` eliminates its own clock. Its default mode subtracts each target from the first observation and accounts for the induced covariance. Alternatively, select [weighted clock projection](doc/gnss/ClockProjectionGnssFactors.ipynb), which requires no reference satellite. The two modes give the same information with Gaussian noise or block robust weighting. Scalar robust weighting can give different results.

Phase estimates one ambiguity in cycles per signal or tracking arc. For `DoubleDifferenceCarrierPhaseFactor`, the ambiguities are between-receiver differences, contributing $\lambda(N_{ref}-N_{target})$ for each target.

See [AmbiguityGraph](doc/gnss/AmbiguityGraph.ipynb) for integer ambiguity resolution and the [RTK and PPP example](../../python/gtsam/examples/navigation/RtkAndPppExample.ipynb) for complete graphs.

### Python API overview

[Standalone](#table-1-standalone-positioning) · [Doppler](#table-2-velocity-from-doppler) · [Differential](#table-3-differential-positioning)

Run the blocks in table order to reuse shared inputs. Each pair shows the standard factor followed by its `Arm` variant. **Bold expressions in the Python examples are graph keys.** Here `k` indexes the epoch, `i` indexes the satellite, and `0` is the reference satellite index where applicable. Ambiguity values are in cycles.

#### Table 1. Standalone positioning

**Standalone** · Use **`P(k)`** for the antenna position (`Point3`), or **`X(k)`** for the body pose (`Pose3`) with a lever arm. Both take **`B(k)`**, the key for the receiver clock bias in seconds. Each observation takes the known satellite clock bias `sat_clock_bias_s` in seconds. It is zero here because the measurements are already corrected for the satellite clock. Phase also takes **`N(i)`** in `add()`.

<div class="gnss-python-example">
<div>import gtsam as g</div>
<div>import numpy as np</div>
<div>from gtsam import gnss as n</div>
<div>from gtsam.symbol_shorthand import B, C, D, I, N, P, V, W, X</div>
<div><br></div>
<div>k, i = 4, 7</div>
<div>sat = np.array([20e6, 14e6, 10e6])</div>
<div>sat_clock_bias_s = 0.0</div>
<div>range_m, range_sigma_m = 24e6, 1.0</div>
<div>f = g.PseudorangeFactor(<strong>P(k)</strong>, <strong>B(k)</strong>)</div>
<div>f.add(n.ObservationPseudorange(n.Pseudorange(sat, sat_clock_bias_s), range_m, range_sigma_m))</div>
<div><br></div>
<div>body_to_antenna_m = np.array([0.2, 0., 0.])</div>
<div>arm = n.LeverArm(body_to_antenna_m)</div>
<div>f = g.PseudorangeFactorArm(<strong>X(k)</strong>, <strong>B(k)</strong>, arm)</div>
<div>f.add(n.ObservationPseudorange(n.Pseudorange(sat, sat_clock_bias_s), range_m, range_sigma_m))</div>
<div><br></div>
<div>wavelength = 0.19</div>
<div>phase_cycles = 126e6</div>
<div>phase_m, phase_sigma_m = wavelength * phase_cycles, 0.01</div>
<div>f = g.CarrierPhaseFactor(<strong>P(k)</strong>, <strong>B(k)</strong>)</div>
<div>f.add(<strong>N(i)</strong>, n.ObservationCarrierPhase(</div>
<div class="gnss-python-continuation">n.CarrierPhase(wavelength, sat, sat_clock_bias_s), phase_m, phase_sigma_m))</div>
<div>f = g.CarrierPhaseFactorArm(<strong>X(k)</strong>, <strong>B(k)</strong>, arm)</div>
<div>f.add(<strong>N(i)</strong>, n.ObservationCarrierPhase(</div>
<div class="gnss-python-continuation">n.CarrierPhase(wavelength, sat, sat_clock_bias_s), phase_m, phase_sigma_m))</div>
</div>

**Undifferenced (PPP)** · Pass the shared wet-delay key **`W(k)`** to the constructor and the satellite's ionosphere key **`I(i)`** to `add()`.

<div class="gnss-python-example">
<div>wet_mapping, iono_coefficient = 1.4, 1.0</div>
<div>f = g.UndifferencedPseudorangeFactor(<strong>P(k)</strong>, <strong>B(k)</strong>, <strong>W(k)</strong>)</div>
<div>f.add(<strong>I(i)</strong>, n.ObservationAtmosphericPseudorange(</div>
<div class="gnss-python-continuation">n.AtmosphericPseudorange(n.Pseudorange(sat, sat_clock_bias_s), wet_mapping, iono_coefficient),</div>
<div class="gnss-python-continuation">range_m, range_sigma_m))</div>
<div>f = g.UndifferencedPseudorangeFactorArm(<strong>X(k)</strong>, <strong>B(k)</strong>, <strong>W(k)</strong>, arm)</div>
<div>f.add(<strong>I(i)</strong>, n.ObservationAtmosphericPseudorange(</div>
<div class="gnss-python-continuation">n.AtmosphericPseudorange(n.Pseudorange(sat, sat_clock_bias_s), wet_mapping, iono_coefficient),</div>
<div class="gnss-python-continuation">range_m, range_sigma_m))</div>
<div><br></div>
<div>f = g.UndifferencedCarrierPhaseFactor(<strong>P(k)</strong>, <strong>B(k)</strong>, <strong>W(k)</strong>)</div>
<div>f.add(<strong>I(i)</strong>, <strong>N(i)</strong>, n.ObservationAtmosphericCarrierPhase(</div>
<div class="gnss-python-continuation">n.AtmosphericCarrierPhase(n.CarrierPhase(wavelength, sat, sat_clock_bias_s), wet_mapping, iono_coefficient),</div>
<div class="gnss-python-continuation">phase_m, phase_sigma_m))</div>
<div>f = g.UndifferencedCarrierPhaseFactorArm(<strong>X(k)</strong>, <strong>B(k)</strong>, <strong>W(k)</strong>, arm)</div>
<div>f.add(<strong>I(i)</strong>, <strong>N(i)</strong>, n.ObservationAtmosphericCarrierPhase(</div>
<div class="gnss-python-continuation">n.AtmosphericCarrierPhase(n.CarrierPhase(wavelength, sat, sat_clock_bias_s), wet_mapping, iono_coefficient),</div>
<div class="gnss-python-continuation">phase_m, phase_sigma_m))</div>
</div>

#### Table 2. Velocity from Doppler

**Standalone** · After **`V(k)`**, pass the previous receiver clock key **`B(prev_k)`** and the current key **`B(k)`**. The `Arm` variant takes **`X(k)`** first.

<div class="gnss-python-example">
<div>rover = np.array([6.378e6, 0., 0.])</div>
<div>sat_vel = np.array([0., 2000., 0.])</div>
<div>sat_clock_drift_s_per_s = 0.0</div>
<div>doppler_hz = -800.0</div>
<div>rate_mps, rate_sigma_mps = -wavelength * doppler_hz, 0.1</div>
<div>prev_k, dt_s = k - 1, 1.0</div>
<div>f = g.DopplerFactor(<strong>V(k)</strong>, <strong>B(prev_k)</strong>, <strong>B(k)</strong>, dt_s)</div>
<div>f.add(n.ObservationRangeRate(</div>
<div class="gnss-python-continuation">n.RangeRate(sat, sat_vel, sat_clock_drift_s_per_s, rover), rate_mps, rate_sigma_mps))</div>
<div><br></div>
<div>body_rate_radps = np.array([0., 0., 0.1])</div>
<div>rate_arm = n.LeverArm(body_to_antenna_m, body_rate_radps)</div>
<div>f = g.DopplerFactorArm(<strong>X(k)</strong>, <strong>V(k)</strong>, <strong>B(prev_k)</strong>, <strong>B(k)</strong>, rate_arm, dt_s)</div>
<div>f.add(n.ObservationRangeRate(</div>
<div class="gnss-python-continuation">n.RangeRate(sat, sat_vel, sat_clock_drift_s_per_s, rover), rate_mps, rate_sigma_mps))</div>
</div>

**Single difference** · Use **`V(k)`** with **`X(k)`** first for the `Arm` variant. Supply the reference first and measure reference minus target.

<div class="gnss-python-example">
<div>ref_sat = np.array([20e6, -14e6, 10e6])</div>
<div>ref_vel = np.array([0., -2000., 0.])</div>
<div>ref_clock_drift_s_per_s = 0.0</div>
<div>reference = n.RangeRate(ref_sat, ref_vel, ref_clock_drift_s_per_s, rover)</div>
<div>ref_doppler_hz = -900.0</div>
<div>sd_rate_mps = -wavelength * (ref_doppler_hz - doppler_hz)</div>
<div>sd_rate_sigma_mps = 0.15</div>
<div>f = g.SingleDifferenceDopplerFactor(<strong>V(k)</strong>)</div>
<div>f.add(n.ObservationInterSatRangeRate(</div>
<div class="gnss-python-continuation">n.InterSatRangeRate(reference, n.RangeRate(sat, sat_vel, sat_clock_drift_s_per_s, rover)),</div>
<div class="gnss-python-continuation">sd_rate_mps, sd_rate_sigma_mps))</div>
<div>f = g.SingleDifferenceDopplerFactorArm(<strong>X(k)</strong>, <strong>V(k)</strong>, rate_arm)</div>
<div>f.add(n.ObservationInterSatRangeRate(</div>
<div class="gnss-python-continuation">n.InterSatRangeRate(reference, n.RangeRate(sat, sat_vel, sat_clock_drift_s_per_s, rover)),</div>
<div class="gnss-python-continuation">sd_rate_mps, sd_rate_sigma_mps))</div>
</div>

#### Table 3. Differential positioning

**Differential** · Pass the satellite correction key **`C(i)`** to `add()`.

<div class="gnss-python-example">
<div>f = g.DifferentialPseudorangeFactor(<strong>P(k)</strong>, <strong>B(k)</strong>)</div>
<div>f.add(<strong>C(i)</strong>, n.ObservationPseudorange(</div>
<div class="gnss-python-continuation">n.Pseudorange(sat, sat_clock_bias_s), range_m, range_sigma_m))</div>
<div>f = g.DifferentialPseudorangeFactorArm(<strong>X(k)</strong>, <strong>B(k)</strong>, arm)</div>
<div>f.add(<strong>C(i)</strong>, n.ObservationPseudorange(</div>
<div class="gnss-python-continuation">n.Pseudorange(sat, sat_clock_bias_s), range_m, range_sigma_m))</div>
</div>

**Double difference** · Observations are rover minus base in meters. Append the reference first, then the targets. Set `mode=g.ClockElimination.Projection` in the constructor to eliminate the clock by weighted projection without designating a reference. For phase, pass **`N(ref_i)`** with the reference and **`N(i)`** with the target.

<div class="gnss-python-example">
<div>base = rover + [0., 100., 0.]</div>
<div>sat_base = sat + [0., 0.5, 0.]</div>
<div>sd_range_m, sd_range_sigma_m = 8.0, 1.0</div>
<div>sd_phase_m, sd_phase_sigma_m = 8.1, 0.01</div>
<div>ref_sat_base = ref_sat + [0., -0.5, 0.]</div>
<div>ref_range_m = 5.0</div>
<div>ref_range = n.ObservationDifferencedPseudorange(</div>
<div class="gnss-python-continuation">n.DifferencedPseudorange(base, ref_sat_base, ref_sat), ref_range_m, sd_range_sigma_m)</div>
<div>f = g.DoubleDifferencePseudorangeFactor(<strong>P(k)</strong>)</div>
<div>f.add(ref_range)</div>
<div>f.add(n.ObservationDifferencedPseudorange(n.DifferencedPseudorange(base, sat_base, sat), sd_range_m, sd_range_sigma_m))</div>
<div>f = g.DoubleDifferencePseudorangeFactorArm(<strong>X(k)</strong>, arm)</div>
<div>f.add(ref_range)</div>
<div>f.add(n.ObservationDifferencedPseudorange(n.DifferencedPseudorange(base, sat_base, sat), sd_range_m, sd_range_sigma_m))</div>
<div><br></div>
<div>ref_i = 0</div>
<div>ref_phase_m = 5.1</div>
<div>ref_phase = n.ObservationDifferencedCarrierPhase(</div>
<div class="gnss-python-continuation">n.DifferencedCarrierPhase(wavelength, base, ref_sat_base, ref_sat), ref_phase_m, sd_phase_sigma_m)</div>
<div>f = g.DoubleDifferenceCarrierPhaseFactor(<strong>P(k)</strong>)</div>
<div>f.add(<strong>N(ref_i)</strong>, ref_phase)</div>
<div>f.add(<strong>N(i)</strong>, n.ObservationDifferencedCarrierPhase(</div>
<div class="gnss-python-continuation">n.DifferencedCarrierPhase(wavelength, base, sat_base, sat), sd_phase_m, sd_phase_sigma_m))</div>
<div>f = g.DoubleDifferenceCarrierPhaseFactorArm(<strong>X(k)</strong>, arm)</div>
<div>f.add(<strong>N(ref_i)</strong>, ref_phase)</div>
<div>f.add(<strong>N(i)</strong>, n.ObservationDifferencedCarrierPhase(</div>
<div class="gnss-python-continuation">n.DifferencedCarrierPhase(wavelength, base, sat_base, sat), sd_phase_m, sd_phase_sigma_m))</div>
</div>

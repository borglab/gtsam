(gnss)=
# GNSS

The `gnss` module supports satellite positioning, velocity estimation and ambiguity resolution.
The [GNSS examples](../../python/gtsam/examples/gnss/GnssExamples.md) show how to use real data and [simulated satellite observations](doc/GnssScenarioRunner.ipynb).

C++ headers live under `gtsam/gnss/`, including `<gtsam/gnss/GPSFactor.h>` and `<gtsam/gnss/PseudorangeFactor.h>`. The [clock process factors](../navigation/TwoStateClockFactor.h) remain in `gtsam/navigation/`.

## Choosing a factor

Use [GPSFactor](doc/GPSFactor.ipynb) when a receiver supplies a position fix directly.
For raw observations, choose the observable and the variables you want to estimate.

| Available data and goal | Start with |
| --- | --- |
| Code or phase observations from one receiver | [Standalone positioning](#1-standalone-positioning) with `PseudorangeFactor` or `CarrierPhaseFactor` |
| Also estimate atmospheric delays for precise point positioning (PPP) | [Undifferenced factors](doc/UndifferencedGnssFactors.ipynb) with a shared wet delay and a slant ionosphere key per satellite |
| Estimate velocity from range rates | [Doppler](#2-velocity-from-doppler) with two clock bias keys, or `SingleDifferenceDopplerFactor` to eliminate clock drift |
| Combine receivers or estimate satellite corrections | [Differential positioning](#3-differential-positioning) using the choices below |

### Differential factor selection

First decide whether to provide raw observations with satellite correction keys or rover-minus-base measurements from a known base.
Then choose whether the graph needs a clock key, for example to link epochs or share a clock between code and phase.

| Input to each `add()` | Estimate the clock | Eliminate the clock |
| --- | --- | --- |
| Raw observation and a satellite correction key | [Differential](doc/DifferentialGnssFactors.ipynb) | [SatelliteDifference](doc/SatelliteDifferenceGnssFactors.ipynb) |
| Rover minus base, with the satellite correction already cancelled | [ReceiverDifference](doc/ReceiverDifferenceGnssFactors.ipynb) | [DoubleDifference](doc/DoubleDifferenceGnssFactors.ipynb) |

Append `PseudorangeFactor` or `CarrierPhaseFactor` to the chosen prefix.
For example, `DoubleDifferencePseudorangeFactor` takes one rover-minus-base code measurement per satellite.
The factor subtracts each target from the first satellite, so three calls to `add()` produce two correlated residuals.
With `ReceiverDifferencePseudorangeFactor`, the same three inputs produce three residuals and the graph estimates the receiver clock difference.

### Receiver variables and frames

Use the plain factor when the graph estimates antenna position or velocity directly.
Append `Arm` when the graph estimates the body pose and the antenna has a known offset.
The [GNSS factor architecture](doc/GnssArchitecture.md) explains the measurement models, derivatives and noise handling.

All raw GNSS factors accept receiver states in Earth-centered, Earth-fixed (ECEF) coordinates or a local navigation frame.
For local states, pass the fixed `Pose3` transform `ecef_T_nav` to the factor after its required arguments and before the optional robust estimator.
Omit the transform for ECEF states. The accessor `ecefTnav()` returns the optional transform.
Satellite positions and velocities, fixed base positions, and the nominal receiver position used to construct a `RangeRate` model always use ECEF.

| Receiver state | ECEF | Local navigation |
| --- | --- | --- |
| Antenna position | `PseudorangeFactor(p, c)` | `PseudorangeFactor(p, c, ecef_T_nav)` |
| Body pose | `PseudorangeFactorArm(x, c, arm)` | `PseudorangeFactorArm(x, c, arm, ecef_T_nav)` |
| Antenna velocity | `DopplerFactor(v, c0, c1, dt)` | `DopplerFactor(v, c0, c1, dt, ecef_T_nav)` |
| Body pose and velocity | `DopplerFactorArm(x, v, c0, c1, arm, dt)` | `DopplerFactorArm(x, v, c0, c1, arm, dt, ecef_T_nav)` |

An `Arm` factor uses a body pose (`Pose3`) to compute the antenna position $p = t + Rb$ in the receiver state frame.
Construct `gnss::LeverArm(b)` in C++ or `gtsam.gnss.LeverArm(b)` in Python and MATLAB with the body-frame offset $b$ in meters.
For a rotating body, use `LeverArm(b, omega)` with body-frame angular velocity in rad/s.
The same arm can serve [code and phase factors](doc/UndifferencedGnssFactors.ipynb) and [Doppler observations](doc/DopplerFactors.ipynb) in different frames at an epoch. Construct a new arm whenever the angular velocity changes.

To migrate a local-frame call, replace `LeverArm(b, omega, ecef_T_nav)` with `LeverArm(b, omega)` and pass `ecef_T_nav` to the factor as shown above.
Read the transform with `factor.ecefTnav()` and the antenna geometry with `factor.arm()`.
Doppler factors load the preceding local-frame archive versions and convert stored gradients to ECEF.
Upgrade readers before sharing newly written Doppler archives with other installations.
For unsupported older archive versions, rebuild saved graphs from the original observations.

(gnss-standalone)=
## 1. Standalone positioning

Both standalone and PPP factors use undifferenced observations from a single receiver.
The `Undifferenced` prefix identifies the PPP factors that estimate atmospheric delays explicitly.
Every factor in this table estimates receiver position in meters and receiver clock bias in **seconds**, given each satellite's ECEF position, clock bias in seconds, and observation in **meters**.
Their common geometric prediction is $P(p, b_r) = \rho(s, p) + c(b_r - b_s)$, where $\rho$ includes the first-order Sagnac correction, and each residual equals the prediction minus the measurement.

![Factor graphs for standalone pseudorange and carrier phase, with and without atmospheric delays.](doc/fgz/table-1-standalone-positioning.svg)

| Model | Pseudorange | Carrier phase |
| --- | --- | --- |
| [Standalone](doc/GnssFactors.ipynb) | `PseudorangeFactor` batches satellites at one epoch. | `CarrierPhaseFactor` batches phase rows with one ambiguity $N$ in **cycles** per signal. |
| [Undifferenced (PPP)](doc/UndifferencedGnssFactors.ipynb) | `UndifferencedPseudorangeFactor` batches rows with a shared zenith wet delay $Z$ and per-satellite ionosphere $I$. | `UndifferencedCarrierPhaseFactor` uses the same batch layout with $m_w Z-\mu I+\lambda N$. |

In PPP, code and phase share a zenith wet delay $Z$ and a satellite-specific slant ionospheric delay $I$ (both in meters), parameterized by a known wet mapping $m_w$, ionospheric coefficient $\mu$, and wavelength $\lambda$.
When $Z = I = 0$, the standalone and PPP factors produce identical residuals and Jacobians on their shared variables.
Both phase factors take measurements in meters and carry ambiguity derivative $\lambda$ (meters per cycle).
Migrating from the deprecated meter-valued standalone constructor therefore requires passing $\lambda$ after the satellite clock bias and dividing the old ambiguity estimate and standard deviation by $\lambda$.
The model `gnss.CarrierPhase` has named constructors that supply $\lambda$ for each signal, such as `gnss.CarrierPhase.WithGpsL1(satellite)` and `gnss.CarrierPhase.WithGlonassG1(channel, satellite)`.
For a real-data comparison of five single-receiver trajectory estimators on GPS measurements, see the [GNSS carrier-phase odometry example](../../python/gtsam/examples/gnss/GnssOdometryExample.ipynb).

### Receiver clock dynamics

[TwoStateClockFactorScalar](https://github.com/borglab/gtsam/blob/develop/gtsam/navigation/TwoStateClockFactor.h) links the receiver bias $b$ in seconds and drift $d$ in seconds per second across epochs. It predicts $b_k=b_{k-1}+\Delta t\,d_{k-1}$ and $d_k=d_{k-1}$, then weighs the two prediction errors jointly. Random changes in frequency affect the final drift and accumulate into the bias, so the process covariance contains a cross term $S_d\Delta t^2/2$.

Use the same bias keys in the code or carrier-phase factors and the clock transitions. Initialize the bias and drift states, add observations or priors that anchor them, and start a new clock segment after a receiver reset. Each transition uses its own elapsed time.

```cpp
graph.emplace_shared<gtsam::TwoStateClockFactorScalar>(
    previousBiasKey, previousDriftKey, currentBiasKey, currentDriftKey,
    deltaTime, biasSpectralDensity, driftSpectralDensity);
```

The spectral densities describe white frequency noise and random-walk frequency noise. Use `FromAllan` with the oscillator's fitted $h_0$ and $h_{-2}$ coefficients, or supply a two-dimensional noise model directly. `TwoStateClockFactor` provides the same transition for graphs that store each epoch's clock as a single `Vector2` in bias-then-drift order.

The [Standalone GNSS notebook](doc/GnssFactors.ipynb) shows how the clock factor estimates bias and drift through a gap in pseudorange observations.

(gnss-doppler)=
## 2. Velocity from Doppler

Two factor families (four classes including `Arm` variants) batch epoch observations to estimate receiver velocity in m/s.
For `DopplerFactor`, construct a `RangeRate` model from the satellite position, velocity, and clock drift together with the nominal receiver position, then pass it with the measured range rate $-\lambda D$ (m/s) and optional `sigma` to `DopplerFactor.add(...)`, where $D$ is the Doppler shift in Hz.
For `SingleDifferenceDopplerFactor`, pass the same per-satellite models, measured rates and sigmas to `add(...)`.
The factor subtracts each target from the first satellite to remove receiver drift and accounts for the shared reference noise.
Huber applies one weight to the whole epoch by default. For a separate weight per satellite, use the scalar reweighting scheme.

```python
estimator = gtsam.noiseModel.mEstimator
huber = estimator.Huber.Create(1.345, estimator.Base.ReweightScheme.Scalar)
factor = gtsam.SingleDifferenceDopplerFactor(velocity_key, huber)
for range_rate, measured, sigma in observations:
    factor.add(range_rate, measured, sigma)
```

See the [single-difference velocity example](../../python/gtsam/examples/gnss/SingleDifferenceDopplerExample.ipynb).

![Factor graphs for standalone and single-difference Doppler.](doc/fgz/table-2-velocity-from-doppler.svg)

| Model | Doppler | Clock treatment |
| --- | --- | --- |
| [Standalone](doc/DopplerFactors.ipynb) | `DopplerFactor` | Supply the clock keys in chronological order. The range-rate term is $c(b_k-b_{k-1})/\Delta t$. |
| [Single difference](doc/SingleDifferenceDopplerFactors.ipynb) | `SingleDifferenceDopplerFactor` | Eliminate receiver clock drift by satellite differencing. |

The `Arm` variants order keys as body pose, body velocity, and any clock keys, with pose and velocity expressed in the same frame.
The predicted antenna velocity is $v_o + R(\omega \times b)$ for body-origin velocity $v_o$, whereas omitting $\omega$ assumes zero rotational velocity.
For local states, the factor rotates the antenna velocity into ECEF once per evaluation. Translation has no effect on range rate.
`factor.epoch().model(i)` returns the original ECEF model, so you can reuse the observation in another frame.

```python
# Copy the observations from a local Doppler batch into an ECEF batch.
epoch = local_factor.epoch()
ecef_factor = gtsam.DopplerFactor(v, c0, c1, local_factor.dt())
for i in range(epoch.size()):
    ecef_factor.add(epoch.model(i), epoch.measured(i), epoch.sigma(i))
```

The new factor expects an ECEF velocity at key `v`. Pass the same robust estimator at construction if the original batch used one.

(gnss-differential)=
## 3. Differential positioning

Choose the prefix from the [differential factor selection table](#differential-factor-selection), then select the code or phase class below.
`Differential` and `SatelliteDifference` keep per-satellite corrections $\delta_s$ as explicit shared keys across receivers, while `ReceiverDifference` and `DoubleDifference` consume rover-minus-base single differences against a known base position to cancel those corrections directly.
When the receiver clock difference $\Delta b = b_r - b_B$ is estimated explicitly, it is stored in seconds and contributes $c\,\Delta b$ meters to the range prediction.

![Factor graphs for Double Difference, Receiver Difference, Satellite Difference and Differential positioning.](doc/fgz/table-3-differential-positioning.svg)

| Model | Pseudorange | Carrier phase | Satellite correction | Receiver clock |
| --- | --- | --- | --- | --- |
| [Double difference](doc/DoubleDifferenceGnssFactors.ipynb) | `DoubleDifferencePseudorangeFactor` | `DoubleDifferenceCarrierPhaseFactor` | Eliminated | Differenced out |
| [Receiver difference](doc/ReceiverDifferenceGnssFactors.ipynb) | `ReceiverDifferencePseudorangeFactor` | `ReceiverDifferenceCarrierPhaseFactor` | Eliminated | Estimated |
| [Satellite difference](doc/SatelliteDifferenceGnssFactors.ipynb) | `SatelliteDifferencePseudorangeFactor` | `SatelliteDifferenceCarrierPhaseFactor` | Estimated | Differenced out |
| [Differential](doc/DifferentialGnssFactors.ipynb) | `DifferentialPseudorangeFactor` | `DifferentialCarrierPhaseFactor` | Estimated | Estimated |

`Differential` and `SatelliteDifference` batch raw observations per receiver and epoch and subtract $\delta_s$ in meters.
This means base and rover factors share each satellite correction key and can link those corrections across epochs, as demonstrated in the [differential code example](../../python/gtsam/examples/gnss/DifferentialPseudorangeExample.ipynb).
Several satellites can also share one correction key to estimate a receiver bias, such as the offset between Galileo and GPS, as shown in the [receiver bias example](../../python/gtsam/examples/gnss/GnssBiasExample.ipynb).
`Differential` keeps each receiver clock explicit, whereas `SatelliteDifference` eliminates the receiver clock internally per observable.
Like `DoubleDifference`, it uses the first satellite as the reference.

The known-base rows batch single differences instead of raw observations.
Use `ReceiverDifference` when connecting clock differences across epochs or sharing a clock difference between code and phase, and use `DoubleDifference` when each observable should eliminate its own clock.
`DoubleDifference` subtracts each target from the first observation and models the [induced covariance](doc/SharedClockGnssFactors.ipynb).
Changing the reference preserves the information matrix under Gaussian noise or `Block` robust weighting.

**Satellite outliers.** If you supply Huber or Cauchy with its default `Block` setting, `DoubleDifference` and `SatelliteDifference` apply one weight to the entire batch. One bad satellite can downweight all the others.
`Scalar` gives each satellite its own weight, as an explicit clock in `ReceiverDifference` or `Differential` does. See [clock elimination](doc/GnssArchitecture.md#gnss-clock-elimination).

For `DoubleDifference` and `SatelliteDifference`, check `factor.epoch().size() >= 2` before adding the factor to the graph.
A single satellite gives zero residual rows (`dim() == 0`).

Every carrier-phase family estimates one ambiguity in cycles per signal or tracking arc.
For known-base factors, those ambiguities represent between-receiver differences, and `DoubleDifference` contributes $\lambda_{\mathrm{ref}} N_{\mathrm{ref}} - \lambda_{\mathrm{target}} N_{\mathrm{target}}$ per target row.
For integer ambiguity resolution and complete multi-epoch graphs, see [AmbiguityGraph](doc/AmbiguityGraph.ipynb), the [RTK and PPP example](../../python/gtsam/examples/gnss/RtkAndPppExample.ipynb), the [multi-epoch ambiguity tracking example](../../python/gtsam/examples/gnss/GnssAmbiguityTrackingExample.ipynb) (comparing all four Table 3 families with temporal links and a cycle slip), and the [GNSS hybrid ambiguity example](../../python/gtsam/examples/gnss/GnssHybridAmbiguityExample.ipynb).

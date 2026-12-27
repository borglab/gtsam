(gnss)=
# GNSS

The `gnss` module supports satellite positioning, velocity estimation and ambiguity resolution.
The [GNSS examples](../../python/gtsam/examples/gnss/GnssExamples.md) show how to use real data and [simulated satellite observations](doc/GnssScenarioRunner.ipynb).

C++ headers live under `gtsam/gnss/`, including `<gtsam/gnss/GPSFactor.h>` and `<gtsam/gnss/PseudorangeFactor.h>`. The [clock process factors](../navigation/TwoStateClockFactor.h) remain in `gtsam/navigation/`.

Use [GPSFactor](doc/GPSFactor.ipynb) when a receiver supplies a position fix directly.
For raw GNSS observations, GTSAM provides 14 factor families (28 classes including `Arm` variants), and the [GNSS factor architecture](doc/GnssArchitecture.md) documents their underlying measurement models, antenna coordinates, and noise handling.
Select a table based on the estimated state and available data.
Select a row by which shared nuisance terms are eliminated, and select a column by the observable.

All raw GNSS factors accept receiver states in Earth-centered, Earth-fixed (ECEF) coordinates or a local navigation frame.
For local states, pass the fixed `Pose3` transform `ecef_T_nav` to the factor after its required arguments and before any clock elimination mode or robust estimator.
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
Rebuild saved graphs from the original observations when upgrading from an older Boost archive version of a changed factor.

(gnss-standalone)=
## 1. Standalone positioning

Four factor families (eight classes including `Arm` variants) process observations from a single receiver for independent positioning and precise point positioning (PPP).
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
Weighted projection removes receiver drift by default. Select `ClockElimination::DoubleDifference` to difference against the first satellite.
Huber applies one weight to the whole epoch by default. For a separate weight per satellite, use the scalar reweighting scheme with projection.

```python
estimator = gtsam.noiseModel.mEstimator
huber = estimator.Huber.Create(1.345, estimator.Base.ReweightScheme.Scalar)
factor = gtsam.SingleDifferenceDopplerFactor(velocity_key, gtsam.ClockElimination.Projection, huber)
for range_rate, measured, sigma in observations:
    factor.add(range_rate, measured, sigma)
```

See the [single-difference velocity example](../../python/gtsam/examples/gnss/SingleDifferenceDopplerExample.ipynb).

![Factor graphs for standalone and single-difference Doppler.](doc/fgz/table-2-velocity-from-doppler.svg)

| Model | Doppler | Clock treatment |
| --- | --- | --- |
| [Standalone](doc/DopplerFactors.ipynb) | `DopplerFactor` | Supply the clock keys in chronological order. The range-rate term is $c(b_k-b_{k-1})/\Delta t$. |
| [Single difference](doc/SingleDifferenceDopplerFactors.ipynb) | `SingleDifferenceDopplerFactor` | Eliminate receiver clock drift by projection or satellite differencing. |

The `Arm` variants order keys as body pose, body velocity, and any clock keys, with pose and velocity expressed in the same frame.
The predicted antenna velocity is $v_o + R(\omega \times b)$ for body-origin velocity $v_o$, whereas omitting $\omega$ assumes zero rotational velocity.
Under `ecef_T_nav`, only the rotation affects the range rate.

(gnss-differential)=
## 3. Differential positioning

Eight factor families (16 classes including `Arm` variants) cover all four combinations of estimating or eliminating satellite corrections and receiver clocks.
`Differential` and `SatelliteDifference` keep per-satellite corrections $\delta_s$ as explicit shared keys across receivers, while `ReceiverDifference` and `DoubleDifference` consume rover-minus-base single differences against a known base position to cancel those corrections directly.
When the receiver clock difference $\Delta b = b_r - b_B$ is estimated explicitly, it is stored in seconds and contributes $c\,\Delta b$ meters to the range prediction.

![Factor graphs for Double Difference, Receiver Difference, Satellite Difference and Differential positioning.](doc/fgz/table-3-differential-positioning.svg)

| Model | Pseudorange | Carrier phase | Satellite correction | Receiver clock |
| --- | --- | --- | --- | --- |
| [Double difference](doc/DoubleDifferenceGnssFactors.ipynb) | `DoubleDifferencePseudorangeFactor` | `DoubleDifferenceCarrierPhaseFactor` | Eliminated | Differenced out or projected out |
| [Receiver difference](doc/ReceiverDifferenceGnssFactors.ipynb) | `ReceiverDifferencePseudorangeFactor` | `ReceiverDifferenceCarrierPhaseFactor` | Eliminated | Estimated |
| [Satellite difference](doc/SatelliteDifferenceGnssFactors.ipynb) | `SatelliteDifferencePseudorangeFactor` | `SatelliteDifferenceCarrierPhaseFactor` | Estimated | Differenced out or projected out |
| [Differential](doc/DifferentialGnssFactors.ipynb) | `DifferentialPseudorangeFactor` | `DifferentialCarrierPhaseFactor` | Estimated | Estimated |

`Differential` and `SatelliteDifference` batch raw observations per receiver and epoch and subtract $\delta_s$ in meters.
This means base and rover factors share each satellite correction key and can link those corrections across epochs, as demonstrated in the [differential code example](../../python/gtsam/examples/gnss/DifferentialPseudorangeExample.ipynb).
Several satellites can also share one correction key to estimate a receiver bias, such as the offset between Galileo and GPS, as shown in the [receiver bias example](../../python/gtsam/examples/gnss/GnssBiasExample.ipynb).
`Differential` keeps each receiver clock explicit, whereas `SatelliteDifference` eliminates the receiver clock internally per observable.
Like `DoubleDifference`, it defaults to reference differencing (row 0 as reference), with weighted clock projection selectable via `ClockElimination`.

The known-base rows batch single differences instead of raw observations.
Use `ReceiverDifference` when connecting clock differences across epochs or sharing a clock difference between code and phase, and use `DoubleDifference` when each observable should eliminate its own clock.
By default, `DoubleDifference` subtracts each target from the first observation and models the induced covariance; alternatively, [weighted clock projection](doc/ClockProjectionGnssFactors.ipynb) requires no reference satellite.
Both modes yield the same information matrix under Gaussian noise or `Block` robust weighting.

**Satellite outliers.** If you supply Huber or Cauchy with its default `Block` setting, `DoubleDifference` and `SatelliteDifference` apply one weight to the entire batch. One bad satellite can downweight all the others.
`Scalar` gives each satellite its own weight, as an explicit clock in `ReceiverDifference` or `Differential` does. See [clock elimination](doc/GnssArchitecture.md#gnss-clock-elimination).

For `DoubleDifference` and `SatelliteDifference`, check `factor.epoch().size() >= 2` before adding the factor to the graph.
A single satellite gives zero residuals in reference mode (`dim() == 0`). Projection retains one row but removes all its information.

Every carrier-phase family estimates one ambiguity in cycles per signal or tracking arc.
For known-base factors, those ambiguities represent between-receiver differences, and `DoubleDifference` contributes $\lambda_{\mathrm{ref}} N_{\mathrm{ref}} - \lambda_{\mathrm{target}} N_{\mathrm{target}}$ per target row.
For integer ambiguity resolution and complete multi-epoch graphs, see [AmbiguityGraph](doc/AmbiguityGraph.ipynb), the [RTK and PPP example](../../python/gtsam/examples/gnss/RtkAndPppExample.ipynb), the [multi-epoch ambiguity tracking example](../../python/gtsam/examples/gnss/GnssAmbiguityTrackingExample.ipynb) (comparing all four Table 3 families with temporal links and a cycle slip), and the [GNSS hybrid ambiguity example](../../python/gtsam/examples/gnss/GnssHybridAmbiguityExample.ipynb).

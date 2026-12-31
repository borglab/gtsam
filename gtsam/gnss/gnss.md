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
| Combine code and phase across bands, estimate shared signal biases or supply a joint covariance | [Joint satellite observations](#joint-satellite-observations) with `GnssObservationFactor` |
| Estimate velocity from range rates | [Doppler](#2-velocity-from-doppler) with two clock bias keys, or `SingleDifferenceDopplerFactor` to eliminate clock drift |
| Estimate position from range rates | [Doppler position factors](#4-position-from-doppler) for satellites in low Earth orbit and transmitters on the ground |
| Combine receivers or estimate satellite corrections | [Differential positioning](#3-differential-positioning) using the choices below |

**Build each batch before using it.** The constructor and all calls to `add()` form one construction step.
Once the observations are in place, treat the factor as immutable. Finish construction before sharing it, adding it to a graph, evaluating it or linearizing it.
Every [clone](#active-weights-and-original-observations) is already complete. To change the observations, construct a new factor.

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
| Antenna position and velocity | `DopplerPositionFactor(p, v, d)` | `DopplerPositionFactor(p, v, d, ecef_T_nav)` |

An `Arm` factor uses a body pose (`Pose3`) to compute the antenna position $p = t + Rb$ in the receiver state frame.
Construct `gnss::LeverArm(b)` in C++ or `gtsam.gnss.LeverArm(b)` in Python and MATLAB with the body-frame offset $b$ in meters.
In Python, you can also pass the offset itself, such as `[0.5, 0.0, 1.2]`. Doppler factors then assume that the body doesn't rotate.
For a rotating body, use `LeverArm(b, omega)` with body-frame angular velocity in rad/s.
The same arm can serve [code and phase factors](doc/UndifferencedGnssFactors.ipynb) and [Doppler observations](doc/DopplerFactors.ipynb) in different frames at an epoch. Construct a new arm whenever the angular velocity changes.

To migrate a local-frame call, replace `LeverArm(b, omega, ecef_T_nav)` with `LeverArm(b, omega)` and pass `ecef_T_nav` to the factor as shown above.
Read the transform with `factor.ecefTnav()` and the antenna geometry with `factor.arm()`.
The raw GNSS factors no longer have the `evaluateError` method of GTSAM 4.3.0. Collect the variables in a `Values` object and call `unwhitenedError(values)` instead.
GNSS measurement factors read only the [current archive format](doc/GnssArchitecture.md#saved-batches).
Keep the original observations so you can rebuild a graph if a Boost archive or Python pickle uses an older format.

See [Inspecting a batch](#inspecting-a-batch) for examples of reweighting and looking up the keys of an observation.

(gnss-corrections)=
### Corrections to apply first

The factors model the geometric range on a rotating Earth, clocks and ambiguities.
The PPP factors model the ionosphere and wet troposphere. The joint observation factor can estimate either delay or both.
No factor models the other effects in this table, so correct the input first if your application needs it.

| Effect | Size | What to correct |
| --- | --- | --- |
| [Ionosphere](https://gssc.esa.int/navipedia/index.php/Ionospheric_Delay), unless estimated in the graph | Up to tens of meters | Code and phase, with opposite signs |
| [Relativity in eccentric orbits](https://gssc.esa.int/navipedia/index.php/Relativistic_Clock_Correction) | 14 m at an eccentricity of 0.02 (GPS), 65 m at 0.075 (QZSS) | Satellite clock bias, except for GLONASS, whose navigation message includes it |
| [Hydrostatic troposphere](https://gssc.esa.int/navipedia/index.php/Tropospheric_Delay) | 2.3 m at the zenith, 13 m at an elevation of 10° | Code and phase |
| [Instrumental delay](https://gssc.esa.int/navipedia/index.php/Instrumental_Delay) of the satellite | Up to several meters | Satellite clock bias, for code on a single frequency |
| [Satellite antenna offset](https://gssc.esa.int/navipedia/index.php/Satellite_Antenna_Phase_Centre) | About 1 to 3 m | Precise orbits, which refer to the center of mass |
| [Wet troposphere](https://gssc.esa.int/navipedia/index.php/Tropospheric_Delay), unless estimated in the graph | Up to 40 cm at the zenith | Code and phase |
| [Solid Earth tides](https://gssc.esa.int/navipedia/index.php/Solid_Tides) | Up to 30 cm | Code and phase, or the position estimated at each epoch |
| [Phase wind-up](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Wind-up_Effect) | One cycle per turn of an antenna | Phase |
| [Receiver antenna](https://gssc.esa.int/navipedia/index.php/Receiver_Antenna_Phase_Centre) | Centimeters | Lever arm, or code and phase |
| [Gravitational delay](https://gssc.esa.int/navipedia/index.php/Relativistic_Path_Range_Effect) | Less than 2 cm | Code and phase |

Differences to a nearby base station cancel most of them, but not the effect of two different antennas.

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

### Joint satellite observations

Use [`GnssObservationFactor`](GnssObservationFactor.h) for one satellite at one epoch.
Add the available rows in any order and skip missing observations.
The following example uses L1 as the receiver code reference and estimates an L2 code bias in meters.
Reuse the bias key across satellites and epochs while the receiver calibration is stable.

```python
import gtsam
import numpy as np

l1, l2 = 1575.42e6, 1227.60e6  # Hz
satellite = np.array([15600000., 7540000., 20140000.])
position, clock, ionosphere, l2_bias, ambiguity = range(5)
factor = gtsam.GnssObservationFactor(position, clock, satellite, 1.2e-5)
factor.setIonosphere(ionosphere, l1)
factor.addPseudorange(l1, 22000004., 1.0)
factor.addPseudorange(l2, 22000000.1, 1.5, l2_bias)
factor.addCarrierPhase(l2, ambiguity, 22000024., 0.02)
assert factor.dim() == 3
assert list(factor.observationKeys(1)) == [l2_bias]
```

Measurements and standard deviations are in meters. Multiply raw carrier cycles by the wavelength before adding them.
The ambiguity variable is in cycles. Give each satellite and signal a distinct ambiguity key and replace only the affected key after a cycle slip.
To use a body pose, construct `GnssObservationFactorArm(pose, clock, satellite, satellite_clock, arm)` with a `gnss.LeverArm`.

Configure shared states before adding measurements. The slant ionosphere scales by $(f_\mathrm{ref}/f)^2$ with positive sign for code and negative sign for phase.
`setTroposphere(key, wetMapping)` adds the mapped wet delay in meters and `setInterSystemBias(key)` adds a clock offset in seconds.
`setSatelliteCorrection(key)` subtracts a range correction in meters, following `DifferentialPseudorangeFactor`.
Apply each correction once. Supply priors or temporal constraints when observations alone cannot distinguish the clock, delays and biases.

Use `addBias(row, key, coefficient)` to add another scalar term to a zero-based row.
To model correlations, replace independent row weighting on the finished factor with
`factor.cloneWithNewNoiseModel(gtsam.noiseModel.Gaussian.Covariance(R))`, where `R` is in row order and square meters.
Add the returned copy to the graph.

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

(gnss-doppler-position)=
## 4. Position from Doppler

Doppler shifts of satellites in low Earth orbit or of transmitters on the ground can locate a receiver, because they depend on its position.
The Doppler position factors take transmitters with a known position, velocity and clock drift, and connect to both the receiver position and its velocity.

![Factor graphs for standalone and single-difference Doppler with an unknown position.](doc/fgz/table-4-position-from-doppler.svg)

| Model | Doppler | Clock treatment |
| --- | --- | --- |
| Standalone | `DopplerPositionFactor` | Supply a key for the receiver clock drift in s/s, as in `TwoStateClockFactorScalar`. |
| Single difference (FDOA) | `SingleDifferenceDopplerPositionFactor` | Eliminate receiver clock drift by differencing transmitters. |

```python
satellite = gtsam.gnss.TransmitterRangeRate(position, velocity, clock_drift)
factor = gtsam.DopplerPositionFactor(position_key, velocity_key, drift_key)
factor.add(satellite, -wavelength * doppler, sigma)
```

For GNSS satellites, `DopplerFactor` remains the better choice. At their distance, a meter of receiver position changes the range rate by only 0.15 mm/s, compared with up to 13 mm/s for a satellite in low Earth orbit.

See the [guide](doc/DopplerPositionFactors.ipynb) and the [Iridium example](../../python/gtsam/examples/gnss/IridiumDopplerExample.ipynb), which locates a receiver from recorded Doppler shifts.

## Inspecting a batch

### Active weights and original observations

The original factor follows the GTSAM convention of const access after construction. Graph insertion and evaluation do not enforce that convention.
A graph can share the same object with your code. An additional `add()` through any alias can change its keys, residual dimension and noise model, invalidating an optimizer’s variable index or cached linearization.

Clones enforce the rule. Both `clone()` and `cloneWithNewNoiseModel()` return completed factors, including when called on an empty batch.
Calling `add()` on a clone raises `std::logic_error` in C++, `RuntimeError` in Python or an error in MATLAB. You can still evaluate, linearize, clone or reweight it.
A plain clone compares equal to its source. Reweighting changes the active model on the new copy only.

Use `factor.noiseModel()` and `factor.robust()` to inspect the active weights.
The epoch retains each input standard deviation and the estimator selected at construction.

This Python example replaces Huber weighting with unit noise. When another observation arrives, it builds a new batch using the original estimator and sigmas.

```python
import gtsam
import numpy as np

huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
phase = gtsam.CarrierPhaseFactor(0, 1, huber)
sat = np.array([0., 0., 10.])
model = gtsam.gnss.CarrierPhase(0.25, sat, 0.)
phase.add(2, model, 10., 0.02)
phase.add(3, gtsam.gnss.CarrierPhase(0.25, 2 * sat, 0.), 20., 0.03)
graph = gtsam.NonlinearFactorGraph()
graph.add(phase)

snapshot = phase.clone()
assert snapshot.equals(phase, 1e-12)
unit = phase.cloneWithNewNoiseModel(gtsam.noiseModel.Unit.Create(2))
epoch = unit.epoch()
assert unit.robust() is None and epoch.robust() is huber

# A new observation calls for a new factor. Both clones are complete.
extended = gtsam.CarrierPhaseFactor(0, 1, epoch.robust())
for i in range(epoch.size()):
    extended.add(*unit.observationKeys(i), epoch.model(i),
                 epoch.measured(i), epoch.sigma(i))
extended.add(2, model, 10.1, 0.02)
assert extended.dim() == 3 and phase.dim() == 2
```

Omit the estimator argument for Gaussian weighting. To keep unit weights, replace the model after building the extended batch using `Unit.Create(extended.dim())`.
Reuse the same constructor keys, frame, lever arm and time interval whenever they apply.

### Keys for each observation

`factor.keys()` lists each graph variable once. `factor.observationKeys(i)` returns a copy of the keys passed to the corresponding `add()`, in argument order.
For joint satellite observations, it returns the row’s ambiguity and bias keys in graph key order. Shared states such as ionosphere are available through `keys()`.
C++ returns a `KeyVector`, Python a list and MATLAB a `gtsam.KeyVector`. All three exclude shared keys such as position, clock and wet delay.
Use the same zero-based index as `epoch().model(i)` in all three languages.
An index at or beyond `epoch().size()` raises `std::out_of_range` in C++ or `IndexError` in Python.

| Observation | Code | Carrier phase |
| --- | --- | --- |
| Standalone or known base | `[]` | `[ambiguity]` |
| Undifferenced (PPP) | `[ionosphere]` | `[ionosphere, ambiguity]` |
| Explicit satellite correction | `[correction]` | `[correction, ambiguity]` |

Doppler always returns an empty vector. When differencing satellites, observation zero is the reference even before any targets arrive.
Double-difference carrier phase requires a distinct reference ambiguity. The examples use key 2 for the reference and repeat key 3 for two synthetic target observations. The factor has three observations, two residuals and three graph keys including the receiver.

**C++**

```cpp
#include <gtsam/gnss/CarrierPhaseFactor.h>

int main() {
  gtsam::DoubleDifferenceCarrierPhaseFactor batch(0);
  const gtsam::Point3 base(0, 0, 0), sat(0, 0, 10);
  const gtsam::gnss::DifferencedCarrierPhase model(0.25, base, sat, sat);
  for (gtsam::Key key : {2, 3, 3}) batch.add(key, model, 0.0, 0.02);
  const gtsam::KeyVector reference = batch.observationKeys(0);  // {2}
  const auto target = batch.observationKeys(1);                // {3}
  return reference != target && target == batch.observationKeys(2) ? 0 : 1;
}
```

**Python**

```python
import gtsam
import numpy as np

batch = gtsam.DoubleDifferenceCarrierPhaseFactor(0)
sat = np.array([0., 0., 10.])
model = gtsam.gnss.DifferencedCarrierPhase(0.25, np.zeros(3), sat, sat)
for key in (2, 3, 3):
    batch.add(key, model, 0., 0.02)
assert [batch.observationKeys(i) for i in range(3)] == [[2], [3], [3]]
```

**MATLAB**

```matlab
batch = gtsam.DoubleDifferenceCarrierPhaseFactor(0);
sat = [0; 0; 10];
model = gtsam.gnss.DifferencedCarrierPhase(0.25, zeros(3, 1), sat, sat);
for key = [2, 3, 3]
    batch.add(key, model, 0, 0.02);
end
reference = batch.observationKeys(0);
assert(reference.at(0) == 2);
assert(batch.observationKeys(1).at(0) == 3 && batch.observationKeys(2).at(0) == 3);
```

(gnss-solver-settings)=
## Solver settings

Clock biases are in seconds, so a change of one microsecond moves a range by 300 m.
Solver defaults that suit meters and radians are therefore too coarse for clocks.

### Robust weights in iSAM2

iSAM2 updates a robust weight only when it relinearizes a variable of the factor.
This happens once the variable has changed by more than `relinearizeThreshold`, which defaults to 0.1 in the unit of each variable.
A clock would have to change by 0.1 s, so the weights keep reflecting the initial estimate.
Set a threshold below the measurement noise for each type of variable instead:

```python
import gtsam
import numpy as np
from gtsam import gnss

thresholds = gtsam.ISAM2ThresholdMap()
for symbol, threshold in {
    "x": [1e-3, 1e-3, 1e-3],     # position (m)
    "b": [1e-3 / gnss.C_LIGHT],  # clock bias (s), equal to 1 mm
    "d": [1e-3 / gnss.C_LIGHT],  # clock drift (s/s), equal to 1 mm/s
    "n": [5e-3],                 # ambiguity (cycles), about 1 mm for GPS L1
}.items():
    thresholds.insert((symbol, np.array(threshold)))

params = gtsam.ISAM2Params()
params.setRelinearizeThreshold(thresholds)
params.relinearizeSkip = 1
isam = gtsam.ISAM2(params)
```

The map needs an entry for every symbol in the graph.
These values suit carrier phase. For code alone, 1 cm and `0.01 / gnss.C_LIGHT` are small enough.
Without robust weights the default works for clocks and ambiguities, because the measurements depend on them linearly.

### Past epochs in iSAM2

`calculateEstimate()` only passes on changes of at least `wildfireThreshold`, which defaults to 0.001 in the unit of each variable.
A clock bias hardly ever changes by a millisecond, so past epochs can keep old values, and that includes their positions.
In simulations with pseudoranges, past positions were off by up to 3 m, whereas the newest epoch was exact.
Read past epochs with `calculateBestEstimate()` instead.
For an `IncrementalFixedLagSmoother`, call `smoother.getISAM2().calculateBestEstimate()`.

### Clock priors for Doppler alone

`DopplerFactor` determines changes of the clock bias but not the bias itself.
In a graph without code or carrier phase, the prior on the first bias does not influence the velocity, so give it a small standard deviation such as 1 ns.
With 10 µs or more, Cholesky factorization can reject the clock as undetermined.
All optimizers then throw an exception.
The default damping of Levenberg-Marquardt does not prevent this, because it has almost no effect on a variable in seconds.
If the prior has to stay weak, use `params.setDiagonalDamping(True)`, which scales the damping to each variable.
The same happens in a graph with code if Doppler connects some epochs without code only to each other.
`SingleDifferenceDopplerFactor` needs no clock.

### Graduated non-convexity

`GncOptimizer` weights whole factors, so a single bad satellite can remove a complete batch.
Add one factor per observation to judge each satellite separately.

### Batches for several frequency bands

For single-observable batches, use one carrier-phase factor per epoch and frequency band.
For joint observations, group the bands of each satellite in its own factor.
A batch connects all of its ambiguities during elimination, so a single batch over many signals makes the linear system denser.
With 60 signals in three bands, separate factors reduced the time to optimize a 200-epoch graph by about a third.
Codes and range rates have no ambiguities and fit in one batch.

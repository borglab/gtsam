# GNSS factor architecture

[The three GNSS tables](../../navigation.md#gnss) organize the public factors by what a receiver observes and which quantities the graph estimates. This page follows those choices into the C++ code. Start with [GPS factors](../GPSFactor.ipynb) if your receiver already supplies a position fix.

## Reading a factor name

Consider `UndifferencedCarrierPhaseFactorArm`. It uses a body pose to predict one satellite's carrier phase in a precise point positioning (PPP) graph. Four choices determine the measurement equation and its keys.

| Choice | What it determines | Example |
| --- | --- | --- |
| Table | Which geometry is known and which receiver state is estimated | Table 1 estimates position without a known base station in the factor. |
| Row | Which shared errors the graph estimates | `Undifferenced` includes receiver clock, wet delay and slant ionospheric delay. |
| Column | What was measured and how it enters the prediction | `CarrierPhase` reverses the ionospheric sign and adds an ambiguity key. |
| Antenna | How the receiver state determines the antenna position | `Arm` uses a `Pose3` and a fixed body-frame offset. |

Batching is a separate choice. A batch can evaluate several observations together when their keys and noise structure permit it. For example, six standalone code observations can share two keys, while six phase observations generally need six distinct ambiguities.

## From graph keys to a residual

The standalone, differential and PPP rows of Table 1 share a range prediction. [`gnss::Pseudorange`](../../GnssGeometry.h) stores satellite position and clock bias. Given the antenna position $p$ in Earth-centered, Earth-fixed (ECEF) coordinates and receiver clock bias $dt_r$, it predicts

$$
g(p,dt_r) = \rho(p) + c(dt_r - dt_s).
$$

Here $\rho$ includes the Sagnac correction for Earth's rotation. Both clock biases are in seconds, so the derivative with respect to $dt_r$ is the speed of light $c$. Both observations, code $P$ and phase $L$, are supplied in meters. Convert phase measurements in cycles to meters before constructing the factor.

The [measurement models](../../GnssMeasurementFactor.h) compute prediction minus observation. Each row below gives the graph variables after the receiver key, in argument order.

| Model | Remaining variables | Unwhitened residual in meters |
| --- | --- | --- |
| `Standalone<Pseudorange>` | $dt_r$ | $g-P$ |
| `Standalone<CarrierPhase>` | $dt_r,A$ | $g+A-L$ |
| `Differential<Pseudorange>` | $dt_r,\delta_s$ | $g-\delta_s-P$ |
| `Undifferenced<Pseudorange>` | $dt_r,Z,I$ | $g+m_w Z+\mu I-P$ |
| `Undifferenced<CarrierPhase>` | $dt_r,Z,I,N$ | $g+m_w Z-\mu I+\lambda N-L$ |

In differential code, a base and rover can share the same satellite correction $\delta_s$ in meters. Each receiver has its own position and clock. The correction derivative is $-1$.

At one epoch, satellites can share the receiver state, clock and zenith wet delay $Z$. Paired code and phase observations for a satellite can also share its slant ionospheric delay $I$. Both delays are in meters. The wet mapping $m_w$, positive ionospheric coefficient $\mu$ and wavelength $\lambda$ in meters per cycle are fixed inputs.

**The ambiguity key changes units between rows.** Standalone phase estimates $A$ in meters, with derivative $1$. PPP phase estimates $N$ in cycles, with derivative $\lambda$. A continuous tracking arc can reuse its phase ambiguity key until a cycle slip. With $Z=I=0$ and $A=\lambda N$, the two phase models give the same residual and receiver Jacobian.

## How the C++ pieces fit together

The concrete factors in [PseudorangeFactor.h](../../PseudorangeFactor.h), [CarrierPhaseFactor.h](../../CarrierPhaseFactor.h) and [DopplerFactor.h](../../DopplerFactor.h) expose the constructors used in C++, Python and MATLAB.

- **The factor owns the observations.** A scalar or joint factor stores one `Model::Measurement`. An independent batch stores a vector of these records.
- **The geometry predicts the observable.** Its constructor takes fixed geometry or precomputed coefficients. Its call operator takes physical quantities and optionally returns their Jacobians.
- **The row model forms the residual.** `Model::residual` receives the stored observation by const reference. It uses the geometry prediction, applies the row's corrections or differences, and subtracts the observed value.

For example, `Standalone<Pseudorange>` uses the same residual for one satellite and for a row in a batch. Changing the measured code changes the residual while the predicted range stays fixed.

| Public factor | Model | Factor template |
| --- | --- | --- |
| `PseudorangeFactor` | `Standalone<Pseudorange>` | `BatchedMeasurementFactor` |
| `CarrierPhaseFactor` | `Standalone<CarrierPhase>` | `MeasurementFactor` |
| `UndifferencedPseudorangeFactor` | `Undifferenced<Pseudorange>` | `MeasurementFactor` |
| `UndifferencedCarrierPhaseFactor` | `Undifferenced<CarrierPhase>` | `MeasurementFactor` |
| `DifferentialPseudorangeFactor` | `Differential<Pseudorange>` | `MeasurementFactor` |
| `DopplerFactor` | `Standalone<Doppler>` | `BatchedMeasurementFactor` |
| `SingleDifferenceDopplerFactor` | `SingleDifference<Doppler>` | `BatchedMeasurementFactor` |
| `DoubleDifferencePseudorangeFactor` | `DoubleDifference<Pseudorange>` | `JointMeasurementFactor` |
| `DoubleDifferenceCarrierPhaseFactor` | `DoubleDifference<CarrierPhase>` | `MeasurementFactor` |

Each entry has a corresponding `Arm` class. Range observations use `PointReceiver` or `PoseReceiver`. Doppler observations use `VelocityReceiver` or `PoseVelocityReceiver`. For example, the immediate base of `UndifferencedCarrierPhaseFactorArm` is

```cpp
using Base = gtsam::gnss::MeasurementFactor<
    gtsam::gnss::Undifferenced<gtsam::gnss::CarrierPhase>,
    gtsam::gnss::PoseReceiver>;
```

For a scalar observation, the receiver supplies the first key type. The model supplies the remaining types as `Model::Variables`. The factor expands this tuple into a typed `NoiseModelFactorT`. During evaluation it converts the receiver state to an antenna position, passes the stored record and the estimated quantities to `Model::residual` and forwards the requested Jacobians. For a scalar Gaussian observation, the noise model whitens the residual and its derivatives by dividing them by the standard deviation.

### Antenna coordinates and the chain rule

A `PointReceiver` reads $p$ directly from a `Point3` key. A `PoseReceiver` applies the body pose to the fixed body-frame lever arm $b$. For a local navigation frame, the antenna position is

$$
p_E = T_{EN}\bigl(T_{NB}(b)\bigr).
$$

The body pose $T_{NB}$ is the graph variable. The lever arm $b$ locates the antenna on the body. The optional `ecef_T_nav` is the fixed frame transform $T_{EN}$ that places the local navigation frame in ECEF. An ECEF pose needs only the lever arm.

For range observations, only the first Jacobian block changes with the receiver representation. The model returns a $1\times3$ antenna derivative $H_p$. For a pose key the factor multiplies it by the $3\times6$ antenna derivative to obtain $H_T=H_p\,\partial p_E/\partial T_{NB}$. The clock, atmosphere and ambiguity derivatives pass through unchanged.

For [Doppler](DopplerFactors.ipynb), a `VelocityReceiver` reads ECEF velocity directly. A `PoseVelocityReceiver` takes two keys, body pose and linear velocity. Given a fixed body angular velocity $\omega$, the antenna velocity is

$$
v_E = R_{EN}\bigl(v_N + R_{NB}(\omega \times b)\bigr).
$$

Only rotations enter this expression. The pose Jacobian has three zero translation columns. The velocity Jacobian projects the ECEF derivative through $R_{EN}$, which is the identity for an ECEF state.

### A numerical example

Place the body origin at ECEF $(6378136,0,0)$ meters with identity rotation and a one-meter lever arm along the body $x$ axis. The antenna is at $(6378137,0,0)$. A satellite on that same axis at $(26578137,0,0)$ is exactly $20200000$ meters away. The Sagnac term and both clock biases are zero in this example.

```cpp
#include <gtsam/navigation/CarrierPhaseFactor.h>

using namespace gtsam;

const Pose3 body(Rot3(), Point3(6378136, 0, 0));
const Point3 satellite(26578137, 0, 0), leverArm(1, 0, 0);
const UndifferencedCarrierPhaseFactorArm phase(
    0, 1, 2, 3, 4,  // pose, clock, wet, ionosphere, ambiguity
    20199998.5, satellite, leverArm,
    1.0, 1.0, 0.19);  // wet mapping, ionosphere coefficient, wavelength
const Vector residual = phase.evaluateError(body, 0.0, 0.1, 3.0, 10.0);
```

The atmosphere contributes $0.1-3.0=-2.9$ meters. Ten cycles add $0.19\times10=1.9$ meters. The prediction is $20199999$ meters, so the residual is **$+0.5$ meters**. Replacing the pose and arm with the antenna point gives the same residual. See the [PPP notebook](UndifferencedGnssFactors.ipynb) for both receiver representations.

## Choosing how to weight observations

The three factor templates correspond to the noise structure. A scalar observation can use `MeasurementFactor`. For several rows, the choice depends on whether the observations share noise.

### Independent rows

[`BatchedMeasurementFactor`](../../GnssBatchedMeasurementFactor.h) stores a vector of records. Each record has its own standard deviation $\sigma_i$. The leading keys come from `Receiver::States`. `Model::Clocks` appends the clock keys. The model computes the shared clock input and its contribution to the residual Jacobians once per epoch.

| Record | Clock keys in seconds | Receiver clock term |
| --- | --- | --- |
| `PseudorangeMeasurement` | Current bias | $c\,dt_r$ in meters |
| `DopplerMeasurement` | Previous and current biases | $c(dt_k-dt_{k-1})/\Delta t$ in meters per second |
| `SingleDifferenceDopplerMeasurement` | None | Cancels in target minus reference |

The batch computes receiver clock drift $(dt_k-dt_{k-1})/\Delta t$ in seconds per second once per epoch. Each `DopplerMeasurement` stores the observed range rate, its standard deviation and fixed coefficients. `Standalone<Doppler>` passes those coefficients to `gnss::Doppler`, which predicts range rate from velocity and drift. The batch maps the drift derivative $c$ to the two bias derivatives $-c/\Delta t$ and $c/\Delta t$.

Doppler records convert a frequency $f_D$ in hertz to $-\lambda f_D$ in meters per second and fix the line of sight at the supplied receiver position. [Single-difference Doppler](SingleDifferenceDopplerFactors.ipynb) subtracts the reference range rate after converting each satellite's observation. The batch treats pairs independently, even when they reuse a reference.

- `evaluateError` returns the unwhitened residuals in insertion order, with optional Jacobian blocks.
- `error` uses `batchedError` to accumulate losses without allocating a residual vector. With Gaussian noise the cost is $\tfrac12\sum_i(e_i/\sigma_i)^2$.
- `linearize` computes the antenna position or velocity and its derivative once. `whitenRow` scales each Jacobian row and its right-hand side $-e_i$ by the same noise and robust weight. The result is one `JacobianFactor`.

A large residual can therefore reduce the weight of one satellite independently of its neighbors. The [standalone notebook](GnssFactors.ipynb) shows how to supply a vector. You can also append observations with `add()`. The single-observation constructor creates a one-row batch.

### A shared reference in double differences

[Table 3](DoubleDifferenceGnssFactors.ipynb) fixes the base position. First subtract base from rover for each satellite, then subtract each target from the reference. Both receiver clocks cancel. For phase, each scalar factor retains the reference and target ambiguities in cycles, in that order. Their contribution is $\lambda(N_{\rm ref}-N_i)$.

Each satellite has its own `DifferentialPseudorange` or `DifferentialCarrierPhase` prediction. The constructor caches the base range. Both predictions take a zero differential clock bias because the same clock term cancels in the subtraction. A code batch evaluates the reference only once.

For code, each row contains the same noisy reference observation. If the single differences are independent, the covariance of the double differences is

$$
\Sigma = \operatorname{diag}(\sigma_1^2,\ldots,\sigma_n^2)
       + \sigma_{\rm ref}^2 \mathbf{1}\mathbf{1}^{\mathsf T}.
$$

`JointMeasurementFactor` obtains this covariance from the stored code batch. `DoubleDifference<Pseudorange>` computes the residual vector from that batch. Adding a target updates the joint noise model. GTSAM whitens the whole residual vector and its Jacobian together. With zero reference sigma the covariance is diagonal.

## Where to make a change

- [GnssGeometry.h](../../GnssGeometry.h) defines the physical constants, the Sagnac-corrected range function `geometricRange` and five prediction structs. Each constructor takes the known quantities. Calling a prediction with the estimated state returns the predicted observation and optionally its Jacobians.
- [GnssCommon.h](../../GnssCommon.h) holds the satellite data used by the measurement models, maps receiver states to the antenna frame and applies the receiver chain rule. Its `geodist` function calls `geometricRange` with a required line-of-sight output.
- [GnssMeasurementFactor.h](../../GnssMeasurementFactor.h) defines the scalar and joint factor templates, along with the scalar row models. The observable headers define the public constructors, batch records and batch models.
- [GnssBatchNoise.h](../../GnssBatchNoise.h) holds scalar noise conversion and independent row weighting. The shared-reference covariance belongs to the double-difference code model.

Check the key order, units and correlations when extending a model. [Phase tests](../../tests/testCarrierPhaseFactor.cpp) compare the standalone and PPP rows at zero atmospheric delay. [Code tests](../../tests/testPseudorangeFactor.cpp) check independent and correlated batches. [Doppler tests](../../tests/testDopplerFactor.cpp) exercise both clock signatures and receiver frames.

[GPS fixes](../GPSFactor.ipynb) and the [ambiguity graph](AmbiguityGraph.ipynb) operate on position estimates and ambiguity constraints respectively. They have their own factor implementations.

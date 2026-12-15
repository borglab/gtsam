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

The standalone and PPP rows of Table 1 share a range prediction. [`gnss::SatelliteRange`](../../GnssCommon.h) stores satellite position and clock bias. Given the antenna position $p$ in Earth-centered, Earth-fixed (ECEF) coordinates and receiver clock bias $dt_r$, it predicts

$$
g(p,dt_r) = \rho(p) + c(dt_r - dt_s).
$$

Here $\rho$ includes the Sagnac correction for Earth's rotation. Both clock biases are in seconds, so the derivative with respect to $dt_r$ is the speed of light $c$. Both observations, code $P$ and phase $L$, are supplied in meters. Convert phase measurements in cycles to meters before constructing the factor.

The [measurement models](../../GnssMeasurementFactor.h) compute prediction minus observation. Each row below gives the graph variables after the receiver key, in argument order.

| Model | Remaining variables | Unwhitened residual in meters |
| --- | --- | --- |
| `Standalone<Pseudorange>` | $dt_r$ | $g-P$ |
| `Standalone<CarrierPhase>` | $dt_r,A$ | $g+A-L$ |
| `Undifferenced<Pseudorange>` | $dt_r,Z,I$ | $g+m_w Z+\mu I-P$ |
| `Undifferenced<CarrierPhase>` | $dt_r,Z,I,N$ | $g+m_w Z-\mu I+\lambda N-L$ |

At one epoch, satellites can share the receiver state, clock and zenith wet delay $Z$. Paired code and phase observations for a satellite can also share its slant ionospheric delay $I$. Both delays are in meters. The wet mapping $m_w$, positive ionospheric coefficient $\mu$ and wavelength $\lambda$ in meters per cycle are fixed inputs.

**The ambiguity key changes units between rows.** Standalone phase estimates $A$ in meters, with derivative $1$. PPP phase estimates $N$ in cycles, with derivative $\lambda$. A continuous tracking arc can reuse its phase ambiguity key until a cycle slip. With $Z=I=0$ and $A=\lambda N$, the two phase models give the same residual and receiver Jacobian.

## How the C++ pieces fit together

The concrete factors in [PseudorangeFactor.h](../../PseudorangeFactor.h) and [CarrierPhaseFactor.h](../../CarrierPhaseFactor.h) expose the constructors used in C++, Python and MATLAB. The components in `gtsam::gnss` separate the range equation from the receiver coordinates and noise model.

| Public factor | Model | Factor template |
| --- | --- | --- |
| `PseudorangeFactor` | `Standalone<Pseudorange>` | `BatchedMeasurementFactor` |
| `CarrierPhaseFactor` | `Standalone<CarrierPhase>` | `MeasurementFactor` |
| `UndifferencedPseudorangeFactor` | `Undifferenced<Pseudorange>` | `MeasurementFactor` |
| `UndifferencedCarrierPhaseFactor` | `Undifferenced<CarrierPhase>` | `MeasurementFactor` |

Each entry has a corresponding `Arm` class. The ordinary class uses `PointReceiver` and the `Arm` class uses `PoseReceiver`. For example, the immediate base of `UndifferencedCarrierPhaseFactorArm` is

```cpp
using Base = gtsam::gnss::MeasurementFactor<
    gtsam::gnss::Undifferenced<gtsam::gnss::CarrierPhase>,
    gtsam::gnss::PoseReceiver>;
```

The receiver supplies the first key type. The model supplies the remaining types as `Model::Variables`. The factor expands this tuple into a typed `NoiseModelFactorT`. During evaluation it converts the receiver state to an antenna position, calls the model with the other values and forwards the requested Jacobians. For a scalar Gaussian observation, the noise model whitens the residual and its derivatives by dividing them by the standard deviation.

### Antenna coordinates and the chain rule

A `PointReceiver` reads $p$ directly from a `Point3` key. A `PoseReceiver` applies the body pose to the fixed body-frame lever arm $b$. For a local navigation frame, the antenna position is

$$
p_E = T_{EN}\bigl(T_{NB}(b)\bigr).
$$

The body pose $T_{NB}$ is the graph variable. The lever arm $b$ locates the antenna on the body. The optional `ecef_T_nav` is the fixed frame transform $T_{EN}$ that places the local navigation frame in ECEF. An ECEF pose needs only the lever arm.

Only the first Jacobian block changes with the receiver representation. The model returns a $1\times3$ antenna derivative $H_p$. For a pose key the factor multiplies it by the $3\times6$ antenna derivative to obtain $H_T=H_p\,\partial p_E/\partial T_{NB}$. The clock, atmosphere and ambiguity derivatives pass through unchanged.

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

## How a batch is weighted

[`BatchedMeasurementFactor`](../../GnssBatchedMeasurementFactor.h) stores one vector of `PseudorangeMeasurement` records. Each record carries a measurement, satellite position, satellite clock bias and standard deviation $\sigma_i$. `BatchTraits` constructs the standalone model for a row. The receiver and clock keys are common to the whole epoch.

- `evaluateError` returns the unwhitened residuals in insertion order, with optional Jacobian blocks.
- `error` uses `batchedError` to accumulate losses without allocating a residual vector. With Gaussian noise the cost is $\tfrac12\sum_i(e_i/\sigma_i)^2$.
- `linearize` computes the antenna position and its derivative once. `whitenRow` scales each Jacobian row and its right-hand side $-e_i$ by the same noise and robust weight. The result is one `JacobianFactor`.

A large residual can therefore reduce the weight of one satellite independently of its neighbors. The [standalone notebook](GnssFactors.ipynb) shows how to supply a vector. You can also append observations with `add()`. The single-satellite constructor creates a one-row batch.

## Where the other factors fit

The tables describe modeling choices across the module. The two templates above implement the standalone and PPP rows of Table 1. Other models have different key or covariance structures.

- **Table 1, differential code.** `DifferentialPseudorangeFactor` subtracts a satellite-specific correction in meters. A base and rover can share its key, with each receiver supplying its own position and clock.
- **Table 2, velocity.** [Doppler](DopplerFactors.ipynb) uses range rates and consecutive clock biases. [Single-difference Doppler](SingleDifferenceDopplerFactors.ipynb) cancels receiver clock drift by differencing satellites. The arm variants also account for antenna velocity from body rotation.
- **Table 3, known base.** [Double differences](DoubleDifferenceGnssFactors.ipynb) cancel clock terms using two receivers and two satellites. Reusing a reference satellite correlates the code residuals, so the factor uses their joint covariance. [AmbiguityGraph](AmbiguityGraph.ipynb) handles integer ambiguity resolution separately.

When extending the models, check the key order, units and correlations first. [The phase tests](../../tests/testCarrierPhaseFactor.cpp) compare the two rows at zero atmospheric delay and check the receiver chain rule. [The code tests](../../tests/testPseudorangeFactor.cpp) compare the weighted batch with independently whitened scalar factors.

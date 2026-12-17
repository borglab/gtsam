# GNSS factor architecture

Use [`GPSFactor`](../GPSFactor.ipynb) for a position fix. With raw Global Navigation Satellite System (GNSS) observations, the graph can estimate receiver clocks and atmospheric delays alongside robot motion. The [navigation tables](../../navigation.md#gnss) guide factor selection by available data. Section 6 shows how each factor is built.

The C++ excerpts use `gtsam::gnss`. Public factors belong to `gtsam`.

## 1. Primitive models

A [primitive model](../../GnssModels.h) stores fixed inputs. Its `operator()` takes the unknowns $x$ and returns a scalar prediction $h(x)$ with optional Jacobians. Satellite ephemerides supply positions and velocities. Clock products supply satellite biases and drifts. The receiver supplies code, carrier phase and Doppler measurements at each observation time, or **epoch**. Each model lists its fixed constructor inputs in `Parameters`. The abbreviated declarations show optional Jacobians for selected models.

`geometricRange` takes the satellite position $s$ at transmission and antenna position $p$ at reception, both in Earth-centered, Earth-fixed (ECEF) coordinates. The first-order **Sagnac correction** accounts for Earth's rotation at rate $\Omega$ during signal travel at speed $c$.

$$
\rho(s,p)=\lVert s-p\rVert+\frac{\Omega}{c}(s_xp_y-s_yp_x).
$$

```cpp
// ρ(s, p)
double geometricRange(const Point3& sat,                  // s
                      const Point3& rcv,                  // p
                      OptionalJacobian<1, 3> H_rcv = {},  // ∂ρ/∂p
                      Point3* direction = nullptr);       // u
```

The unit vector $u=(s-p)/\lVert s-p\rVert$ points toward the satellite. The corrected derivative is $\partial\rho/\partial p=-u^{\mathsf T}+(\Omega/c)[-s_y,\ s_x,\ 0]$.

### 1.1. `Pseudorange`

The receiver aligns a local copy of the satellite's pseudorandom **ranging code** with the received sequence. Multiplying the time shift by $c$ gives an apparent distance, the **pseudorange**. Receiver and satellite clock biases $b_r$ and $b_s$ are in seconds.

$$
P(p,b_r)=\rho(s,p)+c(b_r-b_s).
$$

```cpp
struct Pseudorange {
  using Parameters = std::tuple<const Point3&, double>;
  Point3 satellitePosition;   // s
  double satelliteClockBias;  // b_s

  Pseudorange(const Point3& satellitePosition,  // s
              double satelliteClockBias);       // b_s

  // P(p, b_r)
  double operator()(const Point3& position,                     // p
                    double clockBias,                           // b_r
                    OptionalJacobian<1, 3> Hposition = {},      // ∂P/∂p
                    OptionalJacobian<1, 1> Hclock = {}) const;  // ∂P/∂b_r = c
};
```

Supply satellite coordinates with any orbit corrections applied. Account for the satellite clock once. If the measurement already includes the full correction, set $b_s=0$. Apply known signal and atmospheric corrections before construction, leaving any delays the graph estimates in the measurement.

### 1.2. `CarrierPhase`

The unknown number of whole carrier cycles is the **ambiguity** $N$. The graph estimates it as a continuous `double` in cycles. The wavelength $\lambda$ converts cycles to meters, so $\partial L/\partial N=\lambda$.

$$
L(p,b_r,N)=P(p,b_r)+\lambda N.
$$

```cpp
struct CarrierPhase {
  Pseudorange pseudorange;  // P(p, b_r)
  double wavelength;        // λ

  CarrierPhase(const Point3& satellitePosition,  // s
               double satelliteClockBias,        // b_s
               double wavelength);               // λ

  // L(p, b_r, N)
  double operator()(const Point3& position,         // p
                    double clockBias,               // b_r
                    double ambiguityCycles) const;  // N
};
```

`CarrierPhaseFactor` and its `Arm` variant take $\lambda$ at construction. Reuse the ambiguity key while a receiver tracks the same satellite and signal continuously. A cycle slip starts a new tracking arc with a new key. [Integer ambiguity resolution](AmbiguityGraph.ipynb) is a separate step.

### 1.3. `RangeRate`

Positive range rate means increasing pseudorange (m/s). Clock drift $\dot b$ is in seconds per second. At the fixed nominal antenna position $p_0$, the satellite and receiver velocities $v_s$ and $v$ give

$$
\dot P(v,\dot b_r)=
\frac{\partial\rho}{\partial s}v_s+\frac{\partial\rho}{\partial p}v
+c(\dot b_r-\dot b_s)=a^{\mathsf T}v+q+c\dot b_r.
$$

```cpp
struct RangeRate {
  Vector3 velocityGradient;  // a
  double satelliteRate;      // q
  Point3 lineOfSight;        // u (ECEF)

  RangeRate(const Point3& satellitePosition,   // s
            const Vector3& satelliteVelocity,  // v_s
            double satelliteClockDrift,        // ḃ_s
            const Point3& receiverPosition);   // p_0

  // Ṗ(v, ḃ_r)
  double operator()(const Vector3& velocity,   // v
                    double clockDrift) const;  // ḃ_r
};
```

Here $a^{\mathsf T}=\partial\rho/\partial p$ and $q=(\partial\rho/\partial s)v_s-c\dot b_s$. The constructor computes these coefficients at $(s,p_0)$. The fixed $p_0$ has no graph key or Jacobian.

### 1.4. `SingleDifference`

`SingleDifference` predicts **rover minus base** range for one satellite. The rover antenna position $p_R$ is unknown and the base position $p_B$ is fixed. Even for simultaneous reception, unequal travel times mean the same satellite transmitted the two signals at different positions $s_R$ and $s_B$.

$$
g_s(p_R)=\rho(s_R,p_R)-\rho(s_B,p_B).
$$

```cpp
struct SingleDifference {
  Point3 satelliteAtRover;  // s_R
  double baseRange;         // ρ(s_B, p_B)

  // g_s(p_R)
  double operator()(const Point3& roverPosition,           // p_R
                    OptionalJacobian<1, 3> H = {}) const;  // ∂g_s/∂p_R
};
```

Code and phase share this term. The model caches the base range, so only the rover range contributes to the Jacobian.

## 2. Model modifiers

A [modifier](../../GnssModifiers.h) changes a model's arguments, adds terms or combines predictions. The result is another scalar model. A single-model modifier takes the original constructor inputs in order, followed by its own fixed parameters. `PseudorangeFactor` and `CarrierPhaseFactor` use their primitives directly.

For a difference $a-b$, constructors take $a$ first and $b$ second. Between receivers the order is rover minus base. Between satellites it is reference minus target. Measurements, predictions and Jacobians use the same order.

### 2.1. `ClockDifference`

`DopplerFactor` can reuse the receiver clock biases of code and phase factors at consecutive epochs separated by $\Delta t$ seconds.

$$
\dot b_r=\frac{b_k-b_{k-1}}{\Delta t},\qquad
h(v,b_{k-1},b_k)=\dot P(v,\dot b_r).
$$

```cpp
template <class Model> struct ClockDifference;

template <>
struct ClockDifference<RangeRate> {
  RangeRate rangeRate;  // Ṗ(v, ḃ_r)
  double dt;            // Δt

  // h(v, b_{k-1}, b_k)
  double operator()(const Vector3& velocity,    // v
                    double previousBias,        // b_{k-1}
                    double currentBias) const;  // b_k
};
```

Time differences are the exception. Clock keys and evaluation arguments remain chronological (previous, current), while drift uses current minus previous. The epoch caches $c/\Delta t$. The clock derivatives are $-c/\Delta t$ and $+c/\Delta t$ in key order.

### 2.2. `Undifferenced`

Both standalone and [precise point positioning (PPP)](UndifferencedGnssFactors.ipynb) factors use undifferenced observations. `Undifferenced` names the PPP modifier that estimates atmospheric delays. Apply satellite code and phase bias corrections before constructing the PPP factors. The wet mapping $m_w$ projects zenith wet delay $Z$ onto the signal path. The ionosphere delays code and advances phase.

$$
\begin{aligned}
h_P(p,b_r,Z,I)   &= P(p,b_r)+m_w Z+\mu I,\\
h_L(p,b_r,Z,I,N) &= L(p,b_r,N)+m_w Z-\mu I.
\end{aligned}
$$

```cpp
template <class Model>
struct Undifferenced {
  Model model;             // P(p, b_r) or L(p, b_r, N)
  double tropoMapping;     // m_w
  double ionoCoefficient;  // μ

  // h_P(p, b_r, Z, I) or h_L(p, b_r, Z, I, N)
  template <class... Ambiguities>
  double operator()(const Point3& position,             // p
                    double clockBias,                   // b_r
                    double wetDelay,                    // Z
                    double ionoDelay,                   // I
                    Ambiguities... ambiguities) const;  // N for phase only
};
```

At one epoch, observations on the same receiver clock can share $b_r$ and $Z$. Code and phase for the same satellite also share the slant ionospheric delay $I$ at reference frequency $f_{\mathrm{ref}}$. Both delays are in meters. Each observation fixes $m_w$ at the nominal elevation and $\mu=(f_{\mathrm{ref}}/f)^2$ for signal frequency $f$. Only phase adds $N$.

### 2.3. `Differential`

Each `Differential<Pseudorange>` factor observes one receiver and one satellite. Base and rover factors share the correction key $\delta_s$ (meters) for satellite $s$ but have separate position and clock keys.

$$
h(p,b_r,\delta_s)=P(p,b_r)-\delta_s.
$$

```cpp
template <class Model> struct Differential;

template <>
struct Differential<Pseudorange> {
  Pseudorange pseudorange;  // P(p, b_r)

  // h(p, b_r, δ_s)
  double operator()(const Point3& position,          // p
                    double clockBias,                // b_r
                    double correctionMeters) const;  // δ_s
};
```

The base position is a graph variable and can carry a survey prior. A common clock shift can be absorbed by all $\delta_s$, so anchor one clock or constrain the corrections. `SingleDifference` uses a fixed base (Section 1.4). `DifferencedMeasurementFactor` subtracts across satellites (Section 4.3).

### 2.4. `InterSat`

`InterSat<RangeRate>` subtracts the range rates of two satellites at one receiver in **reference $j$ minus target $i$** order. The receiver clock drift cancels.

$$
h_i(v)=\dot P_j(v,0)-\dot P_i(v,0)=(a_j-a_i)^{\mathsf T}v+(q_j-q_i).
$$

```cpp
template <class Model> struct InterSat;

template <>
struct InterSat<RangeRate> {
  RangeRate difference;  // a_j - a_i, q_j - q_i

  InterSat(const RangeRate& reference,         // Ṗ_j
           const Point3& targetPosition,       // s_i
           const Vector3& targetVelocity,      // v_i
           double targetClockDrift,            // ḃ_i
           const Point3& receiverPosition);    // p_0

  InterSat(const Point3& referencePosition,    // s_j
           const Vector3& referenceVelocity,   // v_j
           double referenceClockDrift,         // ḃ_j
           const Point3& targetPosition,       // s_i
           const Vector3& targetVelocity,      // v_i
           double targetClockDrift,            // ḃ_i
           const Point3& receiverPosition);    // p_0

  // h_i(v)
  double operator()(const Vector3& velocity) const;  // v
};
```

A batch can reuse one reference `RangeRate` across targets. It caches the affine coefficients, so supply the same nominal receiver position $p_0$ for each target. Convert each shift with its own wavelength before subtraction. Independent inputs give variance $\sigma_i^2+\sigma_j^2$. The independent batch ignores correlations from reusing a noisy reference. Section 4.3 handles shared noise jointly for code.

### 2.5. `CycleAmbiguity`

`CycleAmbiguity<SingleDifference>` adds the rover-minus-base ambiguity $\Delta N_s=N_{R,s}-N_{B,s}$ in cycles, scaled by wavelength $\lambda$.

$$
h_s(p_R,\Delta N_s)=g_s(p_R)+\lambda\Delta N_s.
$$

```cpp
template <class Model> struct CycleAmbiguity;

template <>
struct CycleAmbiguity<SingleDifference> {
  SingleDifference range;  // g_s(p_R)
  double wavelength;       // λ

  // h_s(p_R, ΔN_s)
  double operator()(const Point3& roverPosition,                    // p_R
                    double ambiguityCycles,                         // ΔN_s
                    OptionalJacobian<1, 3> Hposition = {},          // ∂h_s/∂p_R
                    OptionalJacobian<1, 1> Hambiguity = {}) const;  // ∂h_s/∂ΔN_s = λ
};
```

## 3. Observations

[`Observation<Model>`](../../GnssObservation.h) pairs a model containing the fixed satellite data with a measured value $z$ and standard deviation $\sigma$.

```cpp
template <class Model, class Inputs = typename Model::Parameters>
struct Observation;

template <class Model, class... Inputs>
struct Observation<Model, std::tuple<Inputs...>> {
  Model model;
  double measured;
  double sigma;

  Observation(Inputs... inputs, double measured, double sigma = 1.0);

  // Only for Observation<InterSat<RangeRate>>.
  Observation(const RangeRate& reference, const Point3& targetPosition,
              const Vector3& targetVelocity, double targetClockDrift,
              const Point3& receiverPosition, double measured,
              double sigma = 1.0);

  template <class... Args>
  double residual(Args&&... args) const {
    return model(std::forward<Args>(args)...) - measured;
  }
};
```

C++, Python and MATLAB use the same argument order. Append `measured` and optional `sigma` (default 1) to the inputs below. Python and MATLAB expose the concrete models in `gtsam.gnss`. Prefix each name with `Observation` for its observation type.

| Python and MATLAB model | Fixed inputs in constructor order |
| --- | --- |
| `Pseudorange`, `DifferentialPseudorange` | $s, b_s$ |
| `CarrierPhase` | $s, b_s, \lambda$ |
| `UndifferencedPseudorange` | $s, b_s, m_w, \mu$ |
| `UndifferencedCarrierPhase` | $s, b_s, \lambda, m_w, \mu$ |
| `SingleDifference` | $s_R, s_B, p_B$ |
| `CycleAmbiguitySingleDifference` | $s_R, s_B, p_B, \lambda$ |
| `RangeRate` | $s, v_s, \dot b_s, p_0$ |
| `ClockDifferenceRangeRate` | $s, v_s, \dot b_s, p_0, \Delta t$ |
| `InterSatRangeRate` | $s_j, v_j, \dot b_j, s_i, v_i, \dot b_i, p_0$ or a reference `RangeRate`, $s_i, v_i, \dot b_i, p_0$ |

`residual` returns $r=h(x)-z$ and forwards Jacobian arguments unchanged. Supply $z$ and $\sigma$ in the stored units below. For `ObservationInterSatRangeRate`, supply $z_j-z_i$ and the standard deviation of that difference (Section 2.4). The scalar Doppler factor constructors accept hertz and wavelength directly.

| Receiver measurement | Input units | Stored value $z$ | Units of $z$, $\sigma$ and $r$ |
| --- | --- | --- | --- |
| Pseudorange $P_{\mathrm{obs}}$ | m | $P_{\mathrm{obs}}$ | m |
| Carrier phase $\phi$ | cycles | $\lambda\phi$ | m |
| Doppler shift $f_D$ | Hz | $-\lambda f_D$ | m/s |

In the graph, **only ambiguity variables $N$ and $\Delta N$ are expressed in cycles**. The models convert them to meters.

## 4. Measurement factors

A **factor** owns the graph keys, observations and noise model. The **receiver** maps the first keys to antenna coordinates (Section 5). The remaining keys supply the model's other arguments. Key sharing and noise correlations determine the factor layout.

| Layout | When to use it |
| --- | --- |
| Scalar | One observation, often with a satellite-specific ionosphere, correction or ambiguity key |
| Independent | Several independent observations with identical graph keys |
| Differenced | One or more targets sharing a reference, possibly with satellite-specific keys |

`evaluateError` assembles unweighted residuals and optional Jacobians. The receiver applies the chain rule. `linearize` weights both using the observation standard deviations or the caller's noise model for the final residual.

### 4.1. Scalar factors

A [`MeasurementFactor`](../../GnssMeasurementFactor.h) stores one observation. The supplied scalar noise model controls weighting, so $\sigma$ never weights the residual a second time. PPP code factors for different satellites share the wet delay key but have distinct ionospheric keys.

```cpp
template <class Model, class Receiver>
class MeasurementFactor {
 protected:
  Observation<Model> observation_;
  Receiver receiver_;
};
```

### 4.2. Independent batches

A [`BatchedMeasurementFactor`](../../GnssBatchedMeasurementFactor.h) groups observations at one epoch. Pseudoranges from satellites sharing the receiver clock depend on the same position and clock keys.

```cpp
template <class Model, class Receiver>
class BatchedMeasurementFactor {
 protected:
  using Input = typename Epoch<Model>::Input;
  std::vector<Observation<Model>> observations_;
  Receiver receiver_;

 public:
  void add(const Input& observation);
  const std::vector<Observation<Model>>& observations() const;
};
```

`DopplerFactor` takes `Observation<RangeRate>` inputs. The epoch supplies $\Delta t$ once for the batch and stores each row as `Observation<ClockDifference<RangeRate>>`. Pseudorange and single-difference Doppler store their input observation types directly.

The factor prepares velocity gradients in the receiver frame when inserting observations. At evaluation it computes the antenna state once, normalizes each $r_i$ by $\sigma_i$ and optionally applies a robust estimator per row.

### 4.3. Reference differencing

A [`DifferencedMeasurementFactor`](../../GnssDifferencedMeasurementFactor.h) stores one reference $j$ and $n$ targets. It subtracts each unweighted target residual from the reference residual before applying the joint noise model.

$$
e_i=r_j-r_i=(h_j-h_i)-(z_j-z_i).
$$

```cpp
template <class Model, class Receiver, class Base>
class DifferencedRows : public Base {
 protected:
  using Row = Observation<Model>;
  Row reference_;
  std::vector<Row> targets_;
  Receiver receiver_;
};
```

The [code specialization](../../PseudorangeFactor.h) accepts additional targets via `add()`. The [phase specialization](../../GnssDifferencedMeasurementFactor.h) has one target and separate reference and target ambiguity keys.

Both specializations evaluate the reference once per call. A shared key contributes $J_j-J_i$ to the Jacobian. A satellite-specific key contributes $+J_j$ for the reference or $-J_i$ for the target.

For **double differences**, group observations by epoch, constellation and frequency. Even at the same frequency, biases between constellations can introduce fractional cycles. Each $z_s$ is **rover minus base** in meters, cancelling the common satellite clock term. Following [RTKLIB’s sign convention](https://github.com/tomojitakasu/RTKLIB/blob/71db0ffa0d9735697c6adfd06fdf766d0e5ce807/src/rtkpos.c#L1032-L1055), both prediction and observation use **reference $j$ minus target $i$** to cancel the receiver clock difference.

`DoubleDifferencePseudorangeFactor` uses one `SingleDifference` per satellite (Section 1.4).

$$
e_i=g_j(p_R)-g_i(p_R)-(z_j-z_i).
$$

For independent single differences with standard deviations $\sigma_s$, the reference variance contributes to every covariance entry. Only a fixed reference may have $\sigma_j=0$.

$$
\Sigma=\operatorname{diag}(\sigma_1^2,\ldots,\sigma_n^2)
+\sigma_j^2\mathbf{1}\mathbf{1}^{\mathsf T}.
$$

Whitening mixes rows when $\sigma_j>0$. For robust estimation, prefer `ReweightScheme::Block` for the correlated batch. With $\sigma_j=0$, `Scalar` can downweight individual targets.

`DoubleDifferenceCarrierPhaseFactor` uses two `CycleAmbiguity<SingleDifference>` models (Section 2.5). Four phase measurements in meters yield $z_j$ and $z_i$. The supplied noise model weights their difference directly.

The keys are $p_R,\Delta N_j,\Delta N_i$. Each satellite has its own ambiguity. For a common wavelength,

$$
e_i=g_j(p_R)-g_i(p_R)+\lambda(\Delta N_j-\Delta N_i)-(z_j-z_i).
$$

Only the ambiguity difference is observable. The residual derivatives with respect to the two ambiguity keys are $+\lambda$ and $-\lambda$ for both receiver variants. Separate phase factors sharing a noisy reference omit the resulting cross-correlations.

## 5. Receiver coordinates and derivatives

The four [receiver types](../../GnssCommon.h) supply the antenna phase center's position $p$ or velocity $v$. Standard factors estimate these directly in ECEF.

An `Arm` factor uses the body state and a calibrated **lever arm** $b$ from body origin to antenna phase center. This fixed vector is expressed in body coordinates in meters and has no graph key.

```cpp
struct LeverArm {
  Point3 b;
  std::optional<Pose3> ecef_T_nav;
};
```

Here $T=(R,t)$ maps body coordinates to ECEF and $v_o$ is the body origin's ECEF velocity. For a local navigation frame, supply `ecef_T_nav`. Its full transform acts on position. For velocity, the inverse rotation maps the fixed ECEF range-rate gradient into the navigation frame once per observation.

### 5.1. `PointReceiver`

The position key stores $p$ directly. The derivative is the identity.

```cpp
struct PointReceiver {
  using State = Point3;
  using States = std::tuple<State>;
  Point3 operator()(const Point3& point, OptionalJacobian<3, 3> H) const;
};
```

### 5.2. `PoseReceiver`

The pose key $T$ replaces $p$. The antenna position $p=t+Rb$ has a $3\times6$ Jacobian in pose tangent coordinates. In a local navigation frame, `ecef_T_nav` transforms the antenna position and its rotation multiplies the Jacobian on the left.

```cpp
struct PoseReceiver {
  using State = Pose3;
  using States = std::tuple<State>;
  LeverArm arm;
  Point3 operator()(const Pose3& pose, OptionalJacobian<3, 6> H) const;
};
```

### 5.3. `VelocityReceiver`

The velocity key stores $v$ directly, also with identity derivative.

```cpp
struct VelocityReceiver : PointReceiver {
  static Vector3 velocityGradient(const Vector3& gradient);
};
```

### 5.4. `PoseVelocityReceiver`

The keys $T,v_o$ replace $v$. For known body angular velocity $\omega$, the receiver caches $\omega\times b$ in `leverVelocity` and computes $v=v_o+R(\omega\times b)$.

```cpp
struct PoseVelocityReceiver {
  using States = std::tuple<Pose3, Vector3>;
  using Frame = Matrix3;

  LeverArm arm;
  Vector3 leverVelocity;

  PoseVelocityReceiver(const LeverArm& arm, const Vector3& angularVelocity);
  Vector3 velocityGradient(const Vector3& gradient) const;
  Vector3 operator()(const Pose3& pose, const Vector3& velocity,
                     Frame* frame) const;
};
```

`Frame` holds the rotation derivative. The translation derivative is zero. With navigation-to-ECEF rotation $Q$, the observation stores $Q^\mathsf{T}a$ so that $a^\mathsf{T}Qv=(Q^\mathsf{T}a)^\mathsf{T}v$ (Section 1.3). This coefficient is also the derivative with respect to $v_o$.

Section 6 omits the suffixes `Factor`, `FactorArm` and `Receiver`. Append the **additional keys** to the selected receiver's keys in the order shown.

## 6. Composition of the public factors

| Factor family | Layout | Model | Additional keys | Standard receiver | `Arm` receiver |
| --- | --- | --- | --- | --- | --- |
| [`Pseudorange`](../../PseudorangeFactor.h) | Independent | `Pseudorange` | $b_r$ | `Point` | `Pose` |
| [`CarrierPhase`](../../CarrierPhaseFactor.h) | Scalar | `CarrierPhase` | $b_r,N$ | `Point` | `Pose` |
| [`UndifferencedPseudorange`](../../PseudorangeFactor.h) | Scalar | `Undifferenced<Pseudorange>` | $b_r,Z,I$ | `Point` | `Pose` |
| [`UndifferencedCarrierPhase`](../../CarrierPhaseFactor.h) | Scalar | `Undifferenced<CarrierPhase>` | $b_r,Z,I,N$ | `Point` | `Pose` |
| [`DifferentialPseudorange`](../../PseudorangeFactor.h) | Scalar | `Differential<Pseudorange>` | $b_r,\delta_s$ | `Point` | `Pose` |
| [`Doppler`](../../DopplerFactor.h) | Independent | `ClockDifference<RangeRate>` | $b_{k-1},b_k$ | `Velocity` | `PoseVelocity` |
| [`SingleDifferenceDoppler`](../../DopplerFactor.h) | Independent | `InterSat<RangeRate>` | None | `Velocity` | `PoseVelocity` |
| [`DoubleDifferencePseudorange`](../../PseudorangeFactor.h) | Differenced | `SingleDifference` | None | `Point` | `Pose` |
| [`DoubleDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Differenced | `CycleAmbiguity<SingleDifference>` | $\Delta N_j,\Delta N_i$ | `Point` | `Pose` |

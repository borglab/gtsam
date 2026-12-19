# GNSS factor architecture

Use [`GPSFactor`](../GPSFactor.ipynb) for a position fix. With raw Global Navigation Satellite System (GNSS) observations, the graph can estimate receiver clocks and atmospheric delays alongside robot motion. The [navigation tables](../../navigation.md#gnss) guide factor selection by available data.

This guide assumes familiarity with GNSS observables and factor graph Jacobians. For an introduction, start with the [pseudorange notebook](GnssFactors.ipynb) and the [Doppler notebook](DopplerFactors.ipynb). Section 6 shows how each factor is built.

The C++ excerpts use `gtsam::gnss`. Public factors belong to `gtsam`. The eight concrete models distinguish pseudorange, carrier phase and range-rate observables by type.

## 1. Single-receiver models

A [model](../../GnssModels.h) stores fixed inputs. Its `operator()` takes the unknowns $x$ and returns a scalar prediction $h(x)$ with optional Jacobians. Satellite ephemerides supply positions and velocities. Clock products supply satellite biases and drifts. The receiver supplies code, carrier phase and Doppler measurements at each observation time, or **epoch**. Constructors generally place shared inputs before observation-specific data, and composed models take their constituent models directly. The abbreviated declarations show the data constructors and all optional Jacobian arguments.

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
  Point3 satellitePosition;   // s
  double satelliteClockBias;  // b_s

  Pseudorange(const Point3& satellitePosition,   // s
              double satelliteClockBias = 0.0);  // b_s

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
  detail::ClockedRange range;  // P(p, b_r)
  double wavelength;           // λ

  CarrierPhase(double wavelength,                    // λ
               const Point3& satellitePosition,      // s
               double satelliteClockBias = 0.0);     // b_s

  // L(p, b_r, N)
  double operator()(const Point3& position,                         // p
                    double clockBias,                               // b_r
                    double ambiguity,                               // N
                    OptionalJacobian<1, 3> Hposition = {},          // ∂L/∂p
                    OptionalJacobian<1, 1> Hclock = {},             // ∂L/∂b_r = c
                    OptionalJacobian<1, 1> Hambiguity = {}) const;  // ∂L/∂N = λ
};
```

`CarrierPhase` takes $\lambda$ for each observation. Reuse the ambiguity key while a receiver tracks the same satellite and signal continuously. A cycle slip starts a new tracking arc with a new key. [Integer ambiguity resolution](AmbiguityGraph.ipynb) is a separate step.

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

  RangeRate(const Point3& satellitePosition,      // s
            const Vector3& satelliteVelocity,     // v_s
            const Point3& receiverPosition,       // p_0
            double satelliteClockDrift = 0.0);    // ḃ_s

  // Ṗ(v, ḃ_r)
  double operator()(const Vector3& velocity,                    // v
                    double clockDrift,                          // ḃ_r
                    OptionalJacobian<1, 3> Hvelocity = {},      // ∂Ṗ/∂v = aᵀ
                    OptionalJacobian<1, 1> Hdrift = {}) const;  // ∂Ṗ/∂ḃ_r = c
};
```

Here $a^{\mathsf T}=\partial\rho/\partial p$ and $q=(\partial\rho/\partial s)v_s-c\dot b_s$. The constructor computes these coefficients at $(s,p_0)$. The fixed $p_0$ has no graph key or Jacobian.

### 1.4. Atmospheric models

Both standalone and [precise point positioning (PPP)](UndifferencedGnssFactors.ipynb) factors use undifferenced observations. `AtmosphericPseudorange` and `AtmosphericCarrierPhase` include the atmospheric delays estimated by the PPP factors. Apply satellite code and phase bias corrections before constructing the PPP factors. The wet mapping $m_w$ projects zenith wet delay $Z$ onto the signal path. The ionosphere delays code and advances phase.

$$
\begin{aligned}
h_P(p,b_r,Z,I)   &= P(p,b_r)+m_w Z+\mu I,\\
h_L(p,b_r,Z,I,N) &= L(p,b_r,N)+m_w Z-\mu I.
\end{aligned}
$$

```cpp
struct AtmosphericPseudorange {
  Pseudorange model;       // P(p, b_r)
  double tropoMapping;     // m_w
  double ionoCoefficient;  // μ

  explicit AtmosphericPseudorange(const Pseudorange& model,     // P(p, b_r)
                                  double tropoMapping = 1.0,     // m_w
                                  double ionoCoefficient = 1.0);  // μ

  // h_P(p, b_r, Z, I)
  double operator()(const Point3& position,                    // p
                    double clock,                              // b_r
                    double wet,                                // Z
                    double iono,                               // I
                    OptionalJacobian<1, 3> Hposition = {},     // ∂h_P/∂p
                    OptionalJacobian<1, 1> Hclock = {},        // ∂h_P/∂b_r = c
                    OptionalJacobian<1, 1> Hwet = {},          // ∂h_P/∂Z = m_w
                    OptionalJacobian<1, 1> Hiono = {}) const;  // ∂h_P/∂I = μ
};

struct AtmosphericCarrierPhase {
  CarrierPhase model;      // L(p, b_r, N)
  double tropoMapping;     // m_w
  double ionoCoefficient;  // μ

  explicit AtmosphericCarrierPhase(const CarrierPhase& model,     // L(p, b_r, N)
                                   double tropoMapping = 1.0,       // m_w
                                   double ionoCoefficient = 1.0);   // μ

  // h_L(p, b_r, Z, I, N)
  double operator()(const Point3& position,                         // p
                    double clock,                                   // b_r
                    double wet,                                     // Z
                    double iono,                                    // I
                    double cycles,                                  // N
                    OptionalJacobian<1, 3> Hposition = {},          // ∂h_L/∂p
                    OptionalJacobian<1, 1> Hclock = {},             // ∂h_L/∂b_r = c
                    OptionalJacobian<1, 1> Hwet = {},               // ∂h_L/∂Z = m_w
                    OptionalJacobian<1, 1> Hiono = {},              // ∂h_L/∂I = −μ
                    OptionalJacobian<1, 1> Hambiguity = {}) const;  // ∂h_L/∂N = λ
};
```

At one epoch, observations on the same receiver clock can share $b_r$ and $Z$. Code and phase for the same satellite also share the slant ionospheric delay $I$ at reference frequency $f_{\mathrm{ref}}$. Both delays are in meters. Each observation fixes $m_w$ at the nominal elevation and $\mu=(f_{\mathrm{ref}}/f)^2$ for signal frequency $f$. The model constructors default both coefficients to one (zenith and reference frequency, respectively). Only phase adds $N$.

## 2. Differenced models

The base position is shared across observations, with wavelength first for phase. The base satellite position precedes the rover satellite position, and a shared reference rate precedes its target. Measurements, predictions and Jacobians use rover minus base between receivers and reference minus target between satellites.

### 2.1. `DifferencedPseudorange`

`DifferencedPseudorange` predicts **rover minus base** range for one satellite. The rover antenna position $p_R$ is unknown and the base position $p_B$ is fixed. Even for simultaneous reception, unequal travel times mean the same satellite transmitted the two signals at different positions $s_R$ and $s_B$.

$$
g_s(p_R)=\rho(s_R,p_R)-\rho(s_B,p_B).
$$

```cpp
struct DifferencedPseudorange {
  Point3 satelliteAtRover;  // s_R
  double baseRange;         // ρ(s_B, p_B)

  DifferencedPseudorange(const Point3& basePosition,      // p_B
                         const Point3& satelliteAtBase,   // s_B
                         const Point3& satelliteAtRover); // s_R

  // g_s(p_R)
  double operator()(const Point3& roverPosition,                   // p_R
                    OptionalJacobian<1, 3> Hposition = {}) const;  // ∂g_s/∂p_R
};
```

Both differenced models share the internal `detail::DifferencedRange` computation. The model caches the base range, so only the rover range contributes to the Jacobian. The factor handles the receiver clock difference.

### 2.2. `DifferencedCarrierPhase`

`DifferencedCarrierPhase` adds the rover-minus-base ambiguity $\Delta N_s=N_{R,s}-N_{B,s}$ in cycles, scaled by wavelength $\lambda$.

$$
h_s(p_R,\Delta N_s)=g_s(p_R)+\lambda\Delta N_s.
$$

```cpp
struct DifferencedCarrierPhase {
  detail::DifferencedRange range;  // g_s(p_R)
  double wavelength;               // λ

  DifferencedCarrierPhase(double wavelength,                // λ
                          const Point3& basePosition,       // p_B
                          const Point3& satelliteAtBase,    // s_B
                          const Point3& satelliteAtRover);  // s_R

  // h_s(p_R, ΔN_s)
  double operator()(const Point3& position,                         // p_R
                    double cycles,                                  // ΔN_s
                    OptionalJacobian<1, 3> Hposition = {},          // ∂h_s/∂p_R
                    OptionalJacobian<1, 1> Hambiguity = {}) const;  // ∂h_s/∂ΔN_s = λ
};
```

### 2.3. `InterSatRangeRate`

`InterSatRangeRate` subtracts the range rates of two satellites at one receiver in **reference $j$ minus target $i$** order. The receiver clock drift cancels.

$$
h_i(v)=\dot P_j(v,0)-\dot P_i(v,0)=(a_j-a_i)^{\mathsf T}v+(q_j-q_i).
$$

```cpp
struct InterSatRangeRate {
  Vector3 velocityGradient;  // a_j − a_i
  double satelliteRate;      // q_j − q_i

  InterSatRangeRate(const RangeRate& reference,  // Ṗ_j
                    const RangeRate& target);   // Ṗ_i

  // h_i(v)
  double operator()(const Vector3& velocity,                       // v
                    OptionalJacobian<1, 3> Hvelocity = {}) const;  // ∂h_i/∂v = (a_j − a_i)ᵀ
};
```

Reuse one reference `RangeRate` across targets at an epoch. Both models must use the same nominal receiver position $p_0$. The constructor differences their cached affine coefficients. Convert each shift with its own wavelength before subtraction. Independent inputs give variance $\sigma_i^2+\sigma_j^2$. The independent batch ignores correlations from reusing a noisy reference. Section 4.2 handles shared noise jointly for code.

## 3. Observations

Each factor's `add(...)` method accepts a measurement model containing the fixed satellite data, followed directly by the measured value $z$ and optional standard deviation $\sigma$ (default `1.0`). Internally, [`Epoch<Model>`](../../GnssEpoch.h) stores these rows as a struct of arrays alongside the optional M-estimator. `GnssEpoch.h` consolidates epoch storage, sigma validation, and batch noise helpers, and [`GnssModels.h`](../../GnssModels.h) defines Boost serialization for the models.

```cpp
template <class Model>
class Epoch {
  std::vector<Model> models_;
  std::vector<double> measured_;
  std::vector<double> sigmas_;
  Robust robust_;

 public:
  void push(Model model, double measured, double sigma,
            bool allowZero = false);
};
```

In C++, Python and MATLAB, pass any per-row keys first, followed by `model`, `measured` and optional `sigma` (default `1.0`) to `factor.add(...)`. Each model defines its own constructor and defaults. Python and MATLAB expose the concrete models in `gtsam.gnss`.

Each row evaluates the residual $r=h(x)-z$ using the model's `operator()` and optional Jacobians. Supply $z$ and $\sigma$ in the stored units below. For `InterSatRangeRate`, supply $z_j-z_i$ and the standard deviation of that difference (Section 2.3).

| Receiver measurement | Input units | Stored value $z$ | Units of $z$, $\sigma$ and $r$ |
| --- | --- | --- | --- |
| Pseudorange $P_{\mathrm{obs}}$ | m | $P_{\mathrm{obs}}$ | m |
| Carrier phase $\phi$ | cycles | $\lambda\phi$ | m |
| Doppler shift $f_D$ | Hz | $-\lambda f_D$ | m/s |

In the graph, **only ambiguity variables $N$ and $\Delta N$ are expressed in cycles**. The models convert them to meters.

## 4. Measurement factors

A [`MeasurementFactor`](../../GnssMeasurementFactor.h) derives directly from `NoiseModelFactor` and owns observations, graph keys, and raw residual and Jacobian evaluation. The first keys supply the antenna state directly or through a body pose and a fixed offset (`Arm = true`, Section 5). The remaining keys bind the other model arguments.

| Row layout | Storage and key binding | Weighting |
| --- | --- | --- |
| Epoch batch | Struct-of-arrays epoch (`Epoch<Model>`) with shared keys and optional per-row keys | Independent observation sigmas and optional robust weighting (`Diagonal` or `IndependentRobust`) |
| Clock-eliminating epoch | The same raw rows, with a dedicated intermediate factor layer | Correlated double-difference covariance or weighted projection |

```cpp
template <class Model, bool Arm, class States, class Clocks, class Policy>
class MeasurementFactor;
```

`Policy` selects the row layout and epoch preparation. All GNSS factors expose the uniform `NoiseModelFactor` interface (`unwhitenedError`, `whitenedError`, `error`, `linearize`, `noiseModel`, `cloneWithNewNoiseModel`), so graph algorithms such as GNC can replace their noise models consistently. Under `GTSAM_ALLOW_DEPRECATED_SINCE_V43`, single-observation 4.3 constructors populate a one-row batch and retain the caller-supplied `SharedNoiseModel`; `MeasurementFactor::addIndependent()` appends rows and rebuilds the independent noise model for every non-eliminating batch.

### 4.1. Epoch batches

`DopplerFactor` stores `RangeRate` rows in an internal `Epoch<RangeRate>` via `add(model, measured, sigma)`. The epoch supplies $\Delta t$ once and computes receiver clock drift from consecutive clock biases, so the factor can share the clock keys used by range and phase factors.

$$
\dot b_r=\frac{b_k-b_{k-1}}{\Delta t}.
$$

Clock key order is chronological (previous, current). The epoch caches $c/\Delta t$, with derivatives $-c/\Delta t$ and $+c/\Delta t$ in key order. Each `RangeRate` row takes the shared drift.

The factor computes the antenna state and any clock drift once per batch. Weighting divides each $r_i$ by $\sigma_i$ and optionally applies a robust estimator per row.

`CarrierPhaseFactor` shares the receiver and clock keys. Each `add(ambiguityKey, model, measured, sigma)` binds one phase observation in meters to an ambiguity in cycles. The PPP factors also share the zenith wet delay key. Code appends `add(slantIonoKey, model, measured, sigma)` and phase appends `add(slantIonoKey, ambiguityKey, model, measured, sigma)`. Several signals from the same satellite can use the same slant ionosphere key. Each observation supplies its own wet mapping and ionosphere coefficient.

Double Difference, Receiver Difference, Satellite Difference and Differential use the same batch layout. The constructor supplies the receiver and any shared clock key. Each `add()` supplies the correction or ambiguity keys used by that observation, followed by `model`, `measured` and optional `sigma`. Repeated keys reuse a column. The factor lists the receiver, the clock if present, then corrections and ambiguities in first-seen order within each group. Known-base observations cache the base-side range when constructed.

Differential and Satellite Difference factors use ordinary `Pseudorange` and `CarrierPhase` models passed to `add(...)`. `CorrectionPolicy<Model>` subtracts the satellite correction $\delta_s$ (meters) from each residual and supplies its constant derivative $-1$.

$$
r_P=P(p,b_r)-z_P-\delta_s,\qquad
r_L=L(p,b_r,N_s)-z_L-\delta_s.
$$

Base and rover factors can share correction keys and have separate position and clock keys. The base position can carry a survey prior. For `Differential*`, a common clock shift can be absorbed by all $\delta_s$, so anchor one clock or constrain the corrections. For `SatelliteDifference*`, the residual is evaluated at zero receiver clock and the receiver clock is eliminated internally via `ClockElimination` (defaulting to `ClockElimination::Projection`, with `ClockElimination::DoubleDifference` also supported).

The Receiver Difference epoch adds $c\Delta b$ to each single-difference model prediction, with $\Delta b=b_r-b_B$ in seconds.

### 4.2. Clock elimination

`ClockEliminatingMeasurementFactor` builds on the shared raw row evaluator and encapsulates the clock mode, reference covariance, projection weights, and residual/Jacobian transformations. Both the double-difference (`DoubleDifference*`, defaulting to `ClockElimination::DoubleDifference`) and satellite-difference (`SatelliteDifference*`, defaulting to `ClockElimination::Projection`) code and phase factors share this layer and eliminate the common receiver clock using either mode.

```cpp
enum class ClockElimination { DoubleDifference, Projection };
```

Both modes store one observation per satellite and evaluate the same residual and Jacobian rows. Construct the factor with the receiver key (and lever arm for the Arm variant); append each `(model, measured, sigma)` row and, for phase, its ambiguity key. The default mode uses the first observation as a reference.

For **double differences**, group observations by epoch, constellation and frequency. Even at the same frequency, biases between constellations can introduce fractional cycles. Each $z_s$ is **rover minus base** in meters, cancelling the common satellite clock term. Following [RTKLIB’s sign convention](https://github.com/tomojitakasu/RTKLIB/blob/71db0ffa0d9735697c6adfd06fdf766d0e5ce807/src/rtkpos.c#L1032-L1055), both prediction and observation use **reference $j$ minus target $i$** to cancel the receiver clock difference.

`DoubleDifferencePseudorangeFactor` uses one `DifferencedPseudorange` per satellite (Section 2.1). The common evaluator computes the receiver transformation once and evaluates all observations. The clock-eliminating layer subtracts each target from the first row and jointly whitens the resulting rows.

$$
e_i=g_j(p_R)-g_i(p_R)-(z_j-z_i).
$$

For independent single differences with standard deviations $\sigma_s$, the reference variance contributes to every covariance entry. Only a fixed reference may have $\sigma_j=0$.

$$
\Sigma=\operatorname{diag}(\sigma_1^2,\ldots,\sigma_n^2)
+\sigma_j^2\mathbf{1}\mathbf{1}^{\mathsf T}.
$$

For $\sigma_j>0$, `SharedReferenceGaussian` applies the upper-triangular whitener by conditioning on targets in reverse order. It keeps the reference estimate from subsequent rows, whitens the current innovation, and updates the estimate. This uses linear storage and takes linear time per residual or Jacobian column. Whitening mixes rows, so prefer `ReweightScheme::Block` for the correlated batch. With $\sigma_j=0$, `Scalar` can downweight individual targets.

`DoubleDifferenceCarrierPhaseFactor` uses the same shared-reference covariance. Each `add(ambiguityKey, model, measured, sigma)` supplies a `DifferencedCarrierPhase` model, measured value, and sigma on the same frequency. The first call supplies the reference ambiguity. Every observation stores its own rover-minus-base phase in meters and its standard deviation. For a common wavelength,

$$
e_i=g_j(p_R)-g_i(p_R)+\lambda(\Delta N_j-\Delta N_i)-(z_j-z_i).
$$

The released scalar constructor also creates two ordinary `DifferencedCarrierPhase` observations and uses its supplied scalar noise model for the final difference. Only the ambiguity differences are observable. Each row has derivative $+\lambda$ in the shared reference ambiguity column and $-\lambda$ in its target ambiguity column for both standard and `Arm` factors.

In projection mode, let $v_i=1/\sigma_i$. The factor whitens the single-difference residual and Jacobian and applies

$$
P=I-\frac{vv^\mathsf{T}}{v^\mathsf{T}v}.
$$

All sigmas must be positive in this mode. With $M$ observations, reference differencing produces $M-1$ rows and projection produces $M$ rows of rank $M-1$. Both modes produce the same Gaussian information and cost. For robust estimation, `ReweightScheme::Block` applies one weight to the entire whitened epoch, yielding the same result in both modes. `Scalar` applies a separate weight to each transformed row, so the two modes can give different results.

## 5. Antenna coordinates and derivatives

`MeasurementFactor` inherits [`ArmStorage<Arm>`](../../GnssCommon.h). With `Arm = false` the first key is the antenna position (`Point3`) or velocity (`Vector3`) in ECEF. The empty base stores nothing. The factor writes the model gradient directly into the first Jacobian block.

For an `Arm` factor the first key points to the body pose (`Pose3`). Doppler factors also take the body origin's velocity as the second key. Each public `FactorArm` constructor takes a `const gnss::LeverArm& arm`. The factor stores one copy for all rows and exposes it through `const gnss::LeverArm& arm() const`. Its offset $b$ points from the body origin to the antenna phase center in body coordinates (m).

```cpp
template <bool Arm>
struct ArmStorage {};

template <>
struct ArmStorage<true> {
  LeverArm arm_;
};

template <bool Arm>
using PositionState = std::conditional_t<Arm, Pose3, Point3>;
```

### 5.1. Antenna position

Let $T=(R,t)$ map the body frame into the navigation frame. The fixed transform `ecef_T_nav` maps navigation coordinates into ECEF with rotation $Q$ and translation $d$. Omitting it means $Q=I$ and $d=0$. The ECEF antenna position and its Jacobian in GTSAM's local pose coordinates are

$$
p=Q(t+Rb)+d,\qquad
D_Tp=QR\begin{bmatrix}-[b]_\times & I\end{bmatrix}.
$$

```cpp
struct LeverArm {
  Point3 b;                         // b
  std::optional<Pose3> ecef_T_nav;  // (Q, d)
  Vector3 leverVelocity;            // ω × b

  explicit LeverArm(const Point3& offset,  // b
                    const std::optional<Pose3>& nav = std::nullopt);
  LeverArm(const Point3& offset, const Vector3& omega,  // b, ω
           const std::optional<Pose3>& nav = std::nullopt);

  Point3 operator()(const Pose3& pose,                     // T
                    OptionalJacobian<3, 6> H = {}) const;  // D_T p

  Vector3 operator()(const Pose3& pose, const Vector3& velocity,    // T, v_o
                     OptionalJacobian<3, 3> Hrotation = {}) const;  // D_R v_nav
  Vector3 velocityGradient(const Vector3& gradient) const;          // Qᵀa
};
```

The offset-only form sets `leverVelocity` to zero. The same `LeverArm` can serve code, phase and Doppler factors at one epoch. Position measurements use only $b$ and the optional transform.

For a row gradient $g=\partial r/\partial p$, the pose block is $gD_Tp$. A double difference uses $g_j-g_i$ in place of $g$.

### 5.2. Antenna velocity

For known body angular velocity $\omega$ (rad/s), `LeverArm` caches $w=\omega\times b$. Given the body origin's navigation-frame velocity $v_o$, the second overload returns the antenna velocity in the same frame and optionally its rotation derivative.

$$
v_{\mathrm{nav}}=v_o+Rw,\qquad D_Rv_{\mathrm{nav}}=-R[w]_\times.
$$

At insertion, `Epoch<Model>::prepare` rotates the fixed ECEF coefficient $a$ (Section 1.3) into the velocity key's frame. With $g=(Q^\mathsf{T}a)^\mathsf{T}$, the range-rate term is $g v_{\mathrm{nav}}$. The pose and velocity blocks are

$$
H_T=\begin{bmatrix}gD_Rv_{\mathrm{nav}} & 0_{1\times3}\end{bmatrix},
\qquad H_{v_o}=g.
$$

The [pseudorange epoch](../../PseudorangeFactor.h) declares `ArmStates = std::tuple<Pose3>`. Both [Doppler epochs](../../DopplerFactor.h) declare `ArmStates = std::tuple<Pose3, Vector3>`. These argument lists select the corresponding `LeverArm` overload once per batch.

Section 6 omits the suffixes `Factor` and `FactorArm`. Start with the keys in the selected variant's column and append the **additional keys** in the order shown.

## 6. Composition of the public factors

| Factor family | Layout | Model | Additional keys | Standard keys | `Arm` keys |
| --- | --- | --- | --- | --- | --- |
| [`Pseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $b_r$ | `Point3` | `Pose3` |
| [`CarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $b_r,N$ | `Point3` | `Pose3` |
| [`UndifferencedPseudorange`](../../PseudorangeFactor.h) | Batched | `AtmosphericPseudorange` | $b_r,Z,I$ | `Point3` | `Pose3` |
| [`UndifferencedCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `AtmosphericCarrierPhase` | $b_r,Z,I,N$ | `Point3` | `Pose3` |
| [`Doppler`](../../DopplerFactor.h) | Batched | `RangeRate` | $b_{k-1},b_k$ | `Vector3` | `Pose3`, `Vector3` |
| [`SingleDifferenceDoppler`](../../DopplerFactor.h) | Batched | `InterSatRangeRate` | None | `Vector3` | `Pose3`, `Vector3` |
| [`DoubleDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `DifferencedPseudorange` | None | `Point3` | `Pose3` |
| [`DoubleDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `DifferencedCarrierPhase` | $\Delta N_s$ | `Point3` | `Pose3` |
| [`ReceiverDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `DifferencedPseudorange` | $\Delta b$ | `Point3` | `Pose3` |
| [`ReceiverDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `DifferencedCarrierPhase` | $\Delta b,\Delta N_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $\delta_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $\delta_s,N_s$ | `Point3` | `Pose3` |
| [`DifferentialPseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $b_r,\delta_s$ | `Point3` | `Pose3` |
| [`DifferentialCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $b_r,\delta_s,N_s$ | `Point3` | `Pose3` |

The [GNSS factor tables](../../navigation.md#gnss) link to runnable Python guides for constructing and adding observations to each factor family.

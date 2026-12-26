# GNSS factor architecture

Use [`GPSFactor`](../GPSFactor.ipynb) when a receiver provides a position fix directly.
With raw [Global Navigation Satellite System (GNSS)](https://gssc.esa.int/navipedia/index.php/GNSS) observations, the factor graph can estimate receiver clocks and atmospheric delays alongside robot motion; the [navigation tables](../../navigation.md#gnss) map each data configuration to the matching factor family.
This guide assumes familiarity with GNSS observables and factor-graph Jacobians, while the [pseudorange notebook](GnssFactors.ipynb) and [Doppler notebook](DopplerFactors.ipynb) serve as runnable introductions.
The C++ excerpts belong to `gtsam::gnss` (public factors belong to `gtsam`), and eight concrete models distinguish pseudorange, carrier-phase, and range-rate observables by type.
Section 6 summarizes how those models compose into the 14 public factor families.

## 1. Single-receiver models

A [model](../../GnssModels.h) stores fixed per-observation inputs, and its `operator()` evaluates the scalar prediction $h(x)$ and optional Jacobians for the unknown state $x$.
[Satellite ephemerides](https://gssc.esa.int/navipedia/index.php/GPS_Navigation_Message) supply positions and velocities, [clock products](https://gssc.esa.int/navipedia/index.php/Clock_Modelling) supply satellite biases and drifts, and the receiver supplies [code, carrier-phase, and Doppler measurements](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables) at each observation time (or **epoch**).
Constructors generally place shared inputs before observation-specific data, while composed models take their constituent models directly; the abbreviated declarations below list the data constructors and all optional Jacobian arguments.

`geometricRange` takes the satellite position $s$ at transmission and the antenna position $p$ at reception, both in [Earth-centered, Earth-fixed (ECEF) coordinates](https://gssc.esa.int/navipedia/index.php/Transformations_between_ECEF_and_ENU_coordinates), and adds the first-order **[Sagnac correction](https://gssc.esa.int/navipedia/index.php/Satellite_Coordinates_Computation)** for Earth rotation at rate $\Omega$ during signal travel at speed $c$.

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

The unit vector $u=(s-p)/\lVert s-p\rVert$ points from the antenna toward the satellite, so the Sagnac-corrected position derivative is $\partial\rho/\partial p=-u^{\mathsf T}+(\Omega/c)[-s_y,\ s_x,\ 0]$.

### 1.1. `Pseudorange`

The receiver aligns a local replica of the satellite's pseudorandom **ranging code** with the incoming sequence, and multiplying the time shift by $c$ yields an apparent distance called the **[pseudorange](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables)**.
Both receiver and satellite clock biases, $b_r$ and $b_s$, are stored in seconds.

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

Supply satellite coordinates with any orbit corrections already applied, and account for the satellite clock bias exactly once (setting $b_s=0$ if the measurement already includes that correction).
In other words, apply known signal and atmospheric corrections before constructing the model, leaving only the delays estimated by the graph inside the measurement.

### 1.2. `CarrierPhase`

The unknown integer number of whole carrier cycles is the **[ambiguity](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Ambiguity_Fixing)** $N$, which the continuous graph estimates as a `double` in cycles.
Multiplying by the wavelength $\lambda$ converts cycles to meters, so $\partial L/\partial N=\lambda$.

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

  CarrierPhase(CdmaSignal signal,
               const Point3& satellitePosition,
               double satelliteClockBias = 0.0);
  CarrierPhase(FdmaSignal signal, int channel,
               const Point3& satellitePosition,
               double satelliteClockBias = 0.0);

  // L(p, b_r, N)
  double operator()(const Point3& position,                         // p
                    double clockBias,                               // b_r
                    double ambiguity,                               // N
                    OptionalJacobian<1, 3> Hposition = {},          // ∂L/∂p
                    OptionalJacobian<1, 1> Hclock = {},             // ∂L/∂b_r = c
                    OptionalJacobian<1, 1> Hambiguity = {}) const;  // ∂L/∂N = λ
};
```

Because `CarrierPhase` stores $\lambda$ per observation, it supports [multi-frequency batches](https://gssc.esa.int/navipedia/index.php/GPS_Signal_Plan) directly.
In C++, a signal identifier selects the carrier frequency $f$ and the model computes $\lambda=c/f$. A numeric argument supplies the wavelength directly in meters per cycle.

```cpp
// Choose one form for each observation.
phase.add(key, {CdmaSignal::GpsL1, sat}, measured, sigma);
phase.add(key, {FdmaSignal::GlonassG1, channel, sat}, measured, sigma);
phase.add(key, {wavelength, sat}, measured, sigma);
```

For a given `CdmaSignal`, all satellites share the same carrier frequency and use different codes.
The supported signals are GPS L1, L2 and L5, Galileo E1, E5a, E5b, E5 and E6, BeiDou B1I, B1C, B2a, B2b (also B2I) and B3I, and QZSS L1, L2 and L5.
`FdmaSignal` requires the satellite's [signed frequency channel](https://gssc.esa.int/navipedia/index.php/GLONASS_Signal_Plan) $k$ from −7 to 6 because each satellite transmits at $1602+0.5625k$ MHz in G1 and $1246+0.4375k$ MHz in G2.
The GLONASS frequency channel is distinct from the satellite slot number.
The scoped enums prevent accidental conversion to a numeric wavelength and let the compiler check when a channel is required.

Python and MATLAB expose the `With` templates as named constructors. For example, `CarrierPhase::With<CdmaSignal::GpsL1>(sat)` becomes `CarrierPhase.WithGpsL1(sat)`, and `CarrierPhase::With<FdmaSignal::GlonassG1>(channel, sat)` becomes `CarrierPhase.WithGlonassG1(channel, sat)`.

Reuse an ambiguity key while a receiver maintains continuous lock on the same satellite and signal; a [cycle slip](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Cycle-Slip_Detection) starts a new tracking arc with a fresh key, and [integer ambiguity resolution](AmbiguityGraph.ipynb) runs as a separate step.

### 1.3. `RangeRate`

A positive range rate indicates increasing pseudorange (m/s), and clock drift $\dot b$ is measured in seconds per second.
Evaluated at the fixed nominal antenna position $p_0$, satellite velocity $v_s$ and receiver velocity $v$ yield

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

Here $a^{\mathsf T}=\partial\rho/\partial p$ and $q=(\partial\rho/\partial s)v_s-c\dot b_s$.
The constructor precomputes both coefficients at $(s,p_0)$, so the fixed nominal position $p_0$ carries no graph key or Jacobian.

### 1.4. Atmospheric models

Both standalone and [precise point positioning (PPP)](https://gssc.esa.int/navipedia/index.php/Precise_Point_Positioning) factors operate on undifferenced observations, with `AtmosphericPseudorange` and `AtmosphericCarrierPhase` adding the atmospheric delays estimated by PPP.
Apply satellite code and phase bias corrections before constructing these models. See the [undifferenced GNSS factor guide](UndifferencedGnssFactors.ipynb) for usage.
The wet mapping $m_w$ projects the [zenith wet delay](https://gssc.esa.int/navipedia/index.php/Tropospheric_Delay) $Z$ onto the line of sight, while the [ionosphere](https://gssc.esa.int/navipedia/index.php/Ionospheric_Delay) delays code measurements and advances carrier phase.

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

At a single epoch, observations on the same receiver clock can share $b_r$ and $Z$, while code and phase rows from the same satellite also share the slant ionospheric delay $I$ at reference frequency $f_{\mathrm{ref}}$.
Both atmospheric delays are in meters, with each row fixing $m_w$ at its nominal elevation and $\mu=(f_{\mathrm{ref}}/f)^2$ for signal frequency $f$.
Both coefficients default to `1.0` (zenith and reference frequency), and only carrier phase appends the ambiguity variable $N$.

## 2. Differenced models

Differenced range and phase models take the base position, the satellite position at the base time and the satellite position at the rover time, in that order.
Phase models take the signal and any required channel, or the wavelength, before these positions.
All measurements, predictions, and Jacobians follow the same sign convention, namely rover minus base between receivers and reference minus target between satellites.

### 2.1. `DifferencedPseudorange`

`DifferencedPseudorange` predicts the **[rover-minus-base](https://gssc.esa.int/navipedia/index.php/RTK_Fundamentals)** range for one satellite given an unknown rover antenna position $p_R$ and a fixed base position $p_B$.
Even for simultaneous reception, unequal signal travel times mean the satellite transmitted the two signals from distinct positions $s_R$ and $s_B$.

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

Both differenced models share the internal `detail::DifferencedRange` helper, which caches the base range $\rho(s_B,p_B)$.
This means only the rover term contributes to the position Jacobian, while the enclosing factor handles the receiver clock difference.

### 2.2. `DifferencedCarrierPhase`

`DifferencedCarrierPhase` adds the rover-minus-base ambiguity $\Delta N_s=N_{R,s}-N_{B,s}$ in cycles, scaled by the wavelength $\lambda$.
For GPS L1, use `{CdmaSignal::GpsL1, basePosition, satelliteAtBase, satelliteAtRover}` in a C++ factor's `add` call or `DifferencedCarrierPhase.WithGpsL1(basePosition, satelliteAtBase, satelliteAtRover)` in Python and MATLAB.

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

### 2.3. Clock drift elimination for Doppler

In `DoubleDifference` mode, `SingleDifferenceDopplerFactor` subtracts the range rates of two satellites at a single receiver in **reference $j$ minus target $i$** order, cancelling the common receiver clock drift.

$$
h_i(v)=\dot P_j(v,0)-\dot P_i(v,0)=(a_j-a_i)^{\mathsf T}v+(q_j-q_i).
$$

For `SingleDifferenceDopplerFactor` and its `Arm` variant, call
`add(rangeRate, measured, sigma)` once per satellite. Convert each Doppler
shift using its own wavelength and supply its own standard deviation in m/s.
The `DoubleDifference` mode uses the first row as reference and
accounts for the covariance shared by the differences. For Doppler this is
one satellite difference, with no base receiver required.
The default `Projection` mode removes the common receiver drift after whitening
without choosing a reference satellite. A single observation contributes no velocity information.
Both modes retain the individual satellite clock corrections.

## 3. Observations

Each factor's `add(...)` method takes a measurement model containing the fixed satellite inputs, followed directly by the scalar measurement $z$ and an optional standard deviation $\sigma$ (default `1.0`).
Internally, [`Epoch<Model>`](../../GnssEpoch.h) stores these rows as a struct of arrays alongside the optional M-estimator, consolidating epoch storage, sigma validation, and batch noise helpers, while [`GnssModels.h`](../../GnssModels.h) defines Boost serialization for the models.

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

In C++, Python, and MATLAB, pass any per-row keys first, followed by `model`, `measured`, and optional `sigma` (default `1.0`) to `factor.add(...)`.
Python and MATLAB expose the concrete models under `gtsam.gnss`, where each model defines its own constructor defaults.
Every row evaluates the residual $r=h(x)-z$ via `operator()` in the units listed below.

| Receiver measurement | Input units | Stored value $z$ | Units of $z$, $\sigma$ and $r$ |
| --- | --- | --- | --- |
| Pseudorange $P_{\mathrm{obs}}$ | m | $P_{\mathrm{obs}}$ | m |
| Carrier phase $\phi$ | cycles | $\lambda\phi$ | m |
| Doppler shift $f_D$ | Hz | $-\lambda f_D$ | m/s |

In the factor graph, **only ambiguity variables $N$ and $\Delta N$ are expressed in cycles**, and the models convert them to meters internally.

## 4. Measurement factors

[`MeasurementFactor`](../../GnssMeasurementFactor.h) derives directly from `NoiseModelFactor` and owns the stored epoch, graph keys, and raw residual and Jacobian evaluation.
Its leading keys supply the antenna state either directly or through a body pose and fixed offset (`Arm = true`, Section 5), while the remaining keys bind the remaining model arguments.

| Row layout | Storage and key binding | Weighting |
| --- | --- | --- |
| Epoch batch | Struct-of-arrays epoch (`Epoch<Model>`) with shared keys and optional per-row keys | Independent observation sigmas and optional robust weighting (`Diagonal` or `IndependentRobust`) |
| Clock-eliminating epoch | The same raw rows, with a dedicated intermediate factor layer | Correlated double-difference covariance or weighted projection, with `SharedClockRobust` for per-satellite weights |

```cpp
template <class Model, bool Arm, class States, class Clocks, class Policy>
class MeasurementFactor;
```

`Policy` selects the row layout and epoch preparation, while every concrete GNSS factor exposes the uniform `NoiseModelFactor` interface (`unwhitenedError`, `whitenedError`, `error`, `linearize`, `noiseModel`, and `cloneWithNewNoiseModel`) so graph algorithms such as GNC can replace noise models consistently.
Under `GTSAM_ALLOW_DEPRECATED_SINCE_V43`, single-observation 4.3 constructors populate a one-row batch with the caller-supplied `SharedNoiseModel`; calling `addIndependent()` appends rows and rebuilds the independent noise model for every non-eliminating batch.

### 4.1. Epoch batches

`DopplerFactor` stores `RangeRate` rows in an internal `Epoch<RangeRate>` via `add(model, measured, sigma)`.
The epoch stores the interval $\Delta t$ once and computes receiver clock drift from consecutive clock biases.
This means the factor shares the exact same clock keys used by range and phase factors.

$$
\dot b_r=\frac{b_k-b_{k-1}}{\Delta t}.
$$

Clock keys are ordered chronologically (previous, then current), and the epoch caches $c/\Delta t$ with derivatives $-c/\Delta t$ and $+c/\Delta t$ so each `RangeRate` row shares the same drift.
The factor evaluates the antenna state and clock drift once per batch; weighting divides each residual $r_i$ by $\sigma_i$ and applies an optional M-estimator independently per row.

`CarrierPhaseFactor` shares the receiver and clock keys across rows, and each `add(ambiguityKey, model, measured, sigma)` binds one phase measurement in meters to an ambiguity key in cycles.
The PPP factors additionally share a zenith wet delay key, with code calling `add(slantIonoKey, model, measured, sigma)` and phase calling `add(slantIonoKey, ambiguityKey, model, measured, sigma)`.
Multiple signals from the same satellite can share one slant ionosphere key while each row stores its own wet mapping and ionospheric coefficient.

All four differential families (`DoubleDifference`, `ReceiverDifference`, `SatelliteDifference`, and `Differential`) share this batch layout.
The constructor takes the receiver key and any shared clock key, while each `add()` call appends the observation's correction or ambiguity keys followed by `model`, `measured`, and optional `sigma`.
Repeated keys reuse their existing column, producing the key order receiver, optional clock, corrections, and ambiguities (each in first-seen order). A keyed antenna offset follows all row keys as a single three-column block.
For known-base models, the base-side range is cached at construction time.

`Differential` and `SatelliteDifference` take ordinary `Pseudorange` and `CarrierPhase` models via `add(...)`, and `CorrectionPolicy<Model>` subtracts the satellite correction $\delta_s$ (meters) from each residual with constant derivative $-1$:

$$
r_P=P(p,b_r)-z_P-\delta_s,\qquad
r_L=L(p,b_r,N_s)-z_L-\delta_s.
$$

Base and rover factors can share correction keys while keeping separate position and clock keys, with a survey prior optionally anchoring the base position.
For `Differential*`, shifting every $\delta_s$ by a constant cancels a uniform receiver-clock shift, so anchor one clock or constrain the corrections.
For `SatelliteDifference*`, each residual is evaluated at zero receiver clock and the clock is eliminated internally via `ClockElimination` (defaulting to `DoubleDifference`, with `Projection` also supported).
By contrast, the `ReceiverDifference` epoch adds $c\Delta b$ directly to each single-difference prediction, where $\Delta b=b_r-b_B$ is in seconds.

(gnss-clock-elimination)=
### 4.2. Clock elimination

`ClockEliminatingMeasurementFactor` extends the shared raw row evaluator with the clock-elimination mode, reference covariance, projection weights, and residual/Jacobian transforms.
Both `DoubleDifference*` and `SatelliteDifference*` reuse this layer for code and phase, defaulting to `ClockElimination::DoubleDifference` with `ClockElimination::Projection` also supported.
[Single-difference Doppler](SingleDifferenceDopplerFactors.ipynb) uses the same layer to eliminate receiver clock drift.
Both Doppler variants default to projection. Call `add(rangeRate, measured, sigma)` once per satellite, with the measured rate and sigma in m/s.

```cpp
enum class ClockElimination { DoubleDifference, Projection };
```

Both modes store one row per satellite and evaluate the same raw residual and Jacobian rows.
Require at least two observations per batch. For a single satellite, reference differencing produces zero rows and projection produces one zero row.
Construct the factor with the receiver key (plus `LeverArm` for `Arm` variants), then append each `(model, measured, sigma)` row and, for phase, its ambiguity key; in reference-differencing mode, the first observation becomes the reference.

For **double differences**, group observations by epoch, constellation, and frequency, because inter-constellation biases introduce fractional cycles even at identical carrier frequencies.
Each observation $z_s$ is **rover minus base** in meters, which cancels the common satellite clock term.
Following [RTKLIB's sign convention](https://github.com/tomojitakasu/RTKLIB/blob/71db0ffa0d9735697c6adfd06fdf766d0e5ce807/src/rtkpos.c#L1032-L1055), both prediction and measurement take **reference $j$ minus target $i$** to cancel the receiver clock difference.

`DoubleDifferencePseudorangeFactor` stores one `DifferencedPseudorange` per satellite (Section 2.1).
The shared evaluator computes the receiver transformation once and evaluates all rows, after which the clock-eliminating layer subtracts each target from the first row and jointly whitens the result.

$$
e_i=g_j(p_R)-g_i(p_R)-(z_j-z_i).
$$

For independent single differences with standard deviations $\sigma_s$, the reference variance appears in every entry of the covariance matrix, and only a fixed reference may set $\sigma_j=0$.

$$
\Sigma=\operatorname{diag}(\sigma_1^2,\ldots,\sigma_n^2)
+\sigma_j^2\mathbf{1}\mathbf{1}^{\mathsf T}.
$$

For $\sigma_j>0$, `SharedReferenceGaussian` applies the upper-triangular whitener by conditioning on targets in reverse order, tracking the reference estimate from subsequent rows and whitening each innovation in linear time and storage.

`DoubleDifferenceCarrierPhaseFactor` reuses the same shared-reference covariance.
Each `add(ambiguityKey, model, measured, sigma)` appends a `DifferencedCarrierPhase` model, rover-minus-base phase in meters, and standard deviation, with the first call designating the reference ambiguity.
With per-observation wavelength $\lambda_i$ (identical for CDMA signals in the same band, and distinct per frequency channel for GLONASS FDMA), each residual is

$$
e_i=g_j(p_R)-g_i(p_R)+\lambda_j\Delta N_j-\lambda_i\Delta N_i-(z_j-z_i).
$$

The deprecated 4.3 scalar constructor likewise creates two `DifferencedCarrierPhase` rows and retains its caller-supplied scalar noise model for the single difference.
Because each ambiguity is scaled by its own signal wavelength, each row carries derivative $+\lambda_j$ in the shared reference column and $-\lambda_i$ in its target column for both standard and `Arm` variants.
Adding the same distance $d$ to every phase leaves all double differences unchanged and adds $d/\lambda_i$ cycles to each $\Delta N_i$.
If the rest of the graph leaves this direction unconstrained, anchor one reference ambiguity.
With a common wavelength, the shift cancels in the unweighted cycle differences that `AmbiguityGraph` resolves.
With distinct wavelengths (GLONASS FDMA) it does not, so keep ambiguities from different channels float.

In projection mode, let $v_i=1/\sigma_i$; the factor whitens every single-difference residual and Jacobian row and applies

$$
P=I-\frac{vv^\mathsf{T}}{v^\mathsf{T}v}.
$$

Every $\sigma_i$ must be strictly positive in projection mode.
For $M$ observations, reference differencing produces $M-1$ rows while projection produces $M$ rows of rank $M-1$, yet both modes yield identical Gaussian information and cost.

**Robust weighting.** With `ReweightScheme::Block` (the default for Huber and Cauchy), `DoubleDifference*` and `SatelliteDifference*` eliminate the clock first. Both modes then compute one weight from the norm of the factor's whitened residual vector.
A single outlier can therefore reduce the influence of every satellite in that batch while preserving their relative weights.

`Scalar` gives each satellite its own weight. The eliminated rows mix satellites, so `SharedClockRobust` recovers each residual $r_i$ up to the common clock $b$ and minimizes

$$
\min_b\sum_i\rho\left(\frac{r_i-b}{\sigma_i}\right).
$$

It then eliminates the clock again with the weights found at that minimum. The result depends neither on the mode nor on the choice of reference, and matches an explicit clock that is local to the factor and has no prior.
Huber has a single minimum. Cauchy and other redescending losses can have several, so the fit starts at the satellite whose clock gives the lowest loss.
A loss that reaches zero weight, such as Tukey, removes a satellite completely. A correction or ambiguity that only this satellite observes then needs a prior or another factor.
With a fixed reference ($\sigma_j=0$), each whitened row already corresponds to one target and gets its own weight.

Keep the clock explicit with `ReceiverDifference*` or `Differential*` to share it between code and phase or to link it across epochs.

## 5. Antenna coordinates and derivatives

`MeasurementFactor` inherits [`ArmStorage<Arm>`](../../GnssCommon.h).
When `Arm = false`, the empty base adds no storage, the first key represents the ECEF antenna position (`Point3`) or velocity (`Vector3`), and the factor writes the model gradient directly into the first Jacobian block.
When `Arm = true`, the first key holds the body pose (`Pose3`), Doppler factors add the body origin's velocity as the second key, and every `FactorArm` constructor stores one `gnss::LeverArm` (exposed via `arm()`) whose body-frame offset $b$ points from the body origin to the [antenna phase center](https://gssc.esa.int/navipedia/index.php/Receiver_Antenna_Phase_Centre) in meters.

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

Let $T=(R,t)$ map the body frame into the navigation frame, and let the fixed transform `ecef_T_nav` map navigation coordinates into ECEF with rotation $Q$ and translation $d$ (omitting it sets $Q=I$ and $d=0$).
In GTSAM's local pose coordinates, the ECEF antenna position and its Jacobian are

$$
p=Q(t+Rb)+d,\qquad
D_Tp=QR\begin{bmatrix}-[b]_\times & I\end{bmatrix}.
$$

```cpp
struct LeverArm {
  Point3 b;                         // b
  std::optional<Pose3> ecef_T_nav;  // (Q, d)
  Vector3 leverVelocity;            // ω × b for a fixed offset
  std::optional<Key> offsetKey;
  Vector3 angularVelocity;          // ω for a keyed offset

  explicit LeverArm(Key key, const std::optional<Pose3>& nav = std::nullopt);
  LeverArm(Key key, const Vector3& omega,
           const std::optional<Pose3>& nav = std::nullopt);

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

Use a Point3 for a fixed offset or its key for calibration. The batch reads
the current offset from `Values` once per evaluation. Reuse the same key
across epochs for a rigid installation. Pass the body rate for Doppler
during turns. Omitting the rate assumes zero rotational velocity.
The position derivative with respect to the offset is $QR$.
For a row position gradient $g=\partial r/\partial p$, the pose Jacobian block is $gD_Tp$; a double difference substitutes $g_j-g_i$ for $g$.

### 5.2. Antenna velocity

For fixed offsets and a known body angular velocity $\omega$ (rad/s), `LeverArm` caches $w=\omega\times b$.
For a keyed offset the batch recomputes $w$ at the current estimate.
Its antenna velocity derivative with respect to the offset is $R[\omega]_\times$.
From the body origin's navigation-frame velocity $v_o$, the second `operator()` overload returns the antenna velocity in the same frame and optionally its rotation derivative.

$$
v_{\mathrm{nav}}=v_o+Rw,\qquad D_Rv_{\mathrm{nav}}=-R[w]_\times.
$$

At insertion time, `Policy::prepare` rotates the fixed ECEF coefficient $a$ (Section 1.3) into the velocity key's frame.
With $g=(Q^\mathsf{T}a)^\mathsf{T}$, the range-rate term equals $g v_{\mathrm{nav}}$, yielding the pose and velocity Jacobian blocks.

$$
H_T=\begin{bmatrix}gD_Rv_{\mathrm{nav}} & 0_{1\times3}\end{bmatrix},
\qquad H_{v_o}=g.
$$

The [pseudorange epoch](../../PseudorangeFactor.h) declares `ArmStates = std::tuple<Pose3>`, while both [Doppler epochs](../../DopplerFactor.h) declare `ArmStates = std::tuple<Pose3, Vector3>`, selecting the matching `LeverArm` overload once per batch.
In Section 6, the table omits the `Factor` and `FactorArm` suffixes; start with the leading state keys in the selected variant's column and append the additional keys in the listed order.

## 6. Composition of the public factors

| Factor family | Layout | Model | Additional keys | Standard keys | `Arm` keys |
| --- | --- | --- | --- | --- | --- |
| [`Pseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $b_r$ | `Point3` | `Pose3` |
| [`CarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $b_r,N$ | `Point3` | `Pose3` |
| [`UndifferencedPseudorange`](../../PseudorangeFactor.h) | Batched | `AtmosphericPseudorange` | $b_r,Z,I$ | `Point3` | `Pose3` |
| [`UndifferencedCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `AtmosphericCarrierPhase` | $b_r,Z,I,N$ | `Point3` | `Pose3` |
| [`Doppler`](../../DopplerFactor.h) | Batched | `RangeRate` | $b_{k-1},b_k$ | `Vector3` | `Pose3`, `Vector3` |
| [`SingleDifferenceDoppler`](../../DopplerFactor.h) | Batched | `RangeRate` | Eliminated | `Vector3` | `Pose3`, `Vector3` |
| [`DoubleDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `DifferencedPseudorange` | None | `Point3` | `Pose3` |
| [`DoubleDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `DifferencedCarrierPhase` | $\Delta N_s$ | `Point3` | `Pose3` |
| [`ReceiverDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `DifferencedPseudorange` | $\Delta b$ | `Point3` | `Pose3` |
| [`ReceiverDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `DifferencedCarrierPhase` | $\Delta b,\Delta N_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferencePseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $\delta_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferenceCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $\delta_s,N_s$ | `Point3` | `Pose3` |
| [`DifferentialPseudorange`](../../PseudorangeFactor.h) | Batched | `Pseudorange` | $b_r,\delta_s$ | `Point3` | `Pose3` |
| [`DifferentialCarrierPhase`](../../CarrierPhaseFactor.h) | Batched | `CarrierPhase` | $b_r,\delta_s,N_s$ | `Point3` | `Pose3` |

The [GNSS factor tables](../../navigation.md#gnss) link to runnable Python guides for constructing and adding observations to each factor family.

## 7. Simulate measurements along a trajectory

`GnssScenarioRunner` generates code, phase, and range-rate observations using the measurement models described above. A simulation combines nominal circular [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) orbits, a local ENU frame, and one or more antenna trajectories derived from `Scenario` objects. Each supported carrier band has its own ambiguity and frequency-dependent ionospheric delay. The same trajectory can supply IMU measurements through `ScenarioRunner`.

The [GNSS scenario runner guide](GnssScenarioRunner.ipynb) explains how to set the local origin and read measurements and truth records. The [GNSS scenario example](../../../../python/gtsam/examples/navigation/gnss/GnssScenarioExample.ipynb) shows how a cycle slip and a tracking outage affect a moving antenna.

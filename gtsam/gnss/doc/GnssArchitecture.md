# GNSS factor architecture

Use [`GPSFactor`](GPSFactor.ipynb) when a receiver provides a position fix directly.
With raw [Global Navigation Satellite System (GNSS)](https://gssc.esa.int/navipedia/index.php/GNSS) observations, the factor graph can estimate receiver clocks and atmospheric delays alongside robot motion; the [GNSS tables](../gnss.md) map each data configuration to the matching factor family.
This guide assumes familiarity with GNSS observables and factor-graph Jacobians, while the [pseudorange notebook](GnssFactors.ipynb) and [Doppler notebook](DopplerFactors.ipynb) serve as runnable introductions.
The C++ excerpts belong to `gtsam::gnss` (public factors belong to `gtsam`), and eight concrete models distinguish pseudorange, carrier-phase, and range-rate observables by type.
Section 6 summarizes how those models compose into the 16 public factor families.

## 1. Single-receiver models

A [model](../GnssModels.h) stores fixed per-observation inputs, and its `operator()` evaluates the scalar prediction $h(x)$ and optional Jacobians for the unknown state $x$.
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
The [GNSS guide](../gnss.md#gnss-corrections) lists these corrections and their sizes.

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

### 1.5. `TransmitterRangeRate`

`RangeRate` fixes the receiver position, which suits GNSS satellites because their range rate hardly depends on it.
`TransmitterRangeRate` keeps the position $p$ variable, for satellites in low Earth orbit and transmitters on the ground.
Such a transmitter may have an unknown clock and a roughly known orbit, so the model also accepts an unknown part $\delta$ of its clock drift and six orbit corrections $\theta$ in meters:

$$
h_D(p,v,\dot b_r,\delta,\theta)=\dot\rho(s+S\theta,v_s+\dot S\theta,p,v)+c(\dot b_r-\dot b_s-\delta).
$$

```cpp
struct TransmitterRangeRate {
  Point3 position;    // s
  Vector3 velocity;   // v_s
  double clockDrift;  // ḃ_s
  Matrix6 partials;   // S above Ṡ, zero without withOrbitCorrections()

  explicit TransmitterRangeRate(const Point3& position,
                                const Vector3& velocity = Vector3::Zero(),
                                double clockDrift = 0.0);

  TransmitterRangeRate withOrbitCorrections(double elapsed) const;

  // h_D(p, v, ḃ_r). Another overload also takes δ and θ.
  double operator()(const Point3& receiver,                      // p
                    const Vector3& receiverVelocity,             // v
                    double receiverDrift,                        // ḃ_r
                    OptionalJacobian<1, 3> Hreceiver = {},       // ∂h_D/∂p
                    OptionalJacobian<1, 3> HreceiverVelocity = {},     // ∂h_D/∂v
                    OptionalJacobian<1, 1> HreceiverDrift = {}) const; // ∂h_D/∂ḃ_r = c
};
```

`withOrbitCorrections()` describes the errors of a nearly circular orbit by $\theta=(l,a,e_1,e_2,i_1,i_2)$.
While the satellite turns by the angle $u$ around the Earth, they move it by

$$
\begin{aligned}
\text{along the track:}\quad&l-\tfrac32 a u-2e_1\sin u+2e_2\cos u,\\
\text{radially:}\quad&a+e_1\cos u+e_2\sin u,\\
\text{across the track:}\quad&i_1\cos u+i_2\sin u.
\end{aligned}
$$

This solves the Clohessy-Wiltshire equations for the relative motion of two satellites, so $\theta$ stays constant during a pass.

The range rate $\dot\rho$ comes from `geometricRangeRate`, which differentiates the range with respect to the reception time.
The transmitter moves while the signal travels, so with the range gradients $g_s$ and $g_p$ at the transmitter and the receiver,

$$
\dot\rho=\frac{g_sv_s+g_pv}{1+g_sv_s/c}.
$$

`RangeRate` leaves out the denominator, which changes the rate by at most 2.4 mm/s for GPS but by about 15 cm/s for a satellite at a height of 550 km.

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

`SingleDifferenceDopplerFactor` subtracts the range rates of two satellites at a single receiver in **reference $j$ minus target $i$** order, cancelling the common receiver clock drift.

$$
h_i(v)=\dot P_j(v,0)-\dot P_i(v,0)=(a_j-a_i)^{\mathsf T}v+(q_j-q_i).
$$

For `SingleDifferenceDopplerFactor` and its `Arm` variant, call
`add(rangeRate, measured, sigma)` once per satellite. Convert each Doppler
shift using its own wavelength and supply its own standard deviation in m/s.
The first row supplies the reference. Subtracting each target cancels receiver drift
while retaining each satellite clock correction. The noise model accounts for the
shared reference. A single satellite produces no rows. No base receiver is needed.

## 3. Observations

Each factor's `add(...)` method takes a measurement model containing the fixed satellite inputs, followed directly by the scalar measurement $z$ and an optional standard deviation $\sigma$ (default `1.0`).
Internally, [`Epoch<Model>`](../GnssEpoch.h) stores these rows as a struct of arrays alongside the optional M-estimator, consolidating epoch storage, sigma validation, and batch noise helpers, while [`GnssModels.h`](../GnssModels.h) defines Boost serialization for the models.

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

[`MeasurementFactor`](../GnssMeasurementFactor.h) derives directly from `NoiseModelFactor` and owns the stored epoch, graph keys, and raw residual and Jacobian evaluation.
The five receiver bases in Section 5 supply the antenna state and its derivatives.
The remaining keys bind shared scalars such as the receiver clock and per-observation variables such as ambiguities.

```cpp
template <class Model, class States, class SharedScalars, class Policy,
          class Rows = IndependentRows>
class MeasurementFactor;
```

`SharedScalars` lists the types of the scalar variables common to every observation, including the zenith wet delay for PPP.
`Policy::sharedValues()` combines their values once per batch and returns the corresponding derivative coefficients.
`Policy::predict()` evaluates each observation with its own model and row-specific keys.
The `Rows` helper determines the residual dimension, the noise model and the transformation applied before whitening.

| Helper | Residuals for $M$ observations | Weighting |
| --- | --- | --- |
| `IndependentRows` | $M$ raw rows | Independent sigmas with optional robust weighting |
| `ReferenceDifferences` | $\max(0,M-1)$ differences | Shared reference covariance, with `SharedClockRobust` for per-satellite weights |

Both helpers use the same `Epoch<Model>` and key bindings.
The factor applies the helper once to the raw error vector or to all columns of the augmented system $[A \mid -r]$.
This keeps the reference sign consistent across the residual, receiver derivatives and satellite-specific derivatives.
An empty batch or a reference without targets contributes no information. Its linearization retains the factor's keys and column widths.

Every concrete GNSS factor exposes the `NoiseModelFactor` interface, including `cloneWithNewNoiseModel`, so graph algorithms such as GNC can replace noise models.
With `GTSAM_ALLOW_DEPRECATED_SINCE_V43`, single-observation constructors retain their supplied noise model until the next observation extends the batch.

### 4.1. Epoch batches

`DopplerFactor` stores `RangeRate` rows in an internal `Epoch<RangeRate>` via `add(model, measured, sigma)`.
The Doppler policy stores the interval $\Delta t$ and computes receiver clock drift from consecutive clock biases.
This means the factor shares the exact same clock keys used by range and phase factors.

$$
\dot b_r=\frac{b_k-b_{k-1}}{\Delta t}.
$$

Clock keys are ordered chronologically (previous, then current), and the policy caches $c/\Delta t$ with derivatives $-c/\Delta t$ and $+c/\Delta t$ so each `RangeRate` row shares the same drift.
The factor evaluates the antenna state and clock drift once per batch; weighting divides each residual $r_i$ by $\sigma_i$ and applies an optional M-estimator independently per row.

`CarrierPhaseFactor` shares the receiver and clock keys across rows, and each `add(ambiguityKey, model, measured, sigma)` binds one phase measurement in meters to an ambiguity key in cycles.
The PPP factors additionally share a zenith wet delay key, with code calling `add(slantIonoKey, model, measured, sigma)` and phase calling `add(slantIonoKey, ambiguityKey, model, measured, sigma)`.
Multiple signals from the same satellite can share one slant ionosphere key while each row stores its own wet mapping and ionospheric coefficient.

All four differential families (`DoubleDifference`, `ReceiverDifference`, `SatelliteDifference`, and `Differential`) share this batch layout.
The constructor takes the receiver key and any shared clock key, while each `add()` call appends the observation's correction or ambiguity keys followed by `model`, `measured`, and optional `sigma`.
Repeated keys reuse their existing column, producing the key order receiver, optional clock, corrections, and ambiguities (each in first-seen order).
For known-base models, the base-side range is cached at construction time.

`Differential` and `SatelliteDifference` take ordinary `Pseudorange` and `CarrierPhase` models via `add(...)`, and `CorrectionPolicy<Model>` subtracts the satellite correction $\delta_s$ (meters) from each residual with constant derivative $-1$:

$$
r_P=P(p,b_r)-z_P-\delta_s,\qquad
r_L=L(p,b_r,N_s)-z_L-\delta_s.
$$

Base and rover factors can share correction keys while keeping separate position and clock keys, with a survey prior optionally anchoring the base position.
For `Differential*`, shifting every $\delta_s$ by a constant cancels a uniform receiver-clock shift, so anchor one clock or constrain the corrections.
For `SatelliteDifference*`, each residual is evaluated at zero receiver clock before taking reference-minus-target differences.
By contrast, the `ReceiverDifference` epoch adds $c\Delta b$ directly to each single-difference prediction, where $\Delta b=b_r-b_B$ is in seconds.

(gnss-clock-elimination)=
### 4.2. Clock elimination

`ReferenceDifferences` applies the same reference-minus-target transform to residuals and Jacobians for code, phase and [single-difference Doppler](SingleDifferenceDopplerFactors.ipynb).
Construct the batch with the receiver key or keys, a `LeverArm` for Arm variants and an optional robust estimator.
Call `add` once per satellite with its model, measurement and standard deviation, including any correction and ambiguity keys.
The first observation is the reference. For $M$ observations, `epoch().size()` is $M$ and `dim()` is $\max(0,M-1)$. At least two observations are needed to constrain the state.

For **double differences**, group observations by epoch, constellation, and frequency, because inter-constellation biases introduce fractional cycles even at identical carrier frequencies.
Each observation $z_s$ is **rover minus base** in meters, which cancels the common satellite clock term.
Following [RTKLIB's sign convention](https://github.com/tomojitakasu/RTKLIB/blob/71db0ffa0d9735697c6adfd06fdf766d0e5ce807/src/rtkpos.c#L1032-L1055), both prediction and measurement take **reference $j$ minus target $i$** to cancel the receiver clock difference.

`DoubleDifferencePseudorangeFactor` stores one `DifferencedPseudorange` per satellite (Section 2.1).
The receiver base evaluates the antenna state once. The helper subtracts each target from the first row, and the factor whitens the differences jointly.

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

With positive independent observation sigmas, changing the reference preserves Gaussian cost and information.
The noise model also retains the covariance determinant for comparing Gaussian likelihoods with different noise levels.
For satellite diagnostics, let `d = factor.unwhitenedError(values)`. In Python, `r = np.r_[0., -d]` recovers one residual per satellite relative to the reference, in meters or m/s.
To recover the former centered residuals, subtract `np.average(r, weights=1 / sigmas**2)` from `r`, then divide by `sigmas` only if standardized coordinates are needed.

**Robust weighting.** With `ReweightScheme::Block` (the default for Huber and Cauchy), `DoubleDifference*` and `SatelliteDifference*` eliminate the clock first. The factors then compute one weight from the norm of the factor's whitened residual vector.
A single outlier can therefore reduce the influence of every satellite in that batch while preserving their relative weights.

`Scalar` gives each satellite its own weight. The eliminated rows mix satellites, so `SharedClockRobust` recovers each residual $r_i$ up to the common clock $b$ and minimizes

$$
\min_b\sum_i\rho\left(\frac{r_i-b}{\sigma_i}\right).
$$

It then eliminates the clock again with the weights found at that minimum. The result is independent of the choice of reference, and matches an explicit clock that is local to the factor and has no prior.
Huber has a single minimum. Cauchy and other redescending losses can have several, so the fit starts at the satellite whose clock gives the lowest loss.
A loss that reaches zero weight, such as Tukey, removes a satellite completely. A correction or ambiguity that only this satellite observes then needs a prior or another factor.
With a fixed reference ($\sigma_j=0$), each whitened row already corresponds to one target and gets its own weight.

Keep the clock explicit with `ReceiverDifference*` or `Differential*` to share it between code and phase or to link it across epochs.

### 4.3. Construction, cloning and noise models

Construction starts with the shared receiver keys and includes one `add()` call per observation.
During construction, each addition binds the observation keys and derives the active noise model from the input sigmas and estimator.
Finish construction before sharing the factor, inserting it into a graph or using it for evaluation or linearization.
After construction, use only const operations. The original factor follows this convention without a separate finalization call or a state change on first use.

Every GNSS measurement factor implements `clone()` with `return cloneBatch(*this);`.
The helper copies the concrete type and disables `add()` on the copy, leaving the source untouched.
This also covers graph cloning, rekeying and `NoiseModelFactor::cloneWithNewNoiseModel()`, which calls `clone()` before replacing the weights.
An ordinary C++ copy preserves the source’s construction state. A shared pointer aliases the same object.

`equals()` compares the measurements, keys, receiver configuration and active noise model independently of construction state.
An ordinary clone and a clone with equivalent weights compare equal to the original.
The epoch retains the input sigmas and estimator even after reweighting. See the [worked example](../gnss.md#active-weights-and-original-observations) for rebuilding a batch.

### 4.4. Observation keys and graph columns

The factor stores the shared constructor keys first, then distinct keys for each observation role in first-seen order.
For example, three phase observations with (correction, ambiguity) pairs `(3, 4)`, `(5, 6)` and `(3, 6)` contribute four columns in key order `3, 5, 4, 6`.
`BatchKeySlots` stores each observation's offsets within those groups. `observationKeys(2)` looks up the current keys and returns `[3, 6]`.
This lookup follows rekeying and stays valid when an earlier group grows. The returned vector owns its keys.

A policy can make its last `optionalKeyCount` keys optional, as the Doppler position factors do for the clock drift and the orbit corrections of a transmitter.
Internally, `omittedKey` takes the place of a key that `add()` left out. It has no graph column, and its variable is zero.

Observation variables are doubles by default. A policy with a vector among them replaces the types `RowValues` and `RowDerivatives` with tuples, from which the batch takes the width of each column block.

Observation policies derived from `EpochPolicyBase` inherit a generic key label and allow reuse within a role.
Implement `rowKeyName(role)` to label printed keys and `checkKeys(first, next)` to restrict reuse after the first observation.
For example, `DoubleDifferencePhasePolicy` checks that every target ambiguity differs from the reference ambiguity. It allows two targets to use the same key.
See the [role table and examples](../gnss.md#keys-for-each-observation) for the order expected by each factor.

### Saved batches

GNSS measurement factors support round trips with the current format only.
The reader checks each factor’s Boost class version before loading its data and rejects any mismatch.
To use observations saved with an older format, rebuild the factors from the original inputs.

Boost archives and Python pickles preserve the observations, their key bindings, the active noise model and the receiver configuration.
Doppler observations store velocity gradients in ECEF. Standalone Doppler factors also store the epoch interval.
A restored clone still rejects `add()`. Treat factors restored as part of a graph as immutable.

## 5. Antenna coordinates and derivatives

`MeasurementFactor` stores the optional navigation-to-ECEF transform once per epoch and exposes it through `ecefTnav()`.
The receiver base fixes the leading variables of the factor and implements `antennaState()`.
The common evaluator calls this virtual method once before the satellite loop. Residual evaluation passes a null Jacobian pointer.
For linearization, each satellite gradient multiplies the fixed-size derivative blocks returned by that same method.
For constrained noise, the factor delegates directly to `NoiseModelFactor::linearize()` before assembling any rows.
This evaluates the batch once and preserves the hard constraints in the resulting Jacobian factor.

| Receiver base | Leading variables | Antenna state | Derivative blocks |
| --- | --- | --- | --- |
| `PositionMeasurementFactor` | `Point3` | Antenna position in ECEF | $3 \times 3$ |
| `PoseMeasurementFactor` | `Pose3` | Antenna position in ECEF | $3 \times 6$ |
| `VelocityMeasurementFactor` | `Vector3` | Antenna velocity in ECEF | $3 \times 3$ |
| `PoseVelocityMeasurementFactor` | `Pose3`, `Vector3` | Antenna velocity in ECEF | $3 \times 6$, $3 \times 3$ |
| `PositionVelocityMeasurementFactor` | `Point3`, `Vector3` | Antenna position and velocity in ECEF | $6 \times 3$, $6 \times 3$ |

A policy whose model needs both position and velocity sets `antennaDimension` to 6. The antenna state then holds the position followed by the velocity.
`PoseVelocityMeasurementFactor` supports such policies too, with $6 \times 6$ and $6 \times 3$ derivative blocks.

Only the two pose bases store a [`LeverArm`](../GnssCommon.h). Its offset $b$ points from the body origin to the antenna phase center in body coordinates, in meters.
All `FactorArm` classes inherit `arm()` from their pose base.

**Migrating custom factors.** Replace the former `MeasurementFactor<Model, Arm, ...>` base with the receiver base that matches the physical variables.
Pass the observation model, shared scalar tuple, prediction policy and optional row helper in that order. The receiver base supplies the state tuple.
The default `sharedValues()` handles either an eliminated clock or one explicit clock bias. Override it for a different set of shared variables.
The two Doppler variants below take the same leading variables but have different clock keys and row layouts.

```cpp
// Inside gtsam::gnss, with DopplerFactor.h included for the clock policy.
// The ordinary batch uses two clock biases.
using BodyRate = PoseVelocityMeasurementFactor<RangeRate>;

// Differencing removes both clock keys and leaves the pose and velocity.
using DifferencedBodyRate = PoseVelocityMeasurementFactor<
    RangeRate, std::tuple<>, RangePolicy<RangeRate, 0, true>,
    ReferenceDifferences>;
```

Rebuild downstream binaries after changing the receiver hierarchy.
The concrete factor constructors and key order stay the same.

**Taking the address of `add()` in C++.** Ordinary calls to `factor.add(model, measured, sigma)` are unchanged.
`SingleDifferenceDopplerFactor`, `DoubleDifferencePseudorangeFactor` and their `Arm` variants now inherit `add()` as a member template.
If you wrote `auto method = &Factor::add;`, specify the pointer type so the compiler can select the template specialization.

```cpp
#include <gtsam/gnss/DopplerFactor.h>

using Factor = gtsam::SingleDifferenceDopplerFactor;
using Model = gtsam::gnss::RangeRate;
using Method = void (Factor::*)(const Model&, double, double);
Method method = &Factor::add;
```

For either double-difference pseudorange variant, use the corresponding factor class and `gtsam::gnss::DifferencedPseudorange` as the model.

### 5.1. Antenna position

Let $T=(R,t)$ map the body frame into the navigation frame, and let the fixed transform `ecef_T_nav` map navigation coordinates into ECEF with rotation $Q$ and translation $d$ (omitting it sets $Q=I$ and $d=0$).
For an antenna position key $x$, the factor evaluates the range model at $p=Qx+d$ and maps its row gradient $g$ to $gQ$.
For a body pose key, the lever arm first computes $t+Rb$ in the navigation frame. The ECEF antenna position and its Jacobian in GTSAM's local pose coordinates are

$$
p=Q(t+Rb)+d,\qquad
D_Tp=QR\begin{bmatrix}-[b]_\times & I\end{bmatrix}.
$$

```cpp
struct LeverArm {
  Point3 b;
  Vector3 leverVelocity;  // ω × b

  explicit LeverArm(const Point3& offset);
  LeverArm(const Point3& offset, const Vector3& omega);

  Point3 operator()(const Pose3& pose,                     // T
                    OptionalJacobian<3, 6> H = {}) const;  // D_T (t + Rb)

  Vector3 operator()(const Pose3& pose, const Vector3& velocity,    // T, v_o
                     OptionalJacobian<3, 3> Hrotation = {}) const;  // D_R v_nav
};
```

The offset-only constructor sets `leverVelocity` to zero. Code and phase read only $b$, so both can reuse a Doppler arm.
For a row position gradient $g=\partial r/\partial p$, the pose Jacobian block is $gD_Tp$; a double difference substitutes $g_j-g_i$ for $g$.

### 5.2. Antenna velocity

Given a known body angular velocity $\omega$ (rad/s), `LeverArm` caches $w=\omega\times b$.
From the body origin's navigation-frame velocity $v_o$, the second `operator()` overload returns the antenna velocity in the same frame and optionally its rotation derivative.

$$
v_{\mathrm{nav}}=v_o+Rw,\qquad D_Rv_{\mathrm{nav}}=-R[w]_\times.
$$

Both velocity bases rotate the antenna velocity into ECEF once per evaluation using $Q$. The direct factor uses $v_{\mathrm{nav}}=v_o$.
Translation has no effect on the prediction. Each `RangeRate` retains its original ECEF coefficient $a$ (Section 1.3).
Consequently, `epoch().model(i)` can be reused in another factor even if its receiver frame differs.
The velocity term is $a^\mathsf{T}Q v_{\mathrm{nav}}$. Writing $g=a^\mathsf{T}Q$ gives the pose and velocity Jacobians

$$
H_T=\begin{bmatrix}gD_Rv_{\mathrm{nav}} & 0_{1\times3}\end{bmatrix},
\qquad H_{v_o}=g.
$$

## 6. Composition of the public factors

All factors batch observations at one epoch. The family names omit the `Factor` or `FactorArm` suffix.
Start with the receiver keys in the selected variant’s column and append the additional keys in the listed order.

| Factor family | Clock treatment | Model | Additional keys | Standard keys | `Arm` keys |
| --- | --- | --- | --- | --- | --- |
| [`Pseudorange`](../PseudorangeFactor.h) | Estimate bias | `Pseudorange` | $b_r$ | `Point3` | `Pose3` |
| [`CarrierPhase`](../CarrierPhaseFactor.h) | Estimate bias | `CarrierPhase` | $b_r,N$ | `Point3` | `Pose3` |
| [`UndifferencedPseudorange`](../PseudorangeFactor.h) | Estimate bias | `AtmosphericPseudorange` | $b_r,Z,I$ | `Point3` | `Pose3` |
| [`UndifferencedCarrierPhase`](../CarrierPhaseFactor.h) | Estimate bias | `AtmosphericCarrierPhase` | $b_r,Z,I,N$ | `Point3` | `Pose3` |
| [`Doppler`](../DopplerFactor.h) | Estimate two biases | `RangeRate` | $b_{k-1},b_k$ | `Vector3` | `Pose3`, `Vector3` |
| [`SingleDifferenceDoppler`](../DopplerFactor.h) | Eliminate drift | `RangeRate` | None | `Vector3` | `Pose3`, `Vector3` |
| [`DopplerPosition`](../DopplerFactor.h) | Estimate drift | `TransmitterRangeRate` | $\dot b_r,[\delta],[\theta]$ | `Point3`, `Vector3` | `Pose3`, `Vector3` |
| [`SingleDifferenceDopplerPosition`](../DopplerFactor.h) | Eliminate drift | `TransmitterRangeRate` | $[\delta],[\theta]$ | `Point3`, `Vector3` | `Pose3`, `Vector3` |
| [`DoubleDifferencePseudorange`](../PseudorangeFactor.h) | Eliminate bias | `DifferencedPseudorange` | None | `Point3` | `Pose3` |
| [`DoubleDifferenceCarrierPhase`](../CarrierPhaseFactor.h) | Eliminate bias | `DifferencedCarrierPhase` | $\Delta N_s$ | `Point3` | `Pose3` |
| [`ReceiverDifferencePseudorange`](../PseudorangeFactor.h) | Estimate bias difference | `DifferencedPseudorange` | $\Delta b$ | `Point3` | `Pose3` |
| [`ReceiverDifferenceCarrierPhase`](../CarrierPhaseFactor.h) | Estimate bias difference | `DifferencedCarrierPhase` | $\Delta b,\Delta N_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferencePseudorange`](../PseudorangeFactor.h) | Eliminate bias | `Pseudorange` | $\delta_s$ | `Point3` | `Pose3` |
| [`SatelliteDifferenceCarrierPhase`](../CarrierPhaseFactor.h) | Eliminate bias | `CarrierPhase` | $\delta_s,N_s$ | `Point3` | `Pose3` |
| [`DifferentialPseudorange`](../PseudorangeFactor.h) | Estimate bias | `Pseudorange` | $b_r,\delta_s$ | `Point3` | `Pose3` |
| [`DifferentialCarrierPhase`](../CarrierPhaseFactor.h) | Estimate bias | `CarrierPhase` | $b_r,\delta_s,N_s$ | `Point3` | `Pose3` |

Brackets mark optional keys.

The [GNSS factor tables](../gnss.md) link to runnable Python guides for constructing and adding observations to each factor family.

## 7. Simulate measurements along a trajectory

`GnssScenarioRunner` generates code, phase, and range-rate observations using the measurement models described above. A simulation combines nominal circular [GPS](https://gssc.esa.int/navipedia/index.php/GPS_Space_Segment) and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo_Space_Segment) orbits, a local ENU frame, and one or more antenna trajectories derived from `Scenario` objects. Each supported carrier band has its own ambiguity and frequency-dependent ionospheric delay. The same trajectory can supply IMU measurements through `ScenarioRunner`.

The [GNSS scenario runner guide](GnssScenarioRunner.ipynb) explains how to set the local origin and read measurements and truth records. The [GNSS scenario example](../../../python/gtsam/examples/gnss/GnssScenarioExample.ipynb) shows how a cycle slip and a tracking outage affect a moving antenna.

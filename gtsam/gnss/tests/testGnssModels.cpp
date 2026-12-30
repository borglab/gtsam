/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// Tests for the GNSS prediction functions and their analytical
// derivatives.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/gnss/GnssEpoch.h>
#include <gtsam/gnss/GnssModels.h>

#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <type_traits>

using namespace gtsam;

/* ************************************************************************* */
namespace gnss_models {

static_assert(
    !std::is_convertible_v<gnss::DifferencedPseudorange,
                           gnss::DifferencedCarrierPhase>);
static_assert(
    !std::is_convertible_v<gnss::AtmosphericPseudorange,
                           gnss::AtmosphericCarrierPhase>);

constexpr double kLightSpeed = 299792458.0;
constexpr double kEarthRate = 7.2921151467e-5;
constexpr auto kGpsL1 = gnss::CdmaSignal::GpsL1;
constexpr double kWavelength = 0.190293672798365;
constexpr double kSatelliteClock = -2.1e-5;
constexpr double kClock = 1.4e-6;
constexpr double kAmbiguity = -12.25;
// A few ULPs at orbital distances, where a nanometer is below resolution.
constexpr double kRangeRelativeTolerance = 1e-15;

const Point3 kReceiver(-3961900.0, 3349000.0, 3698215.0);
const Point3 kSatellite(15525000.0, 12000000.0, 19050000.0);
const Vector3 kSatelliteVelocity(-1200.0, 2400.0, 800.0);
const Point3 kBase(-3962100.0, 3349350.0, 3698180.0);

// Requesting the line of sight must leave the range and Jacobian unchanged.
TEST(GnssModels, GeometricRange) {
  Point3 direction, e;
  Matrix13 H, HwithDirection;
  const double range = gnss::geometricRange(kSatellite, kReceiver);
  const double tol = kRangeRelativeTolerance * range;
  EXPECT_DOUBLES_EQUAL(range, gnss::geometricRange(kSatellite, kReceiver, H),
                       tol);
  EXPECT_DOUBLES_EQUAL(
      range, gnss::geometricRange(kSatellite, kReceiver, {}, &direction), tol);
  EXPECT_DOUBLES_EQUAL(
      range, gnss::geometricRange(kSatellite, kReceiver, HwithDirection, &e),
      tol);
  EXPECT(assert_equal(Point3((kSatellite - kReceiver).normalized()), direction,
                      1e-12));
  EXPECT(assert_equal(direction, e, 1e-12));
  EXPECT(assert_equal(H, HwithDirection, 1e-12));
}

// Check both clock signs and the Earth-rotation term against the range
// equation.
TEST(GnssModels, Pseudorange) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const double sagnac =
      kEarthRate / kLightSpeed *
      (kSatellite.x() * kReceiver.y() - kSatellite.y() * kReceiver.x());
  const double expected = (kSatellite - kReceiver).norm() + sagnac +
                          kLightSpeed * (kClock - kSatelliteClock);
  Matrix13 Hposition;
  Matrix1 Hclock;
  EXPECT_DOUBLES_EQUAL(expected, code(kReceiver, kClock, Hposition, Hclock),
                       kRangeRelativeTolerance * expected);
  EXPECT_DOUBLES_EQUAL(kLightSpeed, Hclock(0, 0), 1e-7);
  // Meter-sized steps resolve small range changes at orbital distances.
  EXPECT(assert_equal(numericalDerivative21(code, kReceiver, kClock, 1.0),
                      Hposition, 1e-8));
  EXPECT(assert_equal(numericalDerivative22(code, kReceiver, kClock, 1e-4),
                      Hclock, 1e-4));
}

// At coincident points the position derivative follows the zero convention.
TEST(GnssModels, CoincidentPositions) {
  const gnss::Pseudorange code(kReceiver, kClock);
  Matrix13 Hposition = Matrix13::Ones();
  EXPECT_DOUBLES_EQUAL(0.0, code(kReceiver, kClock, Hposition), 1e-9);
  EXPECT(Hposition.isZero());
}

// The phase prediction adds a signed cycle ambiguity to the code prediction.
TEST(GnssModels, CarrierPhase) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const gnss::CarrierPhase phase(kGpsL1, kSatellite, kSatelliteClock);
  Matrix13 Hposition;
  Matrix1 Hclock, Hambiguity;
  const double predicted =
      phase(kReceiver, kClock, kAmbiguity, Hposition, Hclock, Hambiguity);
  const double codePrediction = code(kReceiver, kClock);
  const double tol = kRangeRelativeTolerance * codePrediction;
  EXPECT_DOUBLES_EQUAL(codePrediction, phase(kReceiver, kClock, 0.0), tol);
  EXPECT_DOUBLES_EQUAL(codePrediction + kWavelength * kAmbiguity, predicted,
                       tol);
  EXPECT_DOUBLES_EQUAL(kWavelength, Hambiguity(0, 0), 1e-15);
  EXPECT(assert_equal(
      numericalDerivative31(phase, kReceiver, kClock, kAmbiguity, 1.0),
      Hposition, 1e-8));
  EXPECT(assert_equal(
      numericalDerivative32(phase, kReceiver, kClock, kAmbiguity, 1e-4), Hclock,
      1e-4));
  EXPECT(assert_equal(
      numericalDerivative33(phase, kReceiver, kClock, kAmbiguity, 1.0),
      Hambiguity, 1e-8));
}

// Differentiate the physical prediction with respect to velocity and drift.
TEST(GnssModels, RangeRate) {
  const Vector3 velocity(4.1, -2.0, 0.5);
  const double drift = -1.1e-9;
  const gnss::RangeRate rate(kSatellite, kSatelliteVelocity, kReceiver, 3.5e-9);
  Matrix13 Hvelocity;
  Matrix1 Hdrift;
  rate(velocity, drift, Hvelocity, Hdrift);
  EXPECT(assert_equal(numericalDerivative21(rate, velocity, drift, 1.0),
                      Hvelocity, 1e-10));
  EXPECT(
      assert_equal(numericalDerivative22(rate, velocity, drift), Hdrift, 1e-5));
  EXPECT_DOUBLES_EQUAL(kLightSpeed, Hdrift(0, 0), 1e-6);
}

// With stationary endpoints only the difference in clock drift remains.
TEST(GnssModels, StationaryRangeRate) {
  const double satelliteDrift = 1e-9, receiverDrift = 3e-9;
  const gnss::RangeRate rate(kSatellite, Vector3::Zero(), kReceiver,
                             satelliteDrift);
  EXPECT_DOUBLES_EQUAL(kLightSpeed * (receiverDrift - satelliteDrift),
                       rate(Vector3::Zero(), receiverDrift), 1e-12);
}

// Differentiate the range while both endpoints move and both clocks drift.
TEST(GnssModels, RangeRateIsPseudorangeTimeDerivative) {
  const double satelliteDrift = 2.3e-9, receiverDrift = -1.1e-9;
  const Vector3 velocity(8.0, -3.0, 2.0);
  const auto range = [&](double time) {
    const gnss::Pseudorange code(kSatellite + kSatelliteVelocity * time,
                                 kSatelliteClock + satelliteDrift * time);
    return code(kReceiver + velocity * time, kClock + receiverDrift * time);
  };
  const double h = 0.05;
  const double expected = (range(h) - range(-h)) / (2 * h);
  const gnss::RangeRate rate(kSatellite, kSatelliteVelocity, kReceiver,
                             satelliteDrift);
  EXPECT_DOUBLES_EQUAL(expected, rate(velocity, receiverDrift), 1e-6);
}

// Use different satellite positions at the rover and base observation times.
TEST(GnssModels, SingleDifference) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::DifferencedPseudorange difference(kBase, satelliteAtBase,
                                                kSatellite);
  const gnss::Pseudorange rover(kSatellite, kSatelliteClock);
  const gnss::Pseudorange base(satelliteAtBase, kSatelliteClock);
  Matrix13 Hposition;
  const double roverRange = rover(kReceiver, kClock);
  const double baseRange = base(kBase, kClock);
  EXPECT_DOUBLES_EQUAL(roverRange - baseRange, difference(kReceiver, Hposition),
                       kRangeRelativeTolerance * (roverRange + baseRange));
  EXPECT(assert_equal(numericalDerivative11(difference, kReceiver, 1.0),
                      Hposition, 1e-8));
}

// Co-located antennas see the same geometric range.
TEST(GnssModels, ZeroBaseline) {
  const gnss::DifferencedPseudorange code(kReceiver, kSatellite, kSatellite);
  EXPECT_DOUBLES_EQUAL(0.0, code(kReceiver), 1e-12);
}

// Wet delays agree for code and phase while the ionospheric signs differ.
TEST(GnssModels, AtmosphericDelays) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const gnss::CarrierPhase phase(kGpsL1, kSatellite, kSatelliteClock);
  const gnss::AtmosphericPseudorange p{code, 2.0, 1.5};
  const gnss::AtmosphericCarrierPhase l{phase, 2.0, 1.5};
  Matrix1 Hwet, Hiono, Hcycles;
  const double codePrediction = code(kReceiver, kClock);
  const double tol = kRangeRelativeTolerance * codePrediction;
  EXPECT_DOUBLES_EQUAL(codePrediction + 7.0,
                       p(kReceiver, kClock, 0.5, 4.0, {}, {}, Hwet, Hiono),
                       tol);
  EXPECT_DOUBLES_EQUAL(2.0, Hwet(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(1.5, Hiono(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(
      phase(kReceiver, kClock, kAmbiguity) - 5.0,
      l(kReceiver, kClock, 0.5, 4.0, kAmbiguity, {}, {}, Hwet, Hiono, Hcycles),
      tol);
  EXPECT_DOUBLES_EQUAL(-1.5, Hiono(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(kWavelength, Hcycles(0, 0), 1e-12);
}

// Epoch stores typed models, measurements and sigmas with single-point checks.
TEST(GnssModels, EpochStorageAndNoise) {
  using Phase = gnss::AtmosphericCarrierPhase;
  static_assert(!std::is_constructible_v<Phase, const Point3&, double, double,
                                         double, double>);
  static_assert(std::is_constructible_v<Phase, gnss::CarrierPhase>);
  const gnss::CarrierPhase phase{kGpsL1, kSatellite, kSatelliteClock};
  const Phase zenith{phase};
  EXPECT_DOUBLES_EQUAL(1.0, zenith.tropoMapping, 1e-12);
  EXPECT_DOUBLES_EQUAL(1.0, zenith.ionoCoefficient, 1e-12);
  const Phase scaled{phase, 2.0, 1.5};

  gnss::Epoch<Phase> epoch;
  epoch.push(scaled, 42.0, 0.5);
  EXPECT_LONGS_EQUAL(1, static_cast<long>(epoch.size()));
  EXPECT_DOUBLES_EQUAL(0.5, epoch.sigma(0), 1e-12);
  EXPECT_DOUBLES_EQUAL(
      phase(kReceiver, kClock, kAmbiguity) - 5.0 - 42.0,
      epoch.model(0)(kReceiver, kClock, 0.5, 4.0, kAmbiguity) -
          epoch.measured(0),
      1e-8);
  CHECK_EXCEPTION(epoch.push(scaled, 42.0, 0.0), std::invalid_argument);
  CHECK_EXCEPTION(epoch.push(scaled, 42.0, -1.0), std::invalid_argument);
  CHECK_EXCEPTION(epoch.push(scaled, 42.0,
                             std::numeric_limits<double>::quiet_NaN()),
                  std::invalid_argument);
  gnss::Epoch<Phase> other;
  other.push(scaled, 42.0, 0.5);
  EXPECT(epoch.equals(other));
  EXPECT(epoch.independentNoiseModel() != nullptr);

  gnss::Epoch<gnss::DifferencedPseudorange> dd;
  const gnss::DifferencedPseudorange refModel{kBase, kSatellite, kSatellite};
  EXPECT(dd.clockEliminatedNoiseWith(0.0) != nullptr);
  dd.push(refModel, 0.0, 0.0, true);
  EXPECT(dd.clockEliminatedNoiseWith(1.0) != nullptr);
}

// Forward derivatives without applying observation sigma.
TEST(GnssModels, UnweightedResidual) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const double measured = code(kReceiver, kClock) - 3.0;
  Matrix1 H;
  EXPECT_DOUBLES_EQUAL(3.0, code(kReceiver, kClock, nullptr, H) - measured,
                       kRangeRelativeTolerance * measured);
  EXPECT_DOUBLES_EQUAL(gnss::C_LIGHT, H(0, 0), 1e-12);
}

// The ambiguity derivative is positive for rover minus base.
TEST(GnssModels, PhaseDifference) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::DifferencedCarrierPhase phase(kGpsL1, kBase, satelliteAtBase,
                                            kSatellite);
  const gnss::CarrierPhase rover(kGpsL1, kSatellite, kSatelliteClock);
  const gnss::CarrierPhase base(kGpsL1, satelliteAtBase, kSatelliteClock);
  Matrix13 Hposition;
  Matrix1 Hambiguity;
  const double roverRange = rover(kReceiver, kClock, kAmbiguity);
  const double baseRange = base(kBase, kClock, 8.5);
  EXPECT_DOUBLES_EQUAL(
      roverRange - baseRange,
      phase(kReceiver, kAmbiguity - 8.5, Hposition, Hambiguity),
      kRangeRelativeTolerance * (roverRange + baseRange));
  EXPECT(assert_equal(numericalDerivative21(phase, kReceiver, kAmbiguity, 1.0),
                      Hposition, 1e-8));
  EXPECT(assert_equal(numericalDerivative22(phase, kReceiver, kAmbiguity, 1.0),
                      Hambiguity, 1e-8));
}

// Both phase predictions require a finite positive wavelength.
TEST(GnssModels, InvalidParameters) {
  for (double invalid : {0.0, -0.2, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(
        gnss::DifferencedCarrierPhase(invalid, kBase, kSatellite, kSatellite),
        std::invalid_argument);
    CHECK_EXCEPTION(gnss::CarrierPhase(invalid, kSatellite, kSatelliteClock),
                    std::invalid_argument);
  }
}

// A signal cannot stand in for a wavelength or take the wrong channel count.
static_assert(!std::is_convertible_v<gnss::CdmaSignal, double>);
static_assert(!std::is_convertible_v<gnss::FdmaSignal, double>);
static_assert(
    !std::is_constructible_v<gnss::CarrierPhase, gnss::FdmaSignal, Point3>);
static_assert(!std::is_constructible_v<gnss::CarrierPhase, gnss::CdmaSignal,
                                       int, Point3>);
static_assert(
    !std::is_constructible_v<gnss::DifferencedCarrierPhase, gnss::FdmaSignal,
                             Point3, Point3, Point3>);
static_assert(
    !std::is_constructible_v<gnss::DifferencedCarrierPhase, gnss::CdmaSignal,
                             int, Point3, Point3, Point3>);

// Both constructor forms convert the selected signal to meters per cycle.
TEST(GnssModels, SignalConstructors) {
  using gnss::CarrierPhase;
  using gnss::CdmaSignal;
  using gnss::DifferencedCarrierPhase;
  using gnss::FdmaSignal;
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const auto check = [&](double frequency, const CarrierPhase& phase,
                         const DifferencedCarrierPhase& difference) {
    const double wavelength = kLightSpeed / frequency;
    EXPECT(phase.equals({wavelength, kSatellite, kSatelliteClock}, 1e-12));
    EXPECT(difference.equals({wavelength, kBase, satelliteAtBase, kSatellite},
                             1e-12));
  };

  check(1575.42e6, {CdmaSignal::GpsL1, kSatellite, kSatelliteClock},
        {CdmaSignal::GpsL1, kBase, satelliteAtBase, kSatellite});
  check(1561.098e6,
        CarrierPhase::With<CdmaSignal::BeidouB1I>(kSatellite, kSatelliteClock),
        DifferencedCarrierPhase::With<CdmaSignal::BeidouB1I>(
            kBase, satelliteAtBase, kSatellite));

  // The satellite clock bias defaults to zero for both signal types.
  EXPECT(CarrierPhase::With<CdmaSignal::GpsL1>(kSatellite)
             .equals({kWavelength, kSatellite, 0.0}, 1e-12));
  EXPECT(CarrierPhase::With<FdmaSignal::GlonassG1>(-7, kSatellite)
             .equals({kLightSpeed / 1598.0625e6, kSatellite, 0.0}, 1e-12));

  // GLONASS channels are 562.5 kHz apart in G1 and 437.5 kHz apart in G2.
  struct Channel {
    int number;
    double g1, g2;
  };
  for (const Channel& channel :
       {Channel{-7, 1598.0625e6, 1242.9375e6}, Channel{0, 1602.0e6, 1246.0e6},
        Channel{6, 1605.375e6, 1248.625e6}}) {
    const int k = channel.number;
    check(channel.g1, {FdmaSignal::GlonassG1, k, kSatellite, kSatelliteClock},
          {FdmaSignal::GlonassG1, k, kBase, satelliteAtBase, kSatellite});
    check(channel.g2,
          CarrierPhase::With<FdmaSignal::GlonassG2>(k, kSatellite,
                                                    kSatelliteClock),
          DifferencedCarrierPhase::With<FdmaSignal::GlonassG2>(
              k, kBase, satelliteAtBase, kSatellite));
  }
  for (int invalid : {-8, 7}) {
    CHECK_EXCEPTION(CarrierPhase(FdmaSignal::GlonassG1, invalid, kSatellite),
                    std::invalid_argument);
    CHECK_EXCEPTION(DifferencedCarrierPhase::With<FdmaSignal::GlonassG2>(
                        invalid, kBase, satelliteAtBase, kSatellite),
                    std::invalid_argument);
  }
}

}  // namespace gnss_models
/* ************************************************************************* */
namespace transmitter_range_rate {

using gnss_models::kEarthRate;
using gnss_models::kLightSpeed;
using gnss_models::kReceiver;

// A satellite at a height of 550 km, and a receiver that moves fast enough for
// the small terms from the rotation of the Earth to matter.
const Point3 kSatellite(-4334000.0, 2807000.0, 4609000.0);
const Vector3 kSatelliteVelocity(300.0, -6100.0, 4000.0);
const Vector3 kVelocity(3000.0, -5000.0, 2000.0);
const Vector6 kOrbitError{900.0, -20.0, 60.0, -70.0, 80.0, 110.0};
constexpr double kDrift = 2e-8, kSatelliteDrift = -3e-9;

// Differentiating a range that solves for the time of transmission gives the
// rate, which includes the motion of the satellite while the signal travels.
TEST(TransmitterRangeRate, IncludesTravelTime) {
  const auto range = [](double time) {
    double result = 0.0;
    for (int i = 0; i < 6; ++i) {
      const double sent = time - result / kLightSpeed;
      result = gnss::geometricRange(kSatellite + kSatelliteVelocity * sent,
                                    kReceiver + kVelocity * time);
    }
    return result;
  };
  const double step = 0.01;
  const double rate = (range(step) - range(-step)) / (2.0 * step);
  const double expected = rate + kLightSpeed * (kDrift - kSatelliteDrift);

  const double sent = -range(0.0) / kLightSpeed;
  const Point3 position = kSatellite + kSatelliteVelocity * sent;
  const gnss::TransmitterRangeRate model(position, kSatelliteVelocity,
                                         kSatelliteDrift);
  EXPECT_DOUBLES_EQUAL(expected, model(kReceiver, kVelocity, kDrift), 1e-5);

  // The rate without the travel time is off by centimeters per second.
  const gnss::RangeRate instantaneous(position, kSatelliteVelocity, kReceiver,
                                      kSatelliteDrift);
  EXPECT(std::abs(expected - instantaneous(kVelocity, kDrift)) > 0.05);
}

// Compare the derivatives by the transmitter state with numerical ones.
TEST(TransmitterRangeRate, SatelliteJacobians) {
  const std::function<double(const Point3&, const Vector3&)> rate =
      [](const Point3& position, const Vector3& velocity) {
        return gnss::geometricRangeRate(position, velocity, kReceiver,
                                        kVelocity);
      };
  Matrix13 Hposition, Hvelocity;
  gnss::geometricRangeRate(kSatellite, kSatelliteVelocity, kReceiver, kVelocity,
                           {}, {}, Hposition, Hvelocity);
  EXPECT(assert_equal(
      numericalDerivative21(rate, kSatellite, kSatelliteVelocity, 1.0),
      Hposition, 1e-10));
  EXPECT(assert_equal(
      numericalDerivative22(rate, kSatellite, kSatelliteVelocity, 1.0),
      Hvelocity, 1e-10));
}

// Compare the derivatives with numerical ones for a satellite and a tower.
TEST(TransmitterRangeRate, Jacobians) {
  const Point3 tower = kReceiver + Vector3(5e4, 7e4, -900.0);
  for (const auto& model :
       {gnss::TransmitterRangeRate(kSatellite, kSatelliteVelocity),
        gnss::TransmitterRangeRate(tower)}) {
    Matrix13 Hposition, Hvelocity;
    Matrix1 Hdrift;
    model(kReceiver, kVelocity, kDrift, Hposition, Hvelocity, Hdrift);
    EXPECT(assert_equal(
        numericalDerivative31(model, kReceiver, kVelocity, kDrift, 1.0),
        Hposition, 1e-10));
    EXPECT(assert_equal(
        numericalDerivative32(model, kReceiver, kVelocity, kDrift, 1.0),
        Hvelocity, 1e-10));
    EXPECT_DOUBLES_EQUAL(kLightSpeed, Hdrift(0, 0), 1e-6);
  }
}

// Compare the derivatives for a rough orbit and an unknown clock with
// numerical ones.
TEST(TransmitterRangeRate, CorrectionJacobians) {
  const auto model = gnss::TransmitterRangeRate(kSatellite, kSatelliteVelocity)
                         .withOrbitCorrections(200.0);
  const std::function<double(const Point3&, const Vector3&, double,
                             const Vector6&)>
      rate = [&](const Point3& receiver, const Vector3& velocity, double drift,
                 const Vector6& corrections) {
        return model(receiver, velocity, kDrift, drift, corrections);
      };
  const double drift = 3e-7;
  const Vector6 corrections = kOrbitError;
  Matrix13 Hreceiver, Hvelocity;
  Matrix1 HreceiverDrift, Hdrift;
  Matrix16 Hcorrections;
  model(kReceiver, kVelocity, kDrift, drift, corrections, Hreceiver, Hvelocity,
        HreceiverDrift, Hdrift, Hcorrections);
  EXPECT(assert_equal(numericalDerivative41(rate, kReceiver, kVelocity, drift,
                                            corrections, 1.0),
                      Hreceiver, 1e-10));
  EXPECT(assert_equal(numericalDerivative42(rate, kReceiver, kVelocity, drift,
                                            corrections, 1.0),
                      Hvelocity, 1e-10));
  EXPECT_DOUBLES_EQUAL(kLightSpeed, HreceiverDrift(0, 0), 1e-6);
  EXPECT_DOUBLES_EQUAL(-kLightSpeed, Hdrift(0, 0), 1e-6);
  EXPECT(assert_equal(numericalDerivative44(rate, kReceiver, kVelocity, drift,
                                            corrections, 1.0),
                      Hcorrections, 1e-10));
}

// Change a circular orbit at one time and integrate both motions for five
// minutes. The constant corrections must still describe the difference.
TEST(TransmitterRangeRate, OrbitCorrections) {
  constexpr double gravity = 3.986004418e14;  // m^3/s^2
  const Vector3 earth(0.0, 0.0, kEarthRate);
  const auto derivative = [&](const Vector6& state) {
    const Vector3 r = state.head<3>();
    Vector6 result;
    result << state.tail<3>(), -gravity / std::pow(r.norm(), 3) * r;
    return result;
  };
  // The inertial axes coincide with the ECEF axes at the start.
  const double duration = 300.0, step = 0.5;
  const auto propagate = [&](Vector6 state) {
    state.tail<3>() += earth.cross(Vector3(state.head<3>()));
    for (int i = 0; i < duration / step; ++i) {
      const Vector6 k1 = derivative(state);
      const Vector6 k2 = derivative(state + 0.5 * step * k1);
      const Vector6 k3 = derivative(state + 0.5 * step * k2);
      const Vector6 k4 = derivative(state + step * k3);
      state += step / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
    }
    const Rot3 turn = Rot3::Rz(-kEarthRate * duration);
    const Vector3 position = turn * Point3(state.head<3>());
    Vector6 result;
    result << position, turn * Point3(state.tail<3>()) - earth.cross(position);
    return result;
  };

  const Vector3 up = kSatellite.normalized();
  const Vector3 track = (kSatelliteVelocity + earth.cross(kSatellite))
                            .cross(up)
                            .cross(-up)
                            .normalized();
  const double speed = std::sqrt(gravity / kSatellite.norm());
  Vector6 start;
  start << kSatellite, speed * track - earth.cross(kSatellite);
  const auto model = [](const Vector6& state, double elapsed) {
    return gnss::TransmitterRangeRate(state.head<3>(), state.tail<3>())
        .withOrbitCorrections(elapsed);
  };
  const Vector6 end = propagate(start);
  const Vector6 expected =
      propagate(start + model(start, 0.0).partials * kOrbitError) - end;
  const Vector6 actual = model(end, duration).partials * kOrbitError;
  EXPECT(assert_equal(Vector3(expected.head<3>()), Vector3(actual.head<3>()),
                      0.2));
  EXPECT(assert_equal(Vector3(expected.tail<3>()), Vector3(actual.tail<3>()),
                      1e-3));
  EXPECT(actual.head<3>().norm() > 500.0);
}

// A transmitter on the ground doesn't move while its signal travels, so both
// range rate models agree.
TEST(TransmitterRangeRate, MatchesRangeRateOnTheGround) {
  const Point3 tower = kReceiver + Vector3(5e3, 7e3, -900.0);
  const gnss::RangeRate expected(tower, Vector3::Zero(), kReceiver, 5e-9);
  const gnss::TransmitterRangeRate actual(tower, Vector3::Zero(), 5e-9);
  EXPECT_DOUBLES_EQUAL(expected(kVelocity, kDrift),
                       actual(kReceiver, kVelocity, kDrift), 1e-9);
}

// Coincident positions follow the zero convention of geometricRange.
TEST(TransmitterRangeRate, CoincidentPositions) {
  Matrix13 Hposition, Hvelocity;
  EXPECT_DOUBLES_EQUAL(
      0.0,
      gnss::geometricRangeRate(kReceiver, kSatelliteVelocity, kReceiver,
                               kVelocity, Hposition, Hvelocity),
      1e-12);
  EXPECT(Hposition.isZero() && Hvelocity.isZero());
  gnss::geometricRangeRate(kReceiver, kSatelliteVelocity, kReceiver, kVelocity,
                           {}, {}, Hposition, Hvelocity);
  EXPECT(Hposition.isZero() && Hvelocity.isZero());
}

// Every part of the state counts in a comparison.
TEST(TransmitterRangeRate, Equals) {
  using Model = gnss::TransmitterRangeRate;
  const Model model(kSatellite, kSatelliteVelocity, kSatelliteDrift);
  EXPECT(model.equals(Model(kSatellite, kSatelliteVelocity, kSatelliteDrift)));
  EXPECT(!model.equals(Model(kReceiver, kSatelliteVelocity, kSatelliteDrift)));
  EXPECT(!model.equals(Model(kSatellite, kVelocity, kSatelliteDrift)));
  EXPECT(!model.equals(Model(kSatellite, kSatelliteVelocity, kDrift)));
  EXPECT(!model.equals(model.withOrbitCorrections(0.0)));
}

// A satellite whose orbit could not be computed has no finite state.
TEST(TransmitterRangeRate, RejectsNonfiniteStates) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(gnss::TransmitterRangeRate(Point3(nan, 0.0, 0.0)),
                  std::invalid_argument);
  CHECK_EXCEPTION(gnss::TransmitterRangeRate(kSatellite, Vector3(0, nan, 0)),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      gnss::TransmitterRangeRate(kSatellite, kSatelliteVelocity, nan),
      std::invalid_argument);
}

// Orbit corrections need a finite time and an orbit with its state in meters.
TEST(TransmitterRangeRate, RejectsOrbitCorrections) {
  const gnss::TransmitterRangeRate satellite(kSatellite, kSatelliteVelocity);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  CHECK_EXCEPTION(satellite.withOrbitCorrections(nan), std::invalid_argument);
  CHECK_EXCEPTION(gnss::TransmitterRangeRate().withOrbitCorrections(0.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(
      gnss::TransmitterRangeRate(kReceiver).withOrbitCorrections(0.0),
      std::invalid_argument);
  const gnss::TransmitterRangeRate kilometers(1e-3 * kSatellite,
                                              1e-3 * kSatelliteVelocity);
  CHECK_EXCEPTION(kilometers.withOrbitCorrections(0.0), std::invalid_argument);
}

}  // namespace transmitter_range_rate
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}

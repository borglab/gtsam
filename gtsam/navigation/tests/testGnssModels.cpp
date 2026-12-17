/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// Tests for the four GNSS prediction functions and their analytical
// derivatives.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/GnssModels.h>
#include <gtsam/navigation/GnssModifiers.h>
#include <gtsam/navigation/GnssObservation.h>

#include <limits>
#include <stdexcept>

using namespace gtsam;

/* ************************************************************************* */
namespace gnss_models {

constexpr double kLightSpeed = 299792458.0;
constexpr double kEarthRate = 7.2921151467e-5;
constexpr double kWavelength = 0.190293672798365;
constexpr double kSatelliteClock = -2.1e-5;
constexpr double kClock = 1.4e-6;
constexpr double kAmbiguity = -12.25;

const Point3 kReceiver(-3961900.0, 3349000.0, 3698215.0);
const Point3 kSatellite(15525000.0, 12000000.0, 19050000.0);
const Vector3 kSatelliteVelocity(-1200.0, 2400.0, 800.0);
const Point3 kBase(-3962100.0, 3349350.0, 3698180.0);

// Requesting the line of sight must leave the range and Jacobian unchanged.
TEST(GnssModels, GeometricRange) {
  Point3 direction, e;
  Matrix13 H, HwithDirection;
  const double range = gnss::geometricRange(kSatellite, kReceiver);
  EXPECT_DOUBLES_EQUAL(range, gnss::geometricRange(kSatellite, kReceiver, H),
                       1e-9);
  EXPECT_DOUBLES_EQUAL(
      range, gnss::geometricRange(kSatellite, kReceiver, {}, &direction), 1e-9);
  EXPECT_DOUBLES_EQUAL(
      range, gnss::geometricRange(kSatellite, kReceiver, HwithDirection, &e),
      1e-9);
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
                       1e-8);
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
  const gnss::CarrierPhase phase(kSatellite, kSatelliteClock, kWavelength);
  Matrix13 Hposition;
  Matrix1 Hclock, Hambiguity;
  const double predicted =
      phase(kReceiver, kClock, kAmbiguity, Hposition, Hclock, Hambiguity);
  EXPECT_DOUBLES_EQUAL(code(kReceiver, kClock), phase(kReceiver, kClock, 0.0),
                       1e-9);
  EXPECT_DOUBLES_EQUAL(code(kReceiver, kClock) + kWavelength * kAmbiguity,
                       predicted, 1e-8);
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
  const gnss::RangeRate rate(kSatellite, kSatelliteVelocity, 3.5e-9, kReceiver);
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
  const gnss::RangeRate rate(kSatellite, Vector3::Zero(), satelliteDrift,
                             kReceiver);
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
  const gnss::RangeRate rate(kSatellite, kSatelliteVelocity, satelliteDrift,
                             kReceiver);
  EXPECT_DOUBLES_EQUAL(expected, rate(velocity, receiverDrift), 1e-6);
}

// Use different satellite positions at the rover and base observation times.
TEST(GnssModels, SingleDifference) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::SingleDifference difference(kSatellite, satelliteAtBase, kBase);
  const gnss::Pseudorange rover(kSatellite, kSatelliteClock);
  const gnss::Pseudorange base(satelliteAtBase, kSatelliteClock);
  Matrix13 Hposition;
  EXPECT_DOUBLES_EQUAL(rover(kReceiver, kClock) - base(kBase, kClock),
                       difference(kReceiver, Hposition), 1e-8);
  EXPECT(assert_equal(numericalDerivative11(difference, kReceiver, 1.0),
                      Hposition, 1e-8));
}

// Co-located antennas see the same geometric range.
TEST(GnssModels, ZeroBaseline) {
  const gnss::SingleDifference code(kSatellite, kSatellite, kReceiver);
  EXPECT_DOUBLES_EQUAL(0.0, code(kReceiver), 1e-12);
}

// Wet delays agree for code and phase while the ionospheric signs differ.
TEST(GnssModels, AtmosphericDelays) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const gnss::CarrierPhase phase(kSatellite, kSatelliteClock, kWavelength);
  const gnss::Undifferenced<gnss::Pseudorange> p{kSatellite, kSatelliteClock,
                                                 2.0, 1.5};
  const gnss::Undifferenced<gnss::CarrierPhase> l{kSatellite, kSatelliteClock,
                                                  kWavelength, 2.0, 1.5};
  Matrix1 Hwet, Hiono, Hcycles;
  EXPECT_DOUBLES_EQUAL(code(kReceiver, kClock) + 7.0,
                       p(kReceiver, kClock, 0.5, 4.0, {}, {}, Hwet, Hiono),
                       1e-8);
  EXPECT_DOUBLES_EQUAL(2.0, Hwet(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(1.5, Hiono(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(
      phase(kReceiver, kClock, kAmbiguity) - 5.0,
      l(kReceiver, kClock, 0.5, 4.0, kAmbiguity, {}, {}, Hwet, Hiono, Hcycles),
      1e-8);
  EXPECT_DOUBLES_EQUAL(-1.5, Hiono(0, 0), 1e-12);
  EXPECT_DOUBLES_EQUAL(kWavelength, Hcycles(0, 0), 1e-12);
}

// The flat signature expands the primitive inputs before modifier parameters.
TEST(GnssModels, FlatObservation) {
  using Phase = gnss::Undifferenced<gnss::CarrierPhase>;
  using Row = gnss::Observation<Phase>;
  static_assert(!std::is_constructible_v<Row, Phase, double, double>);
  static_assert(
      !std::is_constructible_v<Phase, gnss::CarrierPhase, double, double>);
  const Row row(kSatellite, kSatelliteClock, kWavelength, 2.0, 1.5, 42.0);
  EXPECT_DOUBLES_EQUAL(1.0, row.sigma, 1e-12);
  const gnss::CarrierPhase phase(kSatellite, kSatelliteClock, kWavelength);
  EXPECT_DOUBLES_EQUAL(phase(kReceiver, kClock, kAmbiguity) - 5.0 - 42.0,
                       row.residual(kReceiver, kClock, 0.5, 4.0, kAmbiguity),
                       1e-8);
  CHECK_EXCEPTION(Row(kSatellite, kSatelliteClock, 0.0, 2.0, 1.5, 42.0),
                  std::invalid_argument);
  using Rate = gnss::Observation<gnss::ClockDifference<gnss::RangeRate>>;
  CHECK_EXCEPTION(
      Rate(kSatellite, kSatelliteVelocity, 0.0, kReceiver, 0.0, 1.0),
      std::invalid_argument);
}

// The residual forwards derivatives without applying the observation sigma.
TEST(GnssModels, UnweightedObservation) {
  const gnss::Pseudorange code(kSatellite, kSatelliteClock);
  const gnss::Observation<gnss::Differential<gnss::Pseudorange>> row{
      kSatellite, kSatelliteClock, code(kReceiver, kClock) - 3.0, 0.25};
  Matrix1 H;
  EXPECT_DOUBLES_EQUAL(
      1.0, row.residual(kReceiver, kClock, 2.0, nullptr, nullptr, H), 1e-10);
  EXPECT_DOUBLES_EQUAL(-1.0, H(0, 0), 1e-12);
}

// Clock differencing keeps both derivatives. Satellite differencing cancels drift.
TEST(GnssModels, RateDifferences) {
  const Point3 other = kSatellite + kSatelliteVelocity;
  const gnss::RangeRate a(kSatellite, kSatelliteVelocity, 0.0, kReceiver);
  const gnss::RangeRate b(other, -kSatelliteVelocity, 1e-9, kReceiver);
  const gnss::ClockDifference<gnss::RangeRate> clock(
      kSatellite, kSatelliteVelocity, 0.0, kReceiver, 0.5);
  const gnss::InterSat<gnss::RangeRate> pair(kSatellite, kSatelliteVelocity,
                                             0.0, other, -kSatelliteVelocity,
                                             1e-9, kReceiver);
  const gnss::InterSat<gnss::RangeRate> reused(a, other, -kSatelliteVelocity,
                                               1e-9, kReceiver);
  const Vector3 velocity(1, 2, -3);
  Matrix1 Hprev, Hcurr;
  Matrix13 H;
  EXPECT_DOUBLES_EQUAL(a(velocity, 2 * kClock),
                       clock(velocity, 0.0, kClock, {}, Hprev, Hcurr), 1e-10);
  EXPECT_DOUBLES_EQUAL(-2 * kLightSpeed, Hprev(0, 0), 1e-10);
  EXPECT_DOUBLES_EQUAL(2 * kLightSpeed, Hcurr(0, 0), 1e-10);
  EXPECT_DOUBLES_EQUAL(a(velocity, kClock) - b(velocity, kClock),
                       pair(velocity, H), 1e-10);
  EXPECT_DOUBLES_EQUAL(pair(velocity), reused(velocity), 1e-12);
  EXPECT(assert_equal(numericalDerivative11(pair, velocity), H, 1e-8));
}

// The ambiguity derivative is positive for rover minus base.
TEST(GnssModels, PhaseDifference) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::CycleAmbiguity<gnss::SingleDifference> phase(
      kSatellite, satelliteAtBase, kBase, kWavelength);
  const gnss::CarrierPhase rover(kSatellite, kSatelliteClock, kWavelength);
  const gnss::CarrierPhase base(satelliteAtBase, kSatelliteClock, kWavelength);
  Matrix13 Hposition;
  Matrix1 Hambiguity;
  EXPECT_DOUBLES_EQUAL(
      rover(kReceiver, kClock, kAmbiguity) - base(kBase, kClock, 8.5),
      phase(kReceiver, kAmbiguity - 8.5, Hposition, Hambiguity), 1e-8);
  EXPECT(assert_equal(numericalDerivative21(phase, kReceiver, kAmbiguity, 1.0),
                      Hposition, 1e-8));
  EXPECT(assert_equal(numericalDerivative22(phase, kReceiver, kAmbiguity, 1.0),
                      Hambiguity, 1e-8));
}

// Both phase predictions require a finite positive wavelength.
TEST(GnssModels, InvalidParameters) {
  for (double invalid : {0.0, -0.2, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(gnss::CycleAmbiguity<gnss::SingleDifference>(
                        kSatellite, kSatellite, kBase, invalid),
                    std::invalid_argument);
    CHECK_EXCEPTION(gnss::CarrierPhase(kSatellite, kSatelliteClock, invalid),
                    std::invalid_argument);
  }
}

}  // namespace gnss_models
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}

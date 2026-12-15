/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// Tests for the five GNSS prediction functions and their analytical
// derivatives.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/navigation/GnssGeometry.h>

#include <limits>
#include <stdexcept>

using namespace gtsam;

/* ************************************************************************* */
namespace gnss_geometry {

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
TEST(GnssGeometry, GeometricRange) {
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
TEST(GnssGeometry, Pseudorange) {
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
TEST(GnssGeometry, CoincidentPositions) {
  const gnss::Pseudorange code(kReceiver, kClock);
  Matrix13 Hposition = Matrix13::Ones();
  EXPECT_DOUBLES_EQUAL(0.0, code(kReceiver, kClock, Hposition), 1e-9);
  EXPECT(Hposition.isZero());
}

// The phase prediction adds a signed cycle ambiguity to the code prediction.
TEST(GnssGeometry, CarrierPhase) {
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

// Check the velocity and both clock derivatives at a non-unit epoch interval.
TEST(GnssGeometry, Doppler) {
  const double dt = 0.25, drift = 3.5e-9;
  const double previous = kClock - dt * drift;
  const Vector3 velocity(4.1, -2.0, 0.5);
  const gnss::Doppler rate(kSatellite, kSatelliteVelocity, drift, kReceiver,
                           dt);
  Matrix13 Hvelocity;
  Matrix1 Hprevious, Hcurrent;
  rate(velocity, previous, kClock, Hvelocity, Hprevious, Hcurrent);
  EXPECT(
      assert_equal(numericalDerivative31(rate, velocity, previous, kClock, 1.0),
                   Hvelocity, 1e-10));
  EXPECT(assert_equal(numericalDerivative32(rate, velocity, previous, kClock),
                      Hprevious, 1e-5));
  EXPECT(assert_equal(numericalDerivative33(rate, velocity, previous, kClock),
                      Hcurrent, 1e-5));
  EXPECT_DOUBLES_EQUAL(-kLightSpeed / dt, Hprevious(0, 0), 1e-6);
  EXPECT_DOUBLES_EQUAL(kLightSpeed / dt, Hcurrent(0, 0), 1e-6);
}

// With stationary endpoints only the difference in clock drift remains.
TEST(GnssGeometry, StationaryDoppler) {
  const double dt = 0.5, satelliteDrift = 1e-9, receiverDrift = 3e-9;
  const gnss::Doppler rate(kSatellite, Vector3::Zero(), satelliteDrift,
                           kReceiver, dt);
  EXPECT_DOUBLES_EQUAL(kLightSpeed * (receiverDrift - satelliteDrift),
                       rate(Vector3::Zero(), 0.0, dt * receiverDrift), 1e-12);
}

// Differentiate the range while both endpoints move and both clocks drift.
TEST(GnssGeometry, DopplerIsPseudorangeTimeDerivative) {
  const double dt = 0.5, satelliteDrift = 2.3e-9, receiverDrift = -1.1e-9;
  const Vector3 velocity(8.0, -3.0, 2.0);
  const auto range = [&](double time) {
    const gnss::Pseudorange code(kSatellite + kSatelliteVelocity * time,
                                 kSatelliteClock + satelliteDrift * time);
    return code(kReceiver + velocity * time, kClock + receiverDrift * time);
  };
  const double h = 0.05;
  const double expected = (range(h) - range(-h)) / (2 * h);
  const gnss::Doppler rate(kSatellite, kSatelliteVelocity, satelliteDrift,
                           kReceiver, dt);
  EXPECT_DOUBLES_EQUAL(
      expected, rate(velocity, kClock - dt * receiverDrift, kClock), 1e-6);
}

// Use different satellite positions at the rover and base observation times.
TEST(GnssGeometry, DifferentialPseudorange) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::DifferentialPseudorange difference(kSatellite, satelliteAtBase,
                                                 kBase);
  const gnss::Pseudorange rover(kSatellite, kSatelliteClock);
  const gnss::Pseudorange base(satelliteAtBase, kSatelliteClock);
  const double baseClock = 0.9e-6, delta = kClock - baseClock;
  Matrix13 Hposition;
  Matrix1 Hclock;
  EXPECT_DOUBLES_EQUAL(rover(kReceiver, kClock) - base(kBase, baseClock),
                       difference(kReceiver, delta, Hposition, Hclock), 1e-8);
  EXPECT(assert_equal(numericalDerivative21(difference, kReceiver, delta, 1.0),
                      Hposition, 1e-8));
  EXPECT(assert_equal(numericalDerivative22(difference, kReceiver, delta, 1e-4),
                      Hclock, 1e-4));
}

// Rover minus base also determines the sign of the ambiguity in cycles.
TEST(GnssGeometry, DifferentialCarrierPhase) {
  const Point3 satelliteAtBase = kSatellite - 0.2 * kSatelliteVelocity;
  const gnss::DifferentialCarrierPhase phase(kSatellite, satelliteAtBase, kBase,
                                             kWavelength);
  const gnss::CarrierPhase rover(kSatellite, kSatelliteClock, kWavelength);
  const gnss::CarrierPhase base(satelliteAtBase, kSatelliteClock, kWavelength);
  const double baseClock = 0.9e-6, delta = kClock - baseClock;
  const double baseAmbiguity = 8.5, cycles = kAmbiguity - baseAmbiguity;
  Matrix13 Hposition;
  Matrix1 Hclock, Hambiguity;
  const double expected = rover(kReceiver, kClock, kAmbiguity) -
                          base(kBase, baseClock, baseAmbiguity);
  EXPECT_DOUBLES_EQUAL(
      expected, phase(kReceiver, delta, cycles, Hposition, Hclock, Hambiguity),
      1e-8);
  EXPECT(
      assert_equal(numericalDerivative31(phase, kReceiver, delta, cycles, 1.0),
                   Hposition, 1e-8));
  EXPECT(
      assert_equal(numericalDerivative32(phase, kReceiver, delta, cycles, 1e-4),
                   Hclock, 1e-4));
  EXPECT(
      assert_equal(numericalDerivative33(phase, kReceiver, delta, cycles, 1.0),
                   Hambiguity, 1e-8));
}

// With a zero baseline only the differential clock and ambiguity remain.
TEST(GnssGeometry, ZeroBaseline) {
  const gnss::DifferentialPseudorange code(kSatellite, kSatellite, kReceiver);
  const gnss::DifferentialCarrierPhase phase(kSatellite, kSatellite, kReceiver,
                                             kWavelength);
  Matrix1 Hambiguity;
  EXPECT_DOUBLES_EQUAL(0.0, code(kReceiver, 0.0), 1e-12);
  EXPECT_DOUBLES_EQUAL(kLightSpeed * kClock, code(kReceiver, kClock), 1e-12);
  EXPECT_DOUBLES_EQUAL(kWavelength * kAmbiguity,
                       phase(kReceiver, 0.0, kAmbiguity, {}, {}, Hambiguity),
                       1e-12);
  EXPECT_DOUBLES_EQUAL(kWavelength, Hambiguity(0, 0), 1e-15);
}

// The common receiver clock cancels when two satellite differences are
// subtracted.
TEST(GnssGeometry, DoubleDifferenceCancelsClock) {
  const Point3 target(-11000000, 18000000, 15300000);
  const gnss::DifferentialPseudorange first(kSatellite, kSatellite, kBase);
  const gnss::DifferentialPseudorange second(target, target, kBase);
  EXPECT_DOUBLES_EQUAL(first(kReceiver, 0.0) - second(kReceiver, 0.0),
                       first(kReceiver, kClock) - second(kReceiver, kClock),
                       1e-10);
}

// A carrier wavelength and the interval between clock epochs must be positive.
TEST(GnssGeometry, InvalidParameters) {
  for (double invalid : {0.0, -0.2, std::numeric_limits<double>::infinity(),
                         std::numeric_limits<double>::quiet_NaN()}) {
    CHECK_EXCEPTION(gnss::CarrierPhase(kSatellite, kSatelliteClock, invalid),
                    std::invalid_argument);
    CHECK_EXCEPTION(
        gnss::DifferentialCarrierPhase(kSatellite, kSatellite, kBase, invalid),
        std::invalid_argument);
    CHECK_EXCEPTION(
        gnss::Doppler(kSatellite, kSatelliteVelocity, 0.0, kReceiver, invalid),
        std::invalid_argument);
  }
}

}  // namespace gnss_geometry
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}

/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * testGnssScenarioRunner.cpp
 * Regression tests for moving satellites, antenna kinematics and signal lock.
 * Author: Frank Dellaert
 */
#include <CppUnitLite/TestHarness.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/GnssModels.h>
#include <gtsam/navigation/GnssScenarioRunner.h>

#include <cmath>

using namespace gtsam;

namespace simulation_fixture {
// Local up at the north pole is ECEF +Z. Slot 1 is above this horizon.
Pose3 frame() { return Pose3(Rot3::Rz(0.7), Point3(0, 0, 6356752)); }

GnssConstellation gpsOnly(size_t seed) {
  GnssConstellation constellation(seed, 0);
  constellation.addGps();
  return constellation;
}

GnssSimulationParams noiseless() {
  GnssSimulationParams p;
  p.sigmaCode = p.sigmaPhase = p.sigmaRate = 0;
  return p;
}
}  // namespace simulation_fixture

using namespace simulation_fixture;

// Atlanta selects distinct IDs in azimuth order and shares them across bands.
TEST(GnssScenarioRunner, Atlanta) {
  GnssSimulationParams params;
  params.minElevation = M_PI / 12;
  const auto runner =
      GnssScenarioRunner::Atlanta(5, 20, 17, params, 8, 2, true);
  const auto data = runner.simulate(17);
  EXPECT_LONGS_EQUAL(8, runner.satelliteCount());
  const auto& frame = runner.enuFrame();
  EXPECT(assert_equal(Point3(240, -127.5, 8),
                      frame.transformTo(data.receiver(2, 0).position), 1e-8));
  double previous = -M_PI;
  for (size_t i = 0; i < runner.satelliteCount(); ++i) {
    const size_t id = runner.satelliteId(i);
    const Point3 enu = frame.transformTo(data.satellite(id, 0).position);
    const double azimuth = std::atan2(enu.x(), enu.y());
    EXPECT(azimuth > previous);
    previous = azimuth;
    EXPECT(data.hasObservation(1, id, 0, GnssBand::L1));
    EXPECT(data.hasObservation(2, id, 4, GnssBand::L2));
  }
  CHECK_EXCEPTION(runner.satelliteId(8), std::out_of_range);
  CHECK_EXCEPTION(GnssScenarioRunner::Atlanta(1, 1, 0, params, 0),
                  std::invalid_argument);
  params.minElevation = M_PI / 2;
  CHECK_EXCEPTION(GnssScenarioRunner::Atlanta(1, 1, 0, params),
                  std::invalid_argument);
}

// Differentiate ECEF coordinates, including the rotation of Earth.
TEST(GnssConstellation, OrbitsAndClocks) {
  const auto gps = gpsOnly(21);
  EXPECT_LONGS_EQUAL(24, gps.size());
  for (size_t id = 0; id < gps.size(); ++id) {
    const double t = 8123, h = 0.1;
    const auto state = gps.satellite(id, t);
    const auto a = gps.satellite(id, t - h), b = gps.satellite(id, t + h);
    DOUBLES_EQUAL(26559800.0, state.position.norm(), 1e-7);
    EXPECT(((b.position - a.position) / (2 * h) - state.velocity).norm() <
           1e-5);
    DOUBLES_EQUAL(state.clockDrift, (b.clockBias - a.clockBias) / (2 * h),
                  1e-17);
    EXPECT(state.position == gpsOnly(21).satellite(id, t).position);
    EXPECT(state.position == gpsOnly(22).satellite(id, t).position);
    EXPECT(state.clockBias != gpsOnly(22).satellite(id, t).clockBias);
  }
  CHECK_EXCEPTION(gps.satellite(24, 0), std::out_of_range);
}

// Check nominal plane assignments, Walker phasing, and absolute GPS time.
TEST(GnssConstellation, MixedOrbits) {
  const double reference = 1.4e9;
  GnssConstellation constellation(42, reference);
  constellation.addGps();
  constellation.addGalileo(-0.1, 0.4);
  EXPECT_LONGS_EQUAL(48, constellation.size());
  EXPECT(constellation.system(0) == GnssSystem::GPS);
  EXPECT(constellation.system(24) == GnssSystem::Galileo);
  EXPECT_LONGS_EQUAL(5, constellation.plane(23));
  EXPECT_LONGS_EQUAL(2, constellation.plane(47));
  DOUBLES_EQUAL(reference, constellation.referenceEpoch(), 0);
  EXPECT(constellation.satellite(27, 123).position ==
         constellation.satelliteAt(27, reference + 123).position);
  // Check the nominal node spacing and inter-plane Walker phase.
  const Rot3 firstPlane = Rot3::Rz(-0.1) * Rot3::Rx(56 * M_PI / 180);
  const Rot3 secondPlane =
      Rot3::Rz(-0.1 + 2 * M_PI / 3) * Rot3::Rx(56 * M_PI / 180);
  const Point3 firstSlot =
      firstPlane.unrotate(constellation.satellite(24, 0).position);
  const Point3 nextPlaneSlot =
      secondPlane.unrotate(constellation.satellite(32, 0).position);
  DOUBLES_EQUAL(0.4, std::atan2(firstSlot.y(), firstSlot.x()), 1e-12);
  DOUBLES_EQUAL(0.4 + M_PI / 12,
                std::atan2(nextPlaneSlot.y(), nextPlaneSlot.x()), 1e-12);
  DOUBLES_EQUAL(0, nextPlaneSlot.z(), 1e-7);
}

// Check satellite spacing and velocity at two times in each constellation.
TEST(GnssConstellation, SatelliteMotion) {
  GnssConstellation constellation(42, 1.4e9);
  constellation.addGps();
  constellation.addGalileo(-0.1, 0.4);
  for (double t : {0.0, 12345.0}) {
    const Vector3 first = constellation.satellite(0, t).position.normalized();
    const Vector3 second = constellation.satellite(1, t).position.normalized();
    DOUBLES_EQUAL(std::cos((239.54 - 133.20) * M_PI / 180), first.dot(second),
                  1e-12);
    const auto a = constellation.satellite(24, t);
    const auto b = constellation.satellite(25, t);
    DOUBLES_EQUAL(29600e3, a.position.norm(), 1e-7);
    DOUBLES_EQUAL(std::cos(M_PI / 4),
                  a.position.normalized().dot(b.position.normalized()), 1e-12);
    const auto before = constellation.satellite(24, t - 0.1);
    const auto after = constellation.satellite(24, t + 0.1);
    EXPECT(((after.position - before.position) / 0.2 - a.velocity).norm() <
           1e-5);
  }
}

// Shift only the first GPS plane and compare equivalent Galileo phase inputs.
TEST(GnssConstellation, PlanePhases) {
  const double reference = 1.4e9;
  GnssConstellation constellation(42, reference);
  Vector gpsPhases = Vector::Zero(6);
  gpsPhases(0) = 0.2;
  constellation.addGps(0.3, gpsPhases);
  constellation.addGalileo(-0.1, 0.4);
  GnssConstellation shifted(42, reference);
  shifted.addGps(0.3, Vector::Zero(6));
  shifted.addGalileo(-0.1, Vector::Constant(3, 0.4));
  DOUBLES_EQUAL(std::cos(0.2),
                shifted.satellite(0, 0).position.normalized().dot(
                    constellation.satellite(0, 0).position.normalized()),
                1e-12);
  EXPECT(shifted.satellite(4, 0).position ==
         constellation.satellite(4, 0).position);
  EXPECT(shifted.satellite(47, 0).position ==
         constellation.satellite(47, 0).position);
  GnssConstellation commonPhase(42, reference);
  commonPhase.addGalileo(-0.1, Vector::Constant(1, 0.4));
  EXPECT(commonPhase.satellite(23, 0).position ==
         constellation.satellite(47, 0).position);
  CHECK_EXCEPTION(constellation.addGps(), std::invalid_argument);
  CHECK_EXCEPTION(shifted.addGalileo(0, Vector::Zero(2)),
                  std::invalid_argument);
}

// All signals use the correct carrier frequency and ionospheric scaling.
TEST(GnssScenarioRunner, MixedSignals) {
  auto constellation = gpsOnly(42);
  constellation.addGalileo();
  auto params = noiseless();
  GnssScenarioRunner runner(constellation, frame(), 5, 1, params);
  runner.addSatellite(1);
  runner.addSatellite(25);
  CHECK_EXCEPTION(runner.addSatellite(1, GnssBand::E1), std::invalid_argument);
  runner.addSlip(0, 25, 1, GnssBand::E5a, 3);
  runner.addDropout(0, 25, 2, 3, GnssBand::E5b);
  const auto data = runner.simulate(13);
  const auto state = data.receiver(0, 0);
  for (size_t id : {1, 25}) {
    const auto sat = data.satellite(id, 0);
    const auto primary = constellation.band(id, 0);
    const auto reference = data.truth(0, id, 0, primary);
    const size_t count = constellation.bandCount(id);
    EXPECT_LONGS_EQUAL(id == 1 ? 3 : 5, count);
    for (size_t index = 0; index < count; ++index) {
      const auto band = constellation.band(id, index);
      const auto obs = data.observation(0, id, 0, band);
      const auto truth = data.truth(0, id, 0, band);
      const double wavelength = GnssConstellation::wavelength(band);
      const double ratio = wavelength / GnssConstellation::wavelength(primary);
      DOUBLES_EQUAL(reference.ionosphere * ratio * ratio, truth.ionosphere,
                    1e-12);
      DOUBLES_EQUAL(reference.interSystemBias, truth.interSystemBias, 0);
      const gnss::Pseudorange code(sat.position, sat.clockBias);
      DOUBLES_EQUAL(code(state.position, state.clockBias) + truth.commonBias +
                        truth.ionosphere + truth.interSystemBias +
                        truth.receiverCodeBias,
                    obs.code, 1e-8);
      DOUBLES_EQUAL(code(state.position, state.clockBias) + truth.commonBias -
                        truth.ionosphere + truth.interSystemBias +
                        wavelength * truth.ambiguity(),
                    obs.phase, 1e-8);
    }
  }
  DOUBLES_EQUAL(1575.42e6, GnssConstellation::frequency(GnssBand::L1), 0);
  DOUBLES_EQUAL(1227.60e6, GnssConstellation::frequency(GnssBand::L2), 0);
  DOUBLES_EQUAL(1176.45e6, GnssConstellation::frequency(GnssBand::L5), 0);
  DOUBLES_EQUAL(1575.42e6, GnssConstellation::frequency(GnssBand::E1), 0);
  DOUBLES_EQUAL(1176.45e6, GnssConstellation::frequency(GnssBand::E5a), 0);
  DOUBLES_EQUAL(1207.14e6, GnssConstellation::frequency(GnssBand::E5b), 0);
  DOUBLES_EQUAL(1191.795e6, GnssConstellation::frequency(GnssBand::E5), 0);
  DOUBLES_EQUAL(1278.75e6, GnssConstellation::frequency(GnssBand::E6), 0);
  EXPECT(!data.hasObservation(0, 1, 0, GnssBand::E1));
  DOUBLES_EQUAL(0, data.truth(0, 1, 0, GnssBand::L1).interSystemBias, 0);
  EXPECT(data.truth(0, 25, 0, GnssBand::E1).interSystemBias != 0);
  EXPECT_LONGS_EQUAL(1, data.truth(0, 25, 1, GnssBand::E5a).arc);
  EXPECT_LONGS_EQUAL(0, data.truth(0, 25, 1, GnssBand::E1).arc);
  EXPECT(!data.hasObservation(0, 25, 2, GnssBand::E5b));
  EXPECT(data.hasObservation(0, 25, 2, GnssBand::E5a));
  EXPECT_LONGS_EQUAL(1, data.truth(0, 25, 4, GnssBand::E5b).arc);

  // Enabling more bands and satellites leaves this receiver's L1 data paired.
  GnssScenarioRunner single(constellation, frame(), 5, 1, params);
  single.addSatellite(1, GnssBand::L1);
  const auto singleData = single.simulate(13);
  for (size_t k = 0; k < 5; ++k) {
    const auto a = data.observation(0, 1, k, GnssBand::L1);
    const auto b = singleData.observation(0, 1, k, GnssBand::L1);
    DOUBLES_EQUAL(a.code, b.code, 0);
    DOUBLES_EQUAL(a.phase, b.phase, 0);
    DOUBLES_EQUAL(a.rangeRate, b.rangeRate, 0);
  }
}

// Receiver hardware offsets persist through slips and outages and affect
// only code, including distinct signals at the same carrier frequency.
TEST(GnssScenarioRunner, ReceiverCodeBiases) {
  auto constellation = gpsOnly(42);
  constellation.addGalileo();
  const auto simulate = [&](double sigma) {
    GnssSimulationParams params;
    params.sigmaReceiverCodeBias = sigma;
    GnssScenarioRunner runner(constellation, frame(), 5, 1, params);
    for (size_t id : {1, 25, 26}) runner.addSatellite(id);
    runner.addAntenna(ConstantTwistScenario(Vector3::Zero(), Vector3::Zero()),
                      Point3::Zero());
    runner.addSlip(1, 1, 1, 5);
    runner.addDropout(1, 1, 2, 3);
    return runner.simulate(42);
  };

  const auto data = simulate(1.0);
  const auto reference = simulate(0.0);
  // Epochs 0, 1 and 4 cover acquisition, a slip and reacquisition.
  for (const auto& [id, band] : {std::make_pair(size_t{1}, GnssBand::L1),
                                 std::make_pair(size_t{1}, GnssBand::L2),
                                 std::make_pair(size_t{1}, GnssBand::L5),
                                 std::make_pair(size_t{25}, GnssBand::E5a),
                                 std::make_pair(size_t{26}, GnssBand::E5a)}) {
    const double bias = data.truth(1, id, 0, band).receiverCodeBias;
    EXPECT((bias == 0.0) == (band == GnssBand::L1));
    for (size_t k : {0, 1, 4}) {
      const auto obs = data.observation(1, id, k, band);
      const auto ref = reference.observation(1, id, k, band);
      DOUBLES_EQUAL(bias, data.truth(1, id, k, band).receiverCodeBias, 0);
      DOUBLES_EQUAL(0.0, reference.truth(1, id, k, band).receiverCodeBias, 0);
      DOUBLES_EQUAL(bias, obs.code - ref.code, 1e-8);
      DOUBLES_EQUAL(ref.phase, obs.phase, 0);
      DOUBLES_EQUAL(ref.rangeRate, obs.rangeRate, 0);
    }
  }
  DOUBLES_EQUAL(data.truth(1, 25, 0, GnssBand::E5a).receiverCodeBias,
                data.truth(1, 26, 0, GnssBand::E5a).receiverCodeBias, 0);
  EXPECT(data.truth(1, 1, 0, GnssBand::L5).receiverCodeBias !=
         data.truth(1, 25, 0, GnssBand::E5a).receiverCodeBias);
  EXPECT(data.truth(1, 1, 0, GnssBand::L2).receiverCodeBias !=
         data.truth(1, 1, 0, GnssBand::L5).receiverCodeBias);
  EXPECT(data.truth(0, 1, 0, GnssBand::L2).receiverCodeBias !=
         data.truth(1, 1, 0, GnssBand::L2).receiverCodeBias);
}

// The default Galileo/GPS offset shifts code and phase together.
TEST(GnssScenarioRunner, DefaultInterSystemBias) {
  auto constellation = gpsOnly(42);
  constellation.addGalileo();
  GnssSimulationParams params;
  DOUBLES_EQUAL(2.0, params.sigmaInterSystemBias, 0);
  const auto simulate = [&]() {
    GnssScenarioRunner runner(constellation, frame(), 3, 1, params);
    runner.addSatellite(1);
    runner.addSatellite(25);
    return runner.simulate(42);
  };
  const auto data = simulate();
  params.sigmaInterSystemBias = 0.0;
  const auto reference = simulate();
  const double bias = data.truth(0, 25, 0, GnssBand::E1).interSystemBias;
  EXPECT(bias != 0.0);
  for (const auto& [id, band] : {std::make_pair(size_t{1}, GnssBand::L1),
                                 std::make_pair(size_t{25}, GnssBand::E1),
                                 std::make_pair(size_t{25}, GnssBand::E5a)}) {
    const double expected = id == 1 ? 0.0 : bias;
    for (size_t k : {0, 1, 2}) {
      const auto obs = data.observation(0, id, k, band);
      const auto ref = reference.observation(0, id, k, band);
      DOUBLES_EQUAL(expected, data.truth(0, id, k, band).interSystemBias, 0);
      DOUBLES_EQUAL(0.0, reference.truth(0, id, k, band).interSystemBias, 0);
      DOUBLES_EQUAL(expected, obs.code - ref.code, 1e-8);
      DOUBLES_EQUAL(expected, obs.phase - ref.phase, 1e-8);
      DOUBLES_EQUAL(ref.rangeRate, obs.rangeRate, 0);
      DOUBLES_EQUAL(reference.truth(0, id, k, band).receiverCodeBias,
                    data.truth(0, id, k, band).receiverCodeBias, 0);
    }
  }
}

// L1 delay changes smoothly in time and its increments scale with sqrt(dt).
TEST(GnssScenarioRunner, IonosphereRandomWalk) {
  const auto simulate = [](size_t epochs, double dt, double walk) {
    auto params = noiseless();
    params.ionosphereRandomWalk = walk;
    GnssScenarioRunner runner(gpsOnly(42), frame(), epochs, dt, params);
    runner.addSatellite(1);
    runner.addAntenna(ConstantTwistScenario(Vector3::Zero(), Vector3::Zero()),
                      Point3::Zero());
    return runner.simulate(42);
  };
  constexpr size_t epochs = 121;
  const double sigma = GnssSimulationParams().ionosphereRandomWalk;
  const auto data = simulate(epochs, 1, sigma);
  const auto slower = simulate(epochs, 4, sigma);
  const auto frozen = simulate(epochs, 1, 0);
  const auto prefix = simulate(10, 1, sigma);

  const auto l1 = GnssBand::L1, l2 = GnssBand::L2;
  const double ratio =
      GnssConstellation::frequency(l1) / GnssConstellation::frequency(l2);
  const double initial = data.truth(0, 1, 0, l1).ionosphere;
  EXPECT(initial >= 2 && initial <= 8);
  double sumSquares = 0;
  for (size_t k = 1; k < epochs; ++k) {
    const double delay = data.truth(0, 1, k, l1).ionosphere;
    const double delta = delay - data.truth(0, 1, k - 1, l1).ionosphere;
    sumSquares += delta * delta;
    DOUBLES_EQUAL(initial, frozen.truth(0, 1, k, l1).ionosphere, 0);
    DOUBLES_EQUAL(2 * (delay - initial),
                  slower.truth(0, 1, k, l1).ionosphere - initial, 1e-12);
    DOUBLES_EQUAL(delay, data.truth(1, 1, k, l1).ionosphere, 0);
    DOUBLES_EQUAL(ratio * ratio * delay, data.truth(0, 1, k, l2).ionosphere,
                  1e-12);
  }
  const double rms = std::sqrt(sumSquares / (epochs - 1));
  DOUBLES_EQUAL(0.01, rms, 0.003);
  for (size_t k = 0; k < 10; ++k) {
    DOUBLES_EQUAL(data.truth(0, 1, k, l1).ionosphere,
                  prefix.truth(0, 1, k, l1).ionosphere, 0);
  }
}

// The elevation mask applies to each epoch, including rise and set.
TEST(GnssScenarioRunner, Mask) {
  const auto gps = gpsOnly(42);
  auto params = noiseless();
  params.minElevation = 0.25;
  GnssScenarioRunner runner(gps, frame(), 13, 3600, params);
  runner.addSatellite(1);
  const auto data = runner.simulate(12);
  size_t seen = 0;
  for (size_t k = 0; k < 13; ++k) {
    const bool visible =
        gps.elevation(frame(), 1, 3600 * k) >= params.minElevation;
    EXPECT(visible == data.hasObservation(0, 1, k, GnssBand::L1));
    seen += visible;
  }
  EXPECT(seen > 0 && seen < 13);
}

// Check both bands against an independent range and a numerical time
// derivative.
TEST(GnssScenarioRunner, RotatingRig) {
  const double h = 0.001;
  GnssScenarioRunner runner(gpsOnly(42), frame(), 3, h, noiseless());
  runner.addSatellite(1);
  const ConstantTwistScenario motion(Vector3(0, 0, 0.5), Vector3(2, 0, 0));
  runner.addAntenna(motion, Point3(0, -0.5334, 0));
  runner.addAntenna(motion, Point3(0, 0.5334, 0));
  const auto data = runner.simulate(12);
  const auto rx = data.receiver(1, 1);
  DOUBLES_EQUAL(1.0668, (rx.position - data.receiver(2, 1).position).norm(),
                1e-9);
  EXPECT((rx.velocity - frame().rotation().rotate(motion.rotation(h).rotate(
                            Vector3(2 + 0.5334 * 0.5, 0, 0))))
             .norm() < 1e-10);
  auto range = [&](size_t k) {
    const auto r = data.receiver(1, k), s = data.satellite(1, k);
    return (s.position - r.position).norm() +
           gnss::OMGE / gnss::C_LIGHT *
               (s.position.x() * r.position.y() -
                s.position.y() * r.position.x()) +
           gnss::C_LIGHT * (r.clockBias - s.clockBias);
  };
  for (GnssBand band : {GnssBand::L1, GnssBand::L2, GnssBand::L5}) {
    const auto obs = data.observation(1, 1, 1, band);
    const auto truth = data.truth(1, 1, 1, band);
    const double lambda = GnssConstellation::wavelength(band);
    DOUBLES_EQUAL(
        range(1) + truth.commonBias + truth.ionosphere + truth.receiverCodeBias,
        obs.code, 1e-8);
    DOUBLES_EQUAL(range(1) + truth.commonBias - truth.ionosphere +
                      lambda * truth.ambiguity(),
                  obs.phase, 1e-8);
    DOUBLES_EQUAL((range(2) - range(0)) / (2 * h), obs.rangeRate, 1e-5);
    DOUBLES_EQUAL(data.truth(0, 1, 1, band).satellitePhase,
                  truth.satellitePhase, 0);
    DOUBLES_EQUAL(data.truth(2, 1, 1, band).commonBias, truth.commonBias, 0);
    EXPECT(truth.ambiguity() != truth.integerAmbiguity);
  }
}

// A clock walk must agree with consecutive DopplerFactor biases at truth.
TEST(GnssScenarioRunner, ClockWalkDoppler) {
  auto params = noiseless();
  params.receiverClockStep = 2e-9;
  const double dt = 0.25;
  const GnssBand band = GnssBand::L1;
  GnssScenarioRunner runner(gpsOnly(42), frame(), 5, dt, params);
  runner.addSatellite(1, band);
  const auto data = runner.simulate(9);
  DOUBLES_EQUAL(0.0, data.receiver(0, 0).clockDrift, 0.0);
  EXPECT(data.receiver(0, 1).clockBias != data.receiver(0, 0).clockBias);
  for (size_t k = 1; k < 5; ++k) {
    const auto rx = data.receiver(0, k);
    const auto sat = data.satellite(1, k);
    DopplerFactor factor(Key{0}, Key{1}, Key{2}, dt);
    factor.add({sat.position, sat.velocity, rx.position, sat.clockDrift},
               data.observation(0, 1, k, band).rangeRate);
    Values values;
    values.insert(0, rx.velocity);
    values.insert(1, data.receiver(0, k - 1).clockBias);
    values.insert(2, rx.clockBias);
    DOUBLES_EQUAL(0.0, factor.unwhitenedError(values)[0], 1e-10);
  }
}

// Equal user seeds must not replay the same draws at different physical scales.
TEST(GnssScenarioRunner, SeparateClockStreams) {
  constexpr size_t seed = 42;
  auto constellation = gpsOnly(seed);
  constellation.addGalileo();
  GnssScenarioRunner runner(constellation, frame(), 1, 1.0, {});
  runner.addSatellite(1, GnssBand::L1);
  const auto data = runner.simulate(seed);
  const auto base = data.receiver(0, 0);
  const auto galileo = constellation.satellite(24, 0);
  const auto gps = constellation.satellite(0, 0);
  const double phase = data.truth(0, 1, 0, GnssBand::L1).receiverPhase;

  // Undo each uniform draw's shift and scale to compare on [-1, 1].
  EXPECT(std::abs(galileo.clockBias / 5e-4 - base.clockBias / 80e-9) > 1e-6);
  EXPECT(std::abs(galileo.clockDrift / 1e-10 -
                  base.clockDrift * gnss::C_LIGHT / 0.5) > 1e-6);
  EXPECT(std::abs(gps.clockBias / 5e-4 - (phase - 0.5) / 0.45) > 1e-6);

  GnssConstellation reversed(seed, 0);
  reversed.addGalileo();
  reversed.addGps();
  DOUBLES_EQUAL(galileo.clockBias, reversed.satellite(0, 0).clockBias, 0.0);
  DOUBLES_EQUAL(gps.clockBias, reversed.satellite(24, 0).clockBias, 0.0);
}

// Events affect only the selected receiver.
TEST(GnssScenarioRunner, Tracking) {
  GnssScenarioRunner runner(gpsOnly(1), frame(), 8, 1, {});
  runner.addSatellite(1, GnssBand::L1);
  runner.addAntenna(ConstantTwistScenario(Vector3::Zero(), Vector3::Zero()),
                    Point3::Zero());
  const auto clean = runner.simulate(15);
  runner.addSlip(1, 1, 2, -5);
  runner.addDropout(1, 1, 4, 6);
  const auto data = runner.simulate(15);
  EXPECT_LONGS_EQUAL(0, data.truth(1, 1, 1, GnssBand::L1).arc);
  EXPECT_LONGS_EQUAL(1, data.truth(1, 1, 2, GnssBand::L1).arc);
  DOUBLES_EQUAL(-5,
                data.truth(1, 1, 2, GnssBand::L1).ambiguity() -
                    data.truth(1, 1, 1, GnssBand::L1).ambiguity(),
                1e-12);
  for (size_t k = 4; k <= 6; ++k) {
    EXPECT(!data.hasObservation(1, 1, k, GnssBand::L1));
    CHECK_EXCEPTION(data.observation(1, 1, k, GnssBand::L1), std::out_of_range);
    EXPECT(data.hasObservation(0, 1, k, GnssBand::L1));
  }
  EXPECT_LONGS_EQUAL(2, data.truth(1, 1, 7, GnssBand::L1).arc);
  EXPECT_LONGS_EQUAL(0, data.truth(0, 1, 7, GnssBand::L1).arc);
  EXPECT(!data.hasObservation(1, 1, 7, GnssBand::L2));
  DOUBLES_EQUAL(clean.observation(0, 1, 7, GnssBand::L1).code,
                data.observation(0, 1, 7, GnssBand::L1).code, 0);
  DOUBLES_EQUAL(data.observation(1, 1, 7, GnssBand::L1).phase,
                runner.simulate(15).observation(1, 1, 7, GnssBand::L1).phase,
                0);
  EXPECT(data.observation(1, 1, 7, GnssBand::L1).code !=
         runner.simulate(16).observation(1, 1, 7, GnssBand::L1).code);
}

// Reject invalid inputs before accessing any trajectory.
TEST(GnssScenarioRunner, InvalidInputs) {
  const auto gps = gpsOnly(1);
  auto p = noiseless();
  CHECK_EXCEPTION(GnssScenarioRunner(gps, frame(), 0, 1, p),
                  std::invalid_argument);
  CHECK_EXCEPTION(GnssScenarioRunner(gps, frame(), 1, -1, p),
                  std::invalid_argument);
  GnssScenarioRunner runner(gps, frame(), 3, 1, p);
  runner.addSatellite(1);
  CHECK_EXCEPTION(runner.addSatellite(1), std::invalid_argument);
  CHECK_EXCEPTION(runner.addDropout(0, 1, 2, 1), std::invalid_argument);
  CHECK_EXCEPTION(runner.addSlip(1, 1, 1, 2), std::out_of_range);
  CHECK_EXCEPTION(runner.addSlip(0, 1, 3, 2), std::out_of_range);
  p.sigmaCode = -1;
  CHECK_EXCEPTION(GnssScenarioRunner(gps, frame(), 3, 1, p),
                  std::invalid_argument);
  p = noiseless();
  p.sigmaReceiverCodeBias = -1;
  CHECK_EXCEPTION(GnssScenarioRunner(gps, frame(), 3, 1, p),
                  std::invalid_argument);
  p = noiseless();
  p.ionosphereRandomWalk = -1;
  CHECK_EXCEPTION(GnssScenarioRunner(gps, frame(), 3, 1, p),
                  std::invalid_argument);
}

int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}

/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 *  @file   testDifferentialGnssFactor.cpp
 *  @author Frank Dellaert
 *  Tests for Differential, ReceiverDifference, SatelliteDifference, and
 *  DoubleDifference GNSS factors.
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/discrete/DiscreteValues.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/gnss/AmbiguityGraph.h>
#include <gtsam/gnss/CarrierPhaseFactor.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/PseudorangeFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <cmath>
#include <vector>

namespace gnss = gtsam::gnss;
namespace noiseModel = gtsam::noiseModel;
using gtsam::AmbiguityCutSpaceFactor;
using gtsam::AmbiguityEdge;
using gtsam::AmbiguityGraph;
using gtsam::assert_equal;
using gtsam::BetweenFactor;
using gtsam::DifferentialCarrierPhaseFactor;
using gtsam::DifferentialCarrierPhaseFactorArm;
using gtsam::DifferentialPseudorangeFactor;
using gtsam::DifferentialPseudorangeFactorArm;
using gtsam::DiscreteValues;
using gtsam::DoubleDifferenceCarrierPhaseFactor;
using gtsam::DoubleDifferenceCarrierPhaseFactorArm;
using gtsam::DoubleDifferencePseudorangeFactor;
using gtsam::DoubleDifferencePseudorangeFactorArm;
using gtsam::GaussianFactorGraph;
using gtsam::GaussNewtonOptimizer;
using gtsam::GaussNewtonParams;
using gtsam::GnssAmbiguityResult;
using gtsam::GnssHybridAmbiguityResult;
using gtsam::Key;
using gtsam::KeyVector;
using gtsam::Marginals;
using gtsam::Matrix;
using gtsam::Matrix13;
using gtsam::NonlinearFactor;
using gtsam::NonlinearFactorGraph;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::Rot3;
using gtsam::ReceiverDifferenceCarrierPhaseFactor;
using gtsam::ReceiverDifferenceCarrierPhaseFactorArm;
using gtsam::ReceiverDifferencePseudorangeFactor;
using gtsam::ReceiverDifferencePseudorangeFactorArm;
using gtsam::SatelliteDifferenceCarrierPhaseFactor;
using gtsam::SatelliteDifferenceCarrierPhaseFactorArm;
using gtsam::SatelliteDifferencePseudorangeFactor;
using gtsam::SatelliteDifferencePseudorangeFactorArm;
using gtsam::Values;
using gtsam::Vector;
using gtsam::Vector3;
using gtsam::VectorValues;
using gtsam::symbol_shorthand::B;  // explicit per-sat bias [m]
using gtsam::symbol_shorthand::C;  // differential code clock [s]
using gtsam::symbol_shorthand::N;  // between-receiver SD ambiguity [cycles]
using gtsam::symbol_shorthand::Q;  // differential phase clock [s]
using gtsam::symbol_shorthand::X;  // rover ECEF position or Pose3

namespace {

constexpr auto kGpsL1 = gnss::CdmaSignal::GpsL1;
constexpr double kLambdaL1 = gnss::C_LIGHT / 1575.42e6;

std::vector<Point3> makeSatelliteGeometry(size_t numSats,
                                          double epochShift = 0.0) {
  std::vector<Point3> sats;
  sats.reserve(numSats);
  const double rOrb = 26560000.0;
  for (size_t s = 0; s < numSats; ++s) {
    const double az =
        2.0 * M_PI * static_cast<double>(s) / static_cast<double>(numSats) +
        0.15 * epochShift;
    const double el =
        0.35 + 0.1 * static_cast<double>(s % 4) + 0.02 * epochShift;
    const double rxy = rOrb * std::cos(el);
    sats.emplace_back(rxy * std::cos(az), rxy * std::sin(az),
                      rOrb * std::sin(el));
  }
  return sats;
}

// The clock that minimizes a factor's robust cost, by bisection on its
// gradient. The noise models under test iterate reweighted means instead.
double bisectClock(const NonlinearFactor& factor, Values values, Key clock,
                   double low, double high) {
  for (int i = 0; i < 100; ++i) {
    const double middle = 0.5 * (low + high);
    values.update(clock, middle);
    const VectorValues gradient = factor.linearize(values)->gradientAtZero();
    (gradient.at(clock)(0) > 0.0 ? high : low) = middle;
  }
  return 0.5 * (low + high);
}

}  // namespace

/* ************************************************************************* */
// Verifies ReceiverDifference and clock-projected double difference match
// correlated double differencing to machine precision (both state and
// covariance).
TEST(DifferentialGnssFactor, ExactEquivalenceWithClassicalDoubleDifferencing) {
  const size_t S = 6;
  const size_t T = 2;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112120.5, -4840080.3, 3980045.7);

  std::vector<double> trueN(S);
  for (size_t s = 0; s < S; ++s) {
    trueN[s] = static_cast<double>(4 * static_cast<int>(s) - 7) + 0.31;
  }

  NonlinearFactorGraph smartGraph, smarterGraph;
  Values smartInit, smarterInit;
  const Point3 initRover = roverPos + Vector3(0.8, -0.6, 0.5);
  smartInit.insert(X(1), initRover);
  smarterInit.insert(X(1), initRover);

  KeyVector ambKeys;
  for (size_t s = 0; s < S; ++s) {
    ambKeys.push_back(N(s));
    smartInit.insert(N(s), 0.0);
    smarterInit.insert(N(s), 0.0);
  }
  // Zero-sum cut-space gauge prior on rover SD ambiguities (zero bias on DD).
  const auto gauge = std::make_shared<AmbiguityCutSpaceFactor>(
      ambKeys, noiseModel::Unit::Create(1), 0.0);
  smartGraph.push_back(gauge);
  smarterGraph.push_back(gauge);

  struct EpochData {
    std::vector<Point3> sats;
    std::vector<double> zCodeSD, zPhaseSD, sigCodeSD, sigPhaseSD;
  };
  std::vector<EpochData> epochs(T);

  for (size_t t = 0; t < T; ++t) {
    epochs[t].sats = makeSatelliteGeometry(S, static_cast<double>(t));
    epochs[t].zCodeSD.resize(S);
    epochs[t].zPhaseSD.resize(S);
    epochs[t].sigCodeSD.resize(S);
    epochs[t].sigPhaseSD.resize(S);

    const double clkCode = 12.3 + 1.1 * static_cast<double>(t);
    const double clkPhase = -6.7 + 0.8 * static_cast<double>(t);
    smartInit.insert(C(t), 0.0);
    smartInit.insert(Q(t), 0.0);

    ReceiverDifferencePseudorangeFactor smartCode(X(1), C(t));
    ReceiverDifferenceCarrierPhaseFactor smartPhase(X(1), Q(t));
    DoubleDifferencePseudorangeFactor smarterCode(
        X(1), gnss::ClockElimination::Projection);
    DoubleDifferenceCarrierPhaseFactor smarterPhase(
        X(1), gnss::ClockElimination::Projection);
    for (size_t s = 0; s < S; ++s) {
      const double bCode = 5.0 * static_cast<double>(s) - 3.0 * t;
      const double bPhase = -2.5 * static_cast<double>(s) + 1.7 * t;
      const double rngBase = gnss::geometricRange(epochs[t].sats[s], basePos);
      const double rngRov = gnss::geometricRange(epochs[t].sats[s], roverPos);
      const double sigC = 0.35 + 0.05 * static_cast<double>(s % 3);
      const double sigP = 0.004 + 0.001 * static_cast<double>(s % 2);
      const double noiseC = 0.08 * std::sin(2.3 * s + 3.1 * t);
      const double noiseP = 0.001 * std::cos(1.3 * s + 2.7 * t);

      const double zRovC = rngRov + clkCode + bCode + noiseC;
      const double zBaseC = rngBase + bCode;
      const double zRovP =
          rngRov + clkPhase + bPhase + kLambdaL1 * trueN[s] + noiseP;
      const double zBaseP = rngBase + bPhase;

      epochs[t].zCodeSD[s] = zRovC - zBaseC;
      epochs[t].zPhaseSD[s] = zRovP - zBaseP;
      epochs[t].sigCodeSD[s] = sigC;
      epochs[t].sigPhaseSD[s] = sigP;

      const gnss::DifferencedPseudorange codeModel(basePos, epochs[t].sats[s],
                                                   epochs[t].sats[s]);
      const gnss::DifferencedCarrierPhase phaseModel(
          kGpsL1, basePos, epochs[t].sats[s], epochs[t].sats[s]);
      smartCode.add(codeModel, zRovC - zBaseC, sigC);
      smartPhase.add(N(s), phaseModel, zRovP - zBaseP, sigP);
      smarterCode.add(codeModel, zRovC - zBaseC, sigC);
      smarterPhase.add(N(s), phaseModel, zRovP - zBaseP, sigP);
    }
    smartGraph.add(smartCode);
    smartGraph.add(smartPhase);
    smarterGraph.add(smarterCode);
    smarterGraph.add(smarterPhase);
  }

  GaussNewtonParams gnParams;
  gnParams.relativeErrorTol = 1e-12;
  gnParams.absoluteErrorTol = 1e-12;
  const Values smartEst =
      GaussNewtonOptimizer(smartGraph, smartInit, gnParams).optimize();
  const Values smarterEst =
      GaussNewtonOptimizer(smarterGraph, smarterInit, gnParams).optimize();

  // Eliminating the clock must preserve the rover position. Rounding of ranges
  // near 2e7 m, amplified by the satellite geometry, exceeds 1e-8 m.
  EXPECT(assert_equal(smartEst.at<Point3>(X(1)), smarterEst.at<Point3>(X(1)),
                      1e-6));

  // Build classical correlated (S-1)x(S-1) double-difference reference (pivot
  // s=0).
  const Eigen::Index numDD = static_cast<Eigen::Index>(S - 1);
  Matrix D = Matrix::Zero(numDD, static_cast<Eigen::Index>(S));
  for (size_t s = 1; s < S; ++s) {
    D(static_cast<Eigen::Index>(s - 1), 0) = -1.0;
    D(static_cast<Eigen::Index>(s - 1), static_cast<Eigen::Index>(s)) = 1.0;
  }

  Point3 ddPos = initRover;
  Vector ddAmb = Vector::Zero(numDD);
  const Eigen::Index dimState = 3 + numDD;
  Matrix Hdd;
  for (int iter = 0; iter < 10; ++iter) {
    Hdd = Matrix::Zero(dimState, dimState);
    Vector gdd = Vector::Zero(dimState);
    for (size_t t = 0; t < T; ++t) {
      Vector eCodeSD(static_cast<Eigen::Index>(S));
      Vector ePhaseSD(static_cast<Eigen::Index>(S));
      Vector varC(static_cast<Eigen::Index>(S));
      Vector varP(static_cast<Eigen::Index>(S));
      Matrix JxSD(static_cast<Eigen::Index>(S), 3);
      for (size_t s = 0; s < S; ++s) {
        Matrix13 H_rcv;
        const double rngRov =
            gnss::geometricRange(epochs[t].sats[s], ddPos, H_rcv);
        const double rngBase = gnss::geometricRange(epochs[t].sats[s], basePos);
        const auto idx = static_cast<Eigen::Index>(s);
        eCodeSD(idx) = (rngRov - rngBase) - epochs[t].zCodeSD[s];
        ePhaseSD(idx) = (rngRov - rngBase) - epochs[t].zPhaseSD[s];
        varC(idx) = epochs[t].sigCodeSD[s] * epochs[t].sigCodeSD[s];
        varP(idx) = epochs[t].sigPhaseSD[s] * epochs[t].sigPhaseSD[s];
        JxSD.row(idx) = H_rcv;
      }
      const Matrix Wc = (D * varC.asDiagonal() * D.transpose()).inverse();
      const Matrix Wp = (D * varP.asDiagonal() * D.transpose()).inverse();

      Matrix Jc = Matrix::Zero(numDD, dimState);
      Jc.leftCols(3) = D * JxSD;
      Matrix Jp = Jc;
      Jp.rightCols(numDD) = kLambdaL1 * Matrix::Identity(numDD, numDD);

      const Vector rc = D * eCodeSD;
      const Vector rp = D * ePhaseSD + kLambdaL1 * ddAmb;

      Hdd += Jc.transpose() * Wc * Jc + Jp.transpose() * Wp * Jp;
      gdd += Jc.transpose() * Wc * rc + Jp.transpose() * Wp * rp;
    }
    const Vector step = -Hdd.ldlt().solve(gdd);
    ddPos = ddPos + Point3(step.head<3>());
    ddAmb += step.tail(numDD);
  }
  const Matrix ddCov = Hdd.inverse();

  EXPECT(assert_equal(ddPos, smartEst.at<Point3>(X(1)), 1e-6));
  EXPECT(assert_equal(ddPos, smarterEst.at<Point3>(X(1)), 1e-6));

  Vector smarterAmbVec(static_cast<Eigen::Index>(S));
  for (size_t s = 0; s < S; ++s) {
    smarterAmbVec(static_cast<Eigen::Index>(s)) = smarterEst.at<double>(N(s));
  }
  EXPECT(assert_equal(ddAmb, Vector(D * smarterAmbVec), 1e-7));

  const Marginals smartMarg(smartGraph, smartEst);
  const Marginals smarterMarg(smarterGraph, smarterEst);
  EXPECT(assert_equal(Matrix(ddCov.topLeftCorner(3, 3)),
                      smartMarg.marginalCovariance(X(1)), 1e-7));
  EXPECT(assert_equal(Matrix(ddCov.topLeftCorner(3, 3)),
                      smarterMarg.marginalCovariance(X(1)), 1e-7));
}

/* ************************************************************************* */
// Verifies analytical gradients match finite differences for Point3, Pose3+Arm,
// ecef_T_nav, and robust Huber M-estimators across the differential factor
// families.
TEST(DifferentialGnssFactor, AnalyticalGradientsMatchFiniteDifferences) {
  const auto sats = makeSatelliteGeometry(5, 0.25);
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112060.0, -4840035.0, 3980025.0);
  const Point3 leverArm(0.4, -0.25, 0.8);
  const gnss::LeverArm arm(leverArm);
  const Pose3 ecef_T_nav(Rot3::RzRyRx(0.2, -0.35, 0.15), basePos);
  const auto huber = noiseModel::mEstimator::Huber::Create(1.345);

  Values valsP3, valsPoseEcef, valsPoseNav;
  valsP3.insert(X(1), roverPos);
  valsP3.insert(Q(0), -2.4 / gnss::C_LIGHT);

  const Pose3 poseEcef(Rot3::RzRyRx(-0.25, 0.15, -0.4), roverPos);
  valsPoseEcef.insert(X(1), poseEcef);
  valsPoseEcef.insert(Q(0), -2.4 / gnss::C_LIGHT);

  const Pose3 poseNav(Rot3::RzRyRx(-0.25, 0.15, -0.4), Point3(60, -30, 15));
  valsPoseNav.insert(X(1), poseNav);
  valsPoseNav.insert(Q(0), -2.4 / gnss::C_LIGHT);

  DifferentialPseudorangeFactor diffCode(X(1), Q(0));
  DifferentialCarrierPhaseFactor diffPhase(X(1), Q(0));
  ReceiverDifferenceCarrierPhaseFactor smartPhase(X(1), Q(0));
  DoubleDifferenceCarrierPhaseFactor smarterPhase(
      X(1), gnss::ClockElimination::Projection);
  DoubleDifferenceCarrierPhaseFactor localPhase(
      X(1), ecef_T_nav, gnss::ClockElimination::Projection);
  ReceiverDifferenceCarrierPhaseFactorArm smartEcef(X(1), Q(0), arm);
  DoubleDifferenceCarrierPhaseFactorArm smarterEcef(
      X(1), arm, gnss::ClockElimination::Projection);
  ReceiverDifferenceCarrierPhaseFactorArm smartNav(X(1), Q(0), arm, ecef_T_nav);
  DoubleDifferenceCarrierPhaseFactorArm smarterNav(
      X(1), arm, ecef_T_nav, gnss::ClockElimination::Projection);
  ReceiverDifferencePseudorangeFactor smartHuber(X(1), Q(0), huber);
  ReceiverDifferencePseudorangeFactor smartL2(X(1), Q(0));
  DoubleDifferencePseudorangeFactor smarterHuber(
      X(1), gnss::ClockElimination::Projection, huber);
  ReceiverDifferencePseudorangeFactorArm smartCodeArm(X(1), Q(0), arm, huber);
  DoubleDifferencePseudorangeFactorArm smarterCodeArm(
      X(1), arm, gnss::ClockElimination::Projection, huber);
  SatelliteDifferencePseudorangeFactor satDiffCode(X(1));
  SatelliteDifferencePseudorangeFactor satDiffCodeHuber(
      X(1), gnss::ClockElimination::Projection, huber);
  SatelliteDifferencePseudorangeFactor satDiffCodeProj(
      X(1), gnss::ClockElimination::Projection);
  SatelliteDifferencePseudorangeFactorArm satDiffCodeEcef(X(1), arm);
  SatelliteDifferencePseudorangeFactorArm satDiffCodeNav(X(1), arm, ecef_T_nav);
  SatelliteDifferenceCarrierPhaseFactor satDiffPhase(X(1));
  SatelliteDifferenceCarrierPhaseFactor satDiffPhaseHuber(
      X(1), gnss::ClockElimination::Projection, huber);
  SatelliteDifferenceCarrierPhaseFactor satDiffPhaseProj(
      X(1), gnss::ClockElimination::Projection);
  SatelliteDifferenceCarrierPhaseFactorArm satDiffPhaseEcef(X(1), arm);
  SatelliteDifferenceCarrierPhaseFactorArm satDiffPhaseNav(X(1), arm,
                                                           ecef_T_nav);
  Values valsDiff;
  valsDiff.insert(X(1), roverPos);
  valsDiff.insert(Q(0), 1e-7);
  for (size_t s = 0; s < sats.size(); ++s) {
    const Key nk = N(s);
    const Key bk = B(s);
    const double nInit = 0.25 * static_cast<double>(s);
    valsP3.insert(nk, nInit);
    valsPoseEcef.insert(nk, nInit);
    valsPoseNav.insert(nk, nInit);
    valsDiff.insert(nk, nInit);
    const double bInit = 1.5 - 0.3 * static_cast<double>(s);
    valsP3.insert(bk, bInit);
    valsPoseEcef.insert(bk, bInit);
    valsPoseNav.insert(bk, bInit);
    valsDiff.insert(bk, bInit);

    const double rngBase = gnss::geometricRange(sats[s], basePos);
    const double rngP3 = gnss::geometricRange(sats[s], roverPos);
    const double rngEcef =
        gnss::geometricRange(sats[s], poseEcef.transformFrom(leverArm));
    const double rngNav = gnss::geometricRange(
        sats[s], (ecef_T_nav * poseNav).transformFrom(leverArm));

    const gnss::DifferencedCarrierPhase phaseModel(kGpsL1, basePos, sats[s],
                                                   sats[s]);
    smartPhase.add(nk, phaseModel, rngP3 + 0.15 - rngBase, 0.5);
    smarterPhase.add(nk, phaseModel, rngP3 + 0.15 - rngBase, 0.5);
    localPhase.add(nk, phaseModel, rngP3 + 0.15 - rngBase, 0.5);
    smartEcef.add(nk, phaseModel, rngEcef + 0.15 - rngBase, 0.5);
    smarterEcef.add(nk, phaseModel, rngEcef + 0.15 - rngBase, 0.5);
    smartNav.add(nk, phaseModel, rngNav + 0.15 - rngBase, 0.5);
    smarterNav.add(nk, phaseModel, rngNav + 0.15 - rngBase, 0.5);
    diffCode.add(bk, {sats[s], 0.0}, rngP3 + 0.2, 0.5);
    diffPhase.add(bk, nk, {kGpsL1, sats[s]}, rngP3 + 0.1, 0.5);
    const double sigmaSat = 0.35 + 0.12 * static_cast<double>(s);
    satDiffCode.add(bk, {sats[s], 0.0}, rngP3 + 0.2, sigmaSat);
    satDiffCodeProj.add(bk, {sats[s], 0.0}, rngP3 + 0.2, sigmaSat);
    satDiffCodeEcef.add(bk, {sats[s], 0.0}, rngEcef + 0.2, sigmaSat);
    satDiffCodeNav.add(bk, {sats[s], 0.0}, rngNav + 0.2, sigmaSat);
    satDiffPhase.add(bk, nk, {kGpsL1, sats[s]}, rngP3 + 0.1, sigmaSat);
    satDiffPhaseHuber.add(bk, nk, {kGpsL1, sats[s]},
                          rngP3 + (s == 2 ? 2.5 : 0.1), 0.2);
    satDiffPhaseProj.add(bk, nk, {kGpsL1, sats[s]}, rngP3 + 0.1, sigmaSat);
    satDiffPhaseEcef.add(bk, nk, {kGpsL1, sats[s]}, rngEcef + 0.1, sigmaSat);
    satDiffPhaseNav.add(bk, nk, {kGpsL1, sats[s]}, rngNav + 0.1, sigmaSat);

    // Inject a large outlier to exercise the Huber loss.
    const double outlier = s == 2 ? 2.5 : 0.05;
    satDiffCodeHuber.add(bk, {sats[s], 0.0}, rngP3 + outlier, 0.2);
    const gnss::DifferencedPseudorange codeModel(basePos, sats[s], sats[s]);
    const double codeMeas = rngP3 + outlier - rngBase;
    smartHuber.add(codeModel, codeMeas, 0.2);
    smartL2.add(codeModel, codeMeas, 0.2);
    smarterHuber.add(codeModel, codeMeas, 0.2);
    smartCodeArm.add(codeModel, codeMeas, 0.2);
    smarterCodeArm.add(codeModel, codeMeas, 0.2);
  }

  auto checkGradient = [&](const NonlinearFactor& factor, const Values& vals) {
    const auto gfg = GaussianFactorGraph({factor.linearize(vals)});
    const VectorValues grad = gfg.gradientAtZero();
    for (const Key k : factor.keys()) {
      const Vector gAnalytic = grad.at(k);
      const auto dim = gAnalytic.size();
      // Compare derivatives per meter of clock range to keep the finite
      // difference inside the same robust loss regime.
      const double units = k == Q(0) ? gnss::C_LIGHT : 1.0;
      const double step = 1e-4 / units;
      Vector gNum(dim);
      for (Eigen::Index d = 0; d < dim; ++d) {
        Vector delta = Vector::Zero(dim);
        delta(d) = step;
        VectorValues dvPlus, dvMinus;
        dvPlus.insert(k, delta);
        dvMinus.insert(k, -delta);
        const double ePlus = factor.error(vals.retract(dvPlus));
        const double eMinus = factor.error(vals.retract(dvMinus));
        gNum(d) = (ePlus - eMinus) / (2.0 * step);
      }
      EXPECT(
          assert_equal(Vector(gNum / units), Vector(gAnalytic / units), 1e-2));
    }
  };

  checkGradient(diffCode, valsDiff);
  checkGradient(diffPhase, valsDiff);
  checkGradient(smartPhase, valsP3);
  checkGradient(smarterPhase, valsP3);
  // Only the rover position changes frame. Base and satellite data stay ECEF.
  Values localValues = valsP3;
  localValues.update(X(1), ecef_T_nav.transformTo(roverPos));
  EXPECT(assert_equal(smarterPhase.unwhitenedError(valsP3),
                      localPhase.unwhitenedError(localValues), 1e-8));
  checkGradient(localPhase, localValues);
  checkGradient(smartEcef, valsPoseEcef);
  checkGradient(smarterEcef, valsPoseEcef);
  checkGradient(smartNav, valsPoseNav);
  checkGradient(smarterNav, valsPoseNav);
  EXPECT(smartHuber.error(valsP3) < smartL2.error(valsP3));
  checkGradient(smartHuber, valsP3);
  checkGradient(smarterHuber, valsP3);
  checkGradient(smartCodeArm, valsPoseEcef);
  checkGradient(smarterCodeArm, valsPoseEcef);
  checkGradient(satDiffCode, valsP3);
  checkGradient(satDiffCodeHuber, valsP3);
  checkGradient(satDiffCodeProj, valsP3);
  checkGradient(satDiffCodeEcef, valsPoseEcef);
  checkGradient(satDiffCodeNav, valsPoseNav);
  checkGradient(satDiffPhase, valsP3);
  checkGradient(satDiffPhaseHuber, valsP3);
  checkGradient(satDiffPhaseProj, valsP3);
  checkGradient(satDiffPhaseEcef, valsPoseEcef);
  checkGradient(satDiffPhaseNav, valsPoseNav);
}

/* ************************************************************************* */
// Minimizing a shared correction over two independent measurements gives
// the single-difference cost, with variances added and clock biases in seconds.
TEST(DifferentialGnssFactor, SharedCorrectionElimination) {
  const Point3 base(0, 0, 1), rover(0, 0, 2), sat(0, 0, 12);
  Values values;
  values.insert(X(0), base);
  values.insert(X(1), rover);
  values.insert(C(0), 1.0 / gnss::C_LIGHT);
  values.insert(C(1), 4.0 / gnss::C_LIGHT);
  values.insert(C(2), 3.0 / gnss::C_LIGHT);
  values.insert(N(0), 2.0);
  values.insert(N(1), 5.0);
  values.insert(N(2), 3.0);
  // Before subtracting the shared correction the code residuals are 1 and 4.
  const double wb = 1.0 / (0.3 * 0.3), wr = 1.0 / (0.4 * 0.4);
  values.insert(B(0), (wb + 4 * wr) / (wb + wr));
  DifferentialPseudorangeFactor cb(X(0), C(0)), cr(X(1), C(1));
  cb.add(B(0), {sat, 0.}, 11., 0.3);
  cr.add(B(0), {sat, 0.}, 10., 0.4);
  ReceiverDifferencePseudorangeFactor code(X(1), C(2));
  code.add({base, sat, sat}, -1., 0.5);
  DOUBLES_EQUAL(cb.error(values) + cr.error(values), code.error(values), 1e-12);

  // Each receiver contributes its own ambiguity in cycles.
  values.insert(B(1), (1.5 * wb + 5.25 * wr) / (wb + wr));
  DifferentialCarrierPhaseFactor pb(X(0), C(0)), pr(X(1), C(1));
  pb.add(B(1), N(0), {0.25, sat, 0.}, 11., 0.3);
  pr.add(B(1), N(1), {0.25, sat, 0.}, 10., 0.4);
  ReceiverDifferenceCarrierPhaseFactor phase(X(1), C(2));
  phase.add(N(2), {0.25, base, sat, sat}, -1., 0.5);
  DOUBLES_EQUAL(pb.error(values) + pr.error(values), phase.error(values),
                1e-12);
}

// A shared clock moves code and phase by the same range. Projecting the
// clock must remove that shift for unequal sigmas and repeated ambiguity keys.
TEST(DifferentialGnssFactor, ClockSecondsAndRepeatedKeys) {
  const Point3 p = Point3::Zero(), sat(0, 0, 10);
  Values values;
  values.insert(X(1), p);
  values.insert(C(0), 2. / gnss::C_LIGHT);
  values.insert(N(0), 2.);
  ReceiverDifferencePseudorangeFactor sc(X(1), C(0));
  ReceiverDifferenceCarrierPhaseFactor sp(X(1), C(0));
  DoubleDifferenceCarrierPhaseFactor projected(
      X(1), gnss::ClockElimination::Projection);
  sc.add({p, sat, sat}, -1., 1.);
  sc.add({p, sat, sat}, 3., 2.);
  const gnss::DifferencedCarrierPhase phase0(0.25, p, sat, sat),
      phase1(0.5, p, sat, sat);
  sp.add(N(0), phase0, -1., 1.);
  sp.add(N(0), phase1, 3., 2.);
  projected.add(N(0), phase0, -1., 1.);
  projected.add(N(0), phase1, 3., 2.);
  DOUBLES_EQUAL(4.625, sc.error(values), 1e-12);
  DOUBLES_EQUAL(6.125, sp.error(values), 1e-12);
  const Matrix j = sp.linearize(values)->augmentedJacobian();
  EXPECT_LONGS_EQUAL(6, j.cols());
  DOUBLES_EQUAL(gnss::C_LIGHT, j(0, 3), 1e-7);
  DOUBLES_EQUAL(0.5 * gnss::C_LIGHT, j(1, 3), 1e-7);
  DOUBLES_EQUAL(0.25, j(0, 4), 1e-12);
  DOUBLES_EQUAL(0.25, j(1, 4), 1e-12);
  const Matrix reduced = projected.linearize(values)->augmentedJacobian();
  Matrix withoutClock(2, 5);
  withoutClock << j.leftCols(3), j.rightCols(2);
  const Vector direction = j.col(3).normalized();
  EXPECT(assert_equal(
      Matrix(withoutClock - direction * (direction.transpose() * withoutClock)),
      reduced, 1e-12));
  DOUBLES_EQUAL(0.5 * reduced.col(4).squaredNorm(), projected.error(values),
                1e-12);
  const DoubleDifferencePseudorangeFactor empty(
      X(1), gnss::ClockElimination::Projection);
  DOUBLES_EQUAL(0., empty.error(Values()), 0.);
  EXPECT_LONGS_EQUAL(0, empty.linearize(Values())->size());
  DoubleDifferencePseudorangeFactor single(X(1),
                                           gnss::ClockElimination::Projection);
  single.add({p, sat, sat}, -1., 2.);
  DOUBLES_EQUAL(0., single.error(values), 1e-12);
  EXPECT(single.linearize(values)->augmentedJacobian().isZero(1e-12));
}

// Corrections and ambiguities have separate slot maps and retain insertion
// order.
TEST(DifferentialGnssFactor, RepeatedCorrectionAndAmbiguity) {
  const Point3 p = Point3::Zero(), sat(0, 0, 10);
  DifferentialCarrierPhaseFactor batch(X(1), C(0));
  batch.add(B(2), N(3), {0.25, sat, 0.}, 10.);
  batch.add(B(1), N(3), {0.5, sat, 0.}, 10.);
  batch.add(B(2), N(4), {0.5, sat, 0.}, 10.);
  const auto built = batch.clone();
  CHECK_EXCEPTION(batch.add(B(1), B(2), {0.5, sat, 0.}, 10.),
                  std::invalid_argument);
  CHECK_EXCEPTION(batch.add(B(3), C(0), {0.5, sat, 0.}, 10.),
                  std::invalid_argument);
  EXPECT(batch.equals(*built));
  const KeyVector keys{X(1), C(0), B(2), B(1), N(3), N(4)};
  EXPECT(keys == batch.keys());
  Values values;
  values.insert(X(1), p);
  for (size_t i = 1; i < keys.size(); ++i) values.insert(keys[i], 0.);
  const Matrix j = batch.linearize(values)->augmentedJacobian();
  const Matrix expected{
      {-1., 0., 0.25, 0.}, {0., -1., 0.5, 0.}, {-1., 0., 0., 0.5}};
  EXPECT(assert_equal(expected, Matrix(j.middleCols(4, 4)), 1e-12));
}

// A clock prior lets ReceiverDifference factors recover the rover position
// with three satellites when double differencing is rank-deficient.
TEST(DifferentialGnssFactor, TemporalClockSmoothnessImprovesPositioning) {
  const auto sats0 = makeSatelliteGeometry(5, 0.0);
  const auto sats1 = makeSatelliteGeometry(3, 1.0);

  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 rover0(1112100.0, -4840050.0, 3980030.0);
  const Point3 rover1(1112110.0, -4840040.0, 3980035.0);
  const double clkRover = 17.5;

  ReceiverDifferencePseudorangeFactor batch0(X(1), C(0)), batch1(X(2), C(1));
  for (const Point3& sat : sats0) {
    batch0.add({basePos, sat, sat},
               gnss::geometricRange(sat, rover0) + clkRover -
                   gnss::geometricRange(sat, basePos),
               0.1);
  }
  for (const Point3& sat : sats1) {
    batch1.add({basePos, sat, sat},
               gnss::geometricRange(sat, rover1) + clkRover -
                   gnss::geometricRange(sat, basePos),
               0.1);
  }
  NonlinearFactorGraph graph;
  graph.add(batch0);
  graph.add(batch1);
  graph.emplace_shared<BetweenFactor<double>>(
      C(0), C(1), 0.0, noiseModel::Isotropic::Sigma(1, 0.01 / gnss::C_LIGHT));

  Values init;
  init.insert(X(1), rover0 + Vector3(1.0, -1.0, 0.5));
  init.insert(X(2), rover1 + Vector3(-1.0, 1.0, -0.5));
  init.insert(C(0), 0.0);
  init.insert(C(1), 0.0);

  const Values est = GaussNewtonOptimizer(graph, init).optimize();
  EXPECT(assert_equal(rover0, est.at<Point3>(X(1)), 1e-5));
  EXPECT(assert_equal(rover1, est.at<Point3>(X(2)), 1e-5));
  DOUBLES_EQUAL(clkRover, gnss::C_LIGHT * est.at<double>(C(0)), 1e-5);
  DOUBLES_EQUAL(clkRover, gnss::C_LIGHT * est.at<double>(C(1)), 1e-5);
}

/* ************************************************************************* */
// Verifies clock-projected double difference factors and AmbiguityGraph handle
// a cycle slip.
TEST(DifferentialGnssFactor, PureCppHybridAmbiguityResolutionWithCycleSlip) {
  const size_t S = 7;
  const size_t T = 3;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112140.2, -4840095.6, 3980052.4);

  // Single-differenced ambiguities ΔN_{1,s} = N_{1,s} - N_{0,s} modeled as
  // parallel edges (receiver=1, satellite=0) so AmbiguityGraph's cycle space
  // yields all (S-1) DD cycles + the cycle-slip 2-cycle, and its cut space is
  // the single orthogonal zero-sum gauge prior sum_s ΔN_{1,s} = 0.
  std::vector<AmbiguityEdge> edges;
  std::vector<int> trueInts;
  for (size_t s = 0; s < S; ++s) {
    edges.emplace_back(1, 0, 0, N(s));
    trueInts.push_back(static_cast<int>(5 * s) - 11);
  }
  const size_t slipEdgeIdx = edges.size();
  edges.emplace_back(1, 0, 0, N(99));
  trueInts.push_back(trueInts[2] + 7);

  const AmbiguityGraph ambGraph(edges);
  LONGS_EQUAL(static_cast<long>(S), ambGraph.cycleBasis().rows());

  NonlinearFactorGraph graph;
  Values init;
  init.insert(X(1), roverPos + Vector3(1.5, -1.2, 0.9));
  for (const auto& edge : edges) {
    init.insert(edge.key, 0.0);
  }
  graph.push_back(ambGraph.cutSpaceFactors(1.0));

  for (size_t t = 0; t < T; ++t) {
    const auto sats = makeSatelliteGeometry(S, static_cast<double>(t));
    DoubleDifferencePseudorangeFactor code(X(1),
                                           gnss::ClockElimination::Projection);
    DoubleDifferenceCarrierPhaseFactor phase(
        X(1), gnss::ClockElimination::Projection);
    for (size_t s = 0; s < S; ++s) {
      const double bCode = 6.0 * static_cast<double>(s) - 2.0 * t;
      const double bPhase = -3.0 * static_cast<double>(s) + 1.5 * t;
      const double clkCode = 15.2 + 0.5 * t;
      const double clkPhase = -8.4 - 0.3 * t;
      const double rngBase = gnss::geometricRange(sats[s], basePos);
      const double rngRov = gnss::geometricRange(sats[s], roverPos);
      const double noiseC = 0.15 * std::sin(2.7 * s + 3.3 * t);
      const double noiseP = 0.0015 * std::cos(1.1 * s + 2.9 * t);
      const size_t eIdx = (s == 2 && t >= 2) ? slipEdgeIdx : s;

      code.add({basePos, sats[s], sats[s]},
               rngRov + clkCode + bCode + noiseC - (rngBase + bCode), 0.7);
      phase.add(edges[eIdx].key, {kGpsL1, basePos, sats[s], sats[s]},
                rngRov + clkPhase + bPhase + kLambdaL1 * trueInts[eIdx] +
                    noiseP - (rngBase + bPhase),
                0.0056);
    }
    graph.add(code);
    graph.add(phase);
  }

  const Values floatEst = GaussNewtonOptimizer(graph, init).optimize();
  const GnssAmbiguityResult mapRes =
      ambGraph.resolve(graph, floatEst, KeyVector{X(1)});
  const GnssHybridAmbiguityResult hybRes =
      ambGraph.resolveHybrid(graph, floatEst, KeyVector{X(1)}, 25);

  Vector trueNVec(static_cast<Eigen::Index>(trueInts.size()));
  for (size_t i = 0; i < trueInts.size(); ++i) {
    trueNVec(static_cast<Eigen::Index>(i)) = static_cast<double>(trueInts[i]);
  }
  const Vector trueCycles = ambGraph.cycleBasis() * trueNVec;
  EXPECT(assert_equal(trueCycles, mapRes.integerCycles, 1e-9));
  EXPECT(assert_equal(
      trueCycles, Vector(hybRes.integerCandidates.row(0).transpose()), 1e-9));
  DiscreteValues mode0;
  mode0[hybRes.modeKey.first] = 0;
  EXPECT(hybRes.posterior.discreteMarginal()(mode0) > 0.99);
  EXPECT((mapRes.targetState - Vector3(roverPos)).norm() < 0.01);
  EXPECT((hybRes.bieState() - Vector3(roverPos)).norm() < 0.01);
  const Matrix floatCov = Marginals(graph, floatEst).marginalCovariance(X(1));
  EXPECT(mapRes.targetCovariance.trace() < floatCov.trace());
}

/* ************************************************************************* */
// Gaussian and block-robust clock elimination give identical information.
TEST(DifferentialGnssFactor, CommonClockEliminationModes) {
  const auto sats = makeSatelliteGeometry(5, 0.0);
  const Point3 base(1112000.0, -4840000.0, 3980000.0);
  const Point3 rover = base + Point3(12, -7, 4);
  Values values;
  values.insert(X(0), rover);
  values.insert(X(1), Pose3(Rot3(), rover));
  for (size_t i = 0; i < sats.size(); ++i)
    values.insert(N(i), static_cast<double>(i));

  using Mode = gnss::ClockElimination;
  using Robust = noiseModel::mEstimator::Base;
  using Phase = gnss::DifferencedCarrierPhase;
  auto compare = [&](const auto& dd, const auto& projected) {
    EXPECT_LONGS_EQUAL(4, dd.dim());
    EXPECT_LONGS_EQUAL(5, projected.dim());
    DOUBLES_EQUAL(dd.error(values), projected.error(values), 1e-9);
    const Matrix A = dd.linearize(values)->augmentedJacobian();
    const Matrix B = projected.linearize(values)->augmentedJacobian();
    EXPECT(assert_equal(Matrix(A.transpose() * A), Matrix(B.transpose() * B),
                        1e-8));
  };

  for (const Robust::shared_ptr& robust :
       {Robust::shared_ptr{},
        Robust::shared_ptr(
            noiseModel::mEstimator::Huber::Create(1.345, Robust::Block))}) {
    DoubleDifferencePseudorangeFactor code(X(0), Mode::DoubleDifference,
                                           robust),
        projectedCode(X(0), Mode::Projection, robust);
    const gnss::LeverArm arm(Point3(0.2, -0.3, 0.5));
    DoubleDifferencePseudorangeFactorArm codeArm(
        X(1), arm, Mode::DoubleDifference, robust),
        projectedCodeArm(X(1), arm, Mode::Projection, robust);
    DoubleDifferenceCarrierPhaseFactor phase(X(0), Mode::DoubleDifference,
                                             robust),
        projectedPhase(X(0), Mode::Projection, robust);
    DoubleDifferenceCarrierPhaseFactorArm phaseArm(
        X(1), arm, Mode::DoubleDifference, robust),
        projectedPhaseArm(X(1), arm, Mode::Projection, robust);
    for (size_t i = 0; i < sats.size(); ++i) {
      const double range = gnss::geometricRange(sats[i], rover) -
                           gnss::geometricRange(sats[i], base);
      const double sigma = 0.4 + 0.3 * i;
      const double measured = range + static_cast<double>(i * i);
      const gnss::DifferencedPseudorange cr(base, sats[i], sats[i]);
      const Phase cp(kGpsL1, base, sats[i], sats[i]);
      code.add(cr, measured, sigma);
      projectedCode.add(cr, measured, sigma);
      codeArm.add(cr, measured, sigma);
      projectedCodeArm.add(cr, measured, sigma);
      phase.add(N(i), cp, measured, sigma);
      projectedPhase.add(N(i), cp, measured, sigma);
      phaseArm.add(N(i), cp, measured, sigma);
      projectedPhaseArm.add(N(i), cp, measured, sigma);
    }
    compare(code, projectedCode);
    compare(codeArm, projectedCodeArm);
    compare(phase, projectedPhase);
    compare(phaseArm, projectedPhaseArm);
  }
}

/* ************************************************************************* */
// Verifies SatelliteDifference projection matches explicit Gaussian receiver
// clock elimination for code and phase independently, and matches correlated
// reference differencing for Gaussian and block-Huber losses.
TEST(DifferentialGnssFactor, SatelliteDifferenceEquivalenceAndModes) {
  const auto sats = makeSatelliteGeometry(5, 0.1);
  const Point3 rover(1112080.0, -4840050.0, 3980030.0);
  const Pose3 pose(Rot3::RzRyRx(0.1, -0.2, 0.3), rover);

  Values vals;
  vals.insert(X(0), rover);
  vals.insert(X(1), pose);
  vals.insert(C(0), 0.0);
  for (size_t i = 0; i < sats.size(); ++i) {
    vals.insert(B(i), 2.0 - 0.5 * static_cast<double>(i));
    vals.insert(N(i), -3.0 + 1.5 * static_cast<double>(i));
  }

  // Compare SatelliteDifference (Projection) against Differential with its
  // explicit clock eliminated by Schur complement.
  DifferentialPseudorangeFactor diffCode(X(0), C(0));
  SatelliteDifferencePseudorangeFactor satCode(
      X(0), gnss::ClockElimination::Projection);
  DifferentialCarrierPhaseFactor diffPhase(X(0), C(0));
  SatelliteDifferenceCarrierPhaseFactor satPhase(
      X(0), gnss::ClockElimination::Projection);
  for (size_t i = 0; i < sats.size(); ++i) {
    const double rng = gnss::geometricRange(sats[i], rover);
    const double sigmaC = 0.3 + 0.2 * static_cast<double>(i);
    const double sigmaP = 0.005 + 0.002 * static_cast<double>(i);
    const double measC = rng + 12.5 + 0.4 * static_cast<double>(i * i);
    const double measP = rng - 4.2 + 0.02 * static_cast<double>(i * i);
    const gnss::Pseudorange obsC(sats[i], 0.0);
    const gnss::CarrierPhase obsP(kGpsL1, sats[i]);
    diffCode.add(B(i), obsC, measC, sigmaC);
    satCode.add(B(i), obsC, measC, sigmaC);
    diffPhase.add(B(i), N(i), obsP, measP, sigmaP);
    satPhase.add(B(i), N(i), obsP, measP, sigmaP);
  }

  auto checkSchurEquivalence = [&](const NonlinearFactor& withClock,
                                   const NonlinearFactor& projected) {
    const Matrix Jc = withClock.linearize(vals)->augmentedJacobian();
    const Matrix Jp = projected.linearize(vals)->augmentedJacobian();
    // Column 3 of Jc is the receiver clock bias. Project it out.
    const Vector clkCol = Jc.col(3);
    const Vector u = clkCol.normalized();
    Matrix withoutClock(Jc.rows(), Jc.cols() - 1);
    withoutClock << Jc.leftCols(3), Jc.rightCols(Jc.cols() - 4);
    const Matrix schurJ = withoutClock - u * (u.transpose() * withoutClock);
    EXPECT(assert_equal(schurJ, Jp, 1e-10));
    const double schurCost = 0.5 * schurJ.rightCols(1).squaredNorm();
    DOUBLES_EQUAL(schurCost, projected.error(vals), 1e-10 + 1e-13 * schurCost);
    EXPECT(assert_equal(Matrix(schurJ.transpose() * schurJ),
                        Matrix(Jp.transpose() * Jp), 1e-9));
  };

  checkSchurEquivalence(diffCode, satCode);
  checkSchurEquivalence(diffPhase, satPhase);

  // Compare Projection against DoubleDifference (correlated reference
  // differencing) for both Gaussian and Block-Huber losses, Point3 and Arm.
  using Mode = gnss::ClockElimination;
  using Robust = noiseModel::mEstimator::Base;
  for (const Robust::shared_ptr& robust :
       {Robust::shared_ptr{},
        Robust::shared_ptr(
            noiseModel::mEstimator::Huber::Create(1.345, Robust::Block))}) {
    SatelliteDifferencePseudorangeFactor codeProj(X(0), Mode::Projection,
                                                  robust),
        codeDd(X(0), Mode::DoubleDifference, robust);
    const gnss::LeverArm arm(Point3(0.25, -0.15, 0.4));
    SatelliteDifferencePseudorangeFactorArm codeArmProj(
        X(1), arm, Mode::Projection, robust),
        codeArmDd(X(1), arm, Mode::DoubleDifference, robust);
    SatelliteDifferenceCarrierPhaseFactor phaseProj(X(0), Mode::Projection,
                                                    robust),
        phaseDd(X(0), Mode::DoubleDifference, robust);
    SatelliteDifferenceCarrierPhaseFactorArm phaseArmProj(
        X(1), arm, Mode::Projection, robust),
        phaseArmDd(X(1), arm, Mode::DoubleDifference, robust);

    for (size_t i = 0; i < sats.size(); ++i) {
      const double rng = gnss::geometricRange(sats[i], rover);
      const double sigma = 0.35 + 0.18 * static_cast<double>(i);
      const double measured = rng + static_cast<double>(i * i);
      const gnss::Pseudorange obsC(sats[i], 0.0);
      const gnss::CarrierPhase obsP(kGpsL1, sats[i]);
      codeProj.add(B(i), obsC, measured, sigma);
      codeDd.add(B(i), obsC, measured, sigma);
      codeArmProj.add(B(i), obsC, measured, sigma);
      codeArmDd.add(B(i), obsC, measured, sigma);
      phaseProj.add(B(i), N(i), obsP, measured, sigma);
      phaseDd.add(B(i), N(i), obsP, measured, sigma);
      phaseArmProj.add(B(i), N(i), obsP, measured, sigma);
      phaseArmDd.add(B(i), N(i), obsP, measured, sigma);
    }

    auto compareModes = [&](const auto& proj, const auto& dd) {
      EXPECT_LONGS_EQUAL(static_cast<long>(sats.size()),
                         static_cast<long>(proj.dim()));
      EXPECT_LONGS_EQUAL(static_cast<long>(sats.size() - 1),
                         static_cast<long>(dd.dim()));
      DOUBLES_EQUAL(proj.error(vals), dd.error(vals), 1e-9);
      const Matrix A = proj.linearize(vals)->augmentedJacobian();
      const Matrix Bmat = dd.linearize(vals)->augmentedJacobian();
      EXPECT(assert_equal(Matrix(A.transpose() * A),
                          Matrix(Bmat.transpose() * Bmat), 1e-8));
    };

    compareModes(codeProj, codeDd);
    compareModes(codeArmProj, codeArmDd);
    compareModes(phaseProj, phaseDd);
    compareModes(phaseArmProj, phaseArmDd);
  }
}

/* ************************************************************************* */
// Verifies empty and single-observation batches, repeated/conflicting key
// roles, and cloning for SatelliteDifference factors.
TEST(DifferentialGnssFactor, SatelliteDifferenceEdgeCasesAndKeys) {
  const Point3 p = Point3::Zero(), sat(0, 0, 10);
  Values vals;
  vals.insert(X(1), p);
  vals.insert(B(1), 0.5);
  vals.insert(B(2), -0.3);
  vals.insert(N(3), 2.0);
  vals.insert(N(4), -1.0);

  for (const auto mode : {gnss::ClockElimination::Projection,
                          gnss::ClockElimination::DoubleDifference}) {
    const SatelliteDifferencePseudorangeFactor emptyCode(X(1), mode);
    const SatelliteDifferenceCarrierPhaseFactor emptyPhase(X(1), mode);
    EXPECT_LONGS_EQUAL(0, static_cast<long>(emptyCode.dim()));
    EXPECT_LONGS_EQUAL(0, static_cast<long>(emptyPhase.dim()));
    DOUBLES_EQUAL(0.0, emptyCode.error(vals), 0.0);
    DOUBLES_EQUAL(0.0, emptyPhase.error(vals), 0.0);
    EXPECT_LONGS_EQUAL(0, static_cast<long>(emptyCode.linearize(vals)->size()));
    EXPECT_LONGS_EQUAL(0,
                       static_cast<long>(emptyPhase.linearize(vals)->size()));

    SatelliteDifferencePseudorangeFactor singleCode(X(1), mode);
    singleCode.add(B(1), {sat, 0.0}, 10.5, 0.5);
    SatelliteDifferenceCarrierPhaseFactor singlePhase(X(1), mode);
    singlePhase.add(B(1), N(3), {0.25, sat, 0.0}, 10.5, 0.01);
    DOUBLES_EQUAL(0.0, singleCode.error(vals), 1e-12);
    DOUBLES_EQUAL(0.0, singlePhase.error(vals), 1e-12);
    if (mode == gnss::ClockElimination::Projection) {
      EXPECT_LONGS_EQUAL(1, static_cast<long>(singleCode.dim()));
      EXPECT(singleCode.linearize(vals)->augmentedJacobian().isZero(1e-12));
      EXPECT(singlePhase.linearize(vals)->augmentedJacobian().isZero(1e-12));
    } else {
      EXPECT_LONGS_EQUAL(0, static_cast<long>(singleCode.dim()));
      EXPECT_LONGS_EQUAL(0,
                         static_cast<long>(singleCode.linearize(vals)->size()));
      EXPECT_LONGS_EQUAL(
          0, static_cast<long>(singlePhase.linearize(vals)->size()));
    }
  }

  // Repeated correction/ambiguity keys in their own roles succeed, while
  // conflicting roles throw and leave the factor unchanged.
  SatelliteDifferenceCarrierPhaseFactor batch(X(1));
  batch.add(B(2), N(3), {0.25, sat, 0.0}, 10.0, 1.0);
  batch.add(B(1), N(3), {0.5, sat, 0.0}, 10.0, 1.0);
  batch.add(B(2), N(4), {0.5, sat, 0.0}, 10.0, 1.0);
  const auto cloned = batch.clone();
  EXPECT(batch.equals(*cloned));
  CHECK_EXCEPTION(batch.add(B(1), B(2), {0.5, sat, 0.0}, 10.0, 1.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(batch.add(B(3), X(1), {0.5, sat, 0.0}, 10.0, 1.0),
                  std::invalid_argument);
  CHECK_EXCEPTION(batch.add(B(3), B(3), {0.5, sat, 0.0}, 10.0, 1.0),
                  std::invalid_argument);
  EXPECT(batch.equals(*cloned));
  const KeyVector expectedKeys{X(1), B(2), B(1), N(3), N(4)};
  EXPECT(expectedKeys == batch.keys());
}

/* ************************************************************************* */
// Verifies exact common correction and ambiguity gauges for
// SatelliteDifference factors and invariance of physical position and integer
// cycles under gauge-only constraints.
TEST(DifferentialGnssFactor, SatelliteDifferenceGaugesAndInvariance) {
  const size_t S = 6;
  const size_t T = 2;
  const Point3 basePos(1112000.0, -4840000.0, 3980000.0);
  const Point3 roverPos(1112120.5, -4840080.3, 3980045.7);

  std::vector<int> trueBaseN(S), trueRovN(S);
  std::vector<AmbiguityEdge> edges;
  Vector trueNVec(static_cast<Eigen::Index>(2 * S));
  for (size_t s = 0; s < S; ++s) {
    trueBaseN[s] = 10 + static_cast<int>(2 * s);
    trueRovN[s] = trueBaseN[s] + static_cast<int>(3 * s) - 5;
    edges.emplace_back(0, s, 0, N(s));
    edges.emplace_back(1, s, 0, N(100 + s));
    trueNVec(static_cast<Eigen::Index>(2 * s)) =
        static_cast<double>(trueBaseN[s]);
    trueNVec(static_cast<Eigen::Index>(2 * s + 1)) =
        static_cast<double>(trueRovN[s]);
  }

  std::vector<SatelliteDifferencePseudorangeFactor> baseCodes, rovCodes;
  std::vector<SatelliteDifferenceCarrierPhaseFactor> basePhases, rovPhases;
  std::vector<KeyVector> corrCodeByEpoch(T), corrPhaseByEpoch(T);
  for (size_t t = 0; t < T; ++t) {
    const auto sats = makeSatelliteGeometry(S, static_cast<double>(t));
    SatelliteDifferencePseudorangeFactor baseCode(X(0)), rovCode(X(1));
    SatelliteDifferenceCarrierPhaseFactor basePhase(X(0)), rovPhase(X(1));
    for (size_t s = 0; s < S; ++s) {
      const Key bc = B(t * 20 + s);
      const Key bp = B(100 + t * 20 + s);
      const Key nb = N(s);
      const Key nr = N(100 + s);
      corrCodeByEpoch[t].push_back(bc);
      corrPhaseByEpoch[t].push_back(bp);

      const double bCode = 4.0 * static_cast<double>(s) - 7.0 + 0.5 * t;
      const double bPhase = -2.0 * static_cast<double>(s) + 3.0 - 0.3 * t;
      const double rngB = gnss::geometricRange(sats[s], basePos);
      const double rngR = gnss::geometricRange(sats[s], roverPos);
      const double noiseC = 0.05 * std::sin(1.7 * s + 2.3 * t);
      const double noiseP = 0.0005 * std::cos(2.1 * s + 1.9 * t);

      baseCode.add(bc, {sats[s], 0.0}, rngB + 11.0 - bCode, 0.3);
      rovCode.add(bc, {sats[s], 0.0}, rngR - 8.5 - bCode + noiseC, 0.3);
      basePhase.add(bp, nb, {kGpsL1, sats[s]},
                    rngB - 3.2 - bPhase + kLambdaL1 * trueBaseN[s], 0.004);
      rovPhase.add(bp, nr, {kGpsL1, sats[s]},
                   rngR + 6.4 - bPhase + kLambdaL1 * trueRovN[s] + noiseP,
                   0.004);
    }
    baseCodes.push_back(std::move(baseCode));
    rovCodes.push_back(std::move(rovCode));
    basePhases.push_back(std::move(basePhase));
    rovPhases.push_back(std::move(rovPhase));
  }

  // Verify exact gauge invariance of factor errors under common correction
  // shift and common ambiguity shift.
  Values v0;
  v0.insert(X(0), basePos);
  v0.insert(X(1), roverPos + Vector3(0.4, -0.3, 0.2));
  for (size_t s = 0; s < S; ++s) {
    v0.insert(B(s), 4.0 * static_cast<double>(s) - 7.0);
    v0.insert(B(100 + s), -2.0 * static_cast<double>(s) + 3.0);
    v0.insert(N(s), static_cast<double>(trueBaseN[s]));
    v0.insert(N(100 + s), static_cast<double>(trueRovN[s]));
  }
  Values vShifted = v0;
  for (size_t s = 0; s < S; ++s) {
    vShifted.update(B(s), v0.at<double>(B(s)) + 17.3);
    vShifted.update(B(100 + s), v0.at<double>(B(100 + s)) - 9.4);
    vShifted.update(N(s), v0.at<double>(N(s)) + 13.0);
    vShifted.update(N(100 + s), v0.at<double>(N(100 + s)) - 5.0);
  }
  DOUBLES_EQUAL(baseCodes[0].error(v0), baseCodes[0].error(vShifted), 1e-9);
  DOUBLES_EQUAL(rovCodes[0].error(v0), rovCodes[0].error(vShifted), 1e-9);
  DOUBLES_EQUAL(basePhases[0].error(v0), basePhases[0].error(vShifted), 1e-9);
  DOUBLES_EQUAL(rovPhases[0].error(v0), rovPhases[0].error(vShifted),
                1e-6 * std::max(1.0, rovPhases[0].error(v0)));

  // Solve with two different gauge anchor target values and verify physical
  // rover position and resolvable DD integer cycles are invariant.
  const AmbiguityGraph ambGraph(edges);
  auto solveWithGauge = [&](double corrTarget, double ambTarget) {
    NonlinearFactorGraph graph;
    graph.emplace_shared<gtsam::PriorFactor<Point3>>(
        X(0), basePos, noiseModel::Isotropic::Sigma(3, 1e-6));
    const auto unit = noiseModel::Unit::Create(1);
    for (size_t t = 0; t < T; ++t) {
      graph.add(baseCodes[t]);
      graph.add(rovCodes[t]);
      graph.add(basePhases[t]);
      graph.add(rovPhases[t]);
      // Anchor the common code-correction and phase-correction mode per epoch.
      graph.emplace_shared<AmbiguityCutSpaceFactor>(corrCodeByEpoch[t], unit,
                                                    corrTarget);
      graph.emplace_shared<AmbiguityCutSpaceFactor>(corrPhaseByEpoch[t], unit,
                                                    -corrTarget);
    }
    // Fix the ambiguity cut-space gauge (base ambiguities + common rover mode).
    for (size_t s = 0; s < S; ++s) {
      graph.emplace_shared<gtsam::PriorFactor<double>>(N(s), ambTarget, unit);
    }
    KeyVector rovAmbKeys;
    for (size_t s = 0; s < S; ++s) rovAmbKeys.push_back(N(100 + s));
    graph.emplace_shared<AmbiguityCutSpaceFactor>(rovAmbKeys, unit, ambTarget);

    Values init;
    init.insert(X(0), basePos);
    init.insert(X(1), roverPos + Vector3(1.0, -0.8, 0.5));
    for (size_t t = 0; t < T; ++t) {
      for (size_t s = 0; s < S; ++s) {
        init.insert(B(t * 20 + s), 0.0);
        init.insert(B(100 + t * 20 + s), 0.0);
      }
    }
    for (size_t s = 0; s < S; ++s) {
      init.insert(N(s), 0.0);
      init.insert(N(100 + s), 0.0);
    }
    const Values est = GaussNewtonOptimizer(graph, init).optimize();
    const GnssAmbiguityResult res =
        ambGraph.resolve(graph, est, KeyVector{X(1)});
    return std::make_pair(est.at<Point3>(X(1)), res);
  };

  const auto [floatPos1, res1] = solveWithGauge(0.0, 0.0);
  const auto [floatPos2, res2] = solveWithGauge(42.5, -19.0);
  const Vector trueCycles = ambGraph.cycleBasis() * trueNVec;
  EXPECT(assert_equal(floatPos1, floatPos2, 1e-8));
  EXPECT(assert_equal(trueCycles, res1.integerCycles, 1e-9));
  EXPECT(assert_equal(res1.integerCycles, res2.integerCycles, 1e-9));
  EXPECT(assert_equal(res1.targetState, res2.targetState, 1e-8));
  EXPECT((res1.targetState - Vector3(roverPos)).norm() < 0.01);
}

/* ************************************************************************* */
// A Scalar loss weights each satellite like an explicit clock that is local to
// the factor, has no prior and minimizes the same loss. Sigmas are unequal, and
// both the first satellite and another one have an outlier.
TEST(DifferentialGnssFactor, SatelliteWeightsMatchLocalClock) {
  using Mode = gnss::ClockElimination;
  using Robust = noiseModel::mEstimator::Base;
  const auto sats = makeSatelliteGeometry(8);
  const Point3 base(1112000.0, -4840000.0, 3980000.0);
  const Point3 rover = base + Point3(12, -7, 4);
  const gnss::LeverArm arm(Point3(0.2, -0.3, 0.5));
  Values values;
  values.insert(X(0), rover);
  values.insert(X(1), Pose3(Rot3::RzRyRx(0.1, -0.2, 0.3), rover));
  for (size_t i = 0; i < sats.size(); ++i) {
    values.insert(B(i), 2.0 - 0.5 * static_cast<double>(i));
    values.insert(N(i), -3.0 + 1.5 * static_cast<double>(i));
  }

  // One way to add an observation for each pair of factor families.
  const auto code = [&](auto& f, size_t i, double z, double sigma) {
    f.add({base, sats[i], sats[i]}, z, sigma);
  };
  const auto phase = [&](auto& f, size_t i, double z, double sigma) {
    f.add(N(i), {kGpsL1, base, sats[i], sats[i]}, z, sigma);
  };
  const auto rawCode = [&](auto& f, size_t i, double z, double sigma) {
    f.add(B(i), {sats[i], 0.0}, z, sigma);
  };
  const auto rawPhase = [&](auto& f, size_t i, double z, double sigma) {
    f.add(B(i), N(i), {kGpsL1, sats[i]}, z, sigma);
  };

  double reach = 0.0;  // How far the best clock can be from the true one.
  const auto compare = [&](const auto& local, const auto& eliminated,
                           double scale, const auto& add) {
    Values withClock = values;
    withClock.insert(C(0), 0.0);
    auto prediction = local;
    for (size_t i = 0; i < sats.size(); ++i) add(prediction, i, 0.0, 1.0);
    const Vector predicted = prediction.unwhitenedError(withClock);

    // Observe a clock of 45 m and these errors, in sigmas.
    const std::vector<double> errors{25, -0.4, 0.9, 0.2, -14, -1.1, 0.6, -0.3};
    const double clock = 45.0;
    const auto fill = [&](auto factor, bool reverse) {
      for (size_t j = 0; j < sats.size(); ++j) {
        const size_t i = reverse ? sats.size() - 1 - j : j;
        const double sigma = scale * (0.5 + 0.3 * static_cast<double>(i));
        add(factor, i, predicted(i) + clock + errors[i] * sigma, sigma);
      }
      return factor;
    };

    const auto explicitClock = fill(local, false);
    withClock.update(C(0),
                     bisectClock(explicitClock, withClock, C(0),
                                 (clock - reach * scale) / gnss::C_LIGHT,
                                 (clock + reach * scale) / gnss::C_LIGHT));
    GaussianFactorGraph graph;
    graph.push_back(explicitClock.linearize(withClock));
    const auto reduced =
        graph.eliminatePartialSequential(gtsam::Ordering{C(0)}).second;
    const gtsam::Ordering ordering(reduced->keys());
    const Matrix expected = reduced->augmentedHessian(ordering);
    const double cost = explicitClock.error(withClock);

    // The result does not depend on which satellite comes first.
    for (const bool reverse : {false, true}) {
      const auto factor = fill(eliminated, reverse);
      EXPECT_DOUBLES_EQUAL(cost, factor.error(values), 1e-6 * cost);
      GaussianFactorGraph linear;
      linear.push_back(factor.linearize(values));
      EXPECT(assert_equal(expected, linear.augmentedHessian(ordering),
                          1e-6 * expected.norm()));
    }
  };

  // The asymmetric loss is quadratic on one side, so an outlier there moves the
  // clock far away. It also notices a flipped sign.
  const std::vector<std::pair<Robust::shared_ptr, double>> losses{
      {noiseModel::mEstimator::Huber::Create(1.345, Robust::Scalar), 1.0},
      {noiseModel::mEstimator::Cauchy::Create(2.3849, Robust::Scalar), 1.0},
      {noiseModel::mEstimator::AsymmetricCauchy::Create(2.3849, Robust::Scalar),
       30.0}};
  for (const auto& [loss, bound] : losses) {
    reach = bound;
    for (const Mode mode : {Mode::DoubleDifference, Mode::Projection}) {
      compare(ReceiverDifferencePseudorangeFactor(X(0), C(0), loss),
              DoubleDifferencePseudorangeFactor(X(0), mode, loss), 1.0, code);
      compare(ReceiverDifferencePseudorangeFactorArm(X(1), C(0), arm, loss),
              DoubleDifferencePseudorangeFactorArm(X(1), arm, mode, loss), 1.0,
              code);
      compare(ReceiverDifferenceCarrierPhaseFactor(X(0), C(0), loss),
              DoubleDifferenceCarrierPhaseFactor(X(0), mode, loss), 0.01,
              phase);
      compare(ReceiverDifferenceCarrierPhaseFactorArm(X(1), C(0), arm, loss),
              DoubleDifferenceCarrierPhaseFactorArm(X(1), arm, mode, loss),
              0.01, phase);
      compare(DifferentialPseudorangeFactor(X(0), C(0), loss),
              SatelliteDifferencePseudorangeFactor(X(0), mode, loss), 1.0,
              rawCode);
      compare(DifferentialPseudorangeFactorArm(X(1), C(0), arm, loss),
              SatelliteDifferencePseudorangeFactorArm(X(1), arm, mode, loss),
              1.0, rawCode);
      compare(DifferentialCarrierPhaseFactor(X(0), C(0), loss),
              SatelliteDifferenceCarrierPhaseFactor(X(0), mode, loss), 0.01,
              rawPhase);
      compare(DifferentialCarrierPhaseFactorArm(X(1), C(0), arm, loss),
              SatelliteDifferenceCarrierPhaseFactorArm(X(1), arm, mode, loss),
              0.01, rawPhase);
    }
  }
}

/* ************************************************************************* */
// A rejected satellite adds exactly no information, whether it is the reference
// or a target. A correction that only it observes stays undetermined, and the
// other satellites give the information of a factor without it. With unequal
// sigmas, this does not rely on rounding errors that happen to cancel.
TEST(DifferentialGnssFactor, RejectedSatelliteLeavesItsKeyUndetermined) {
  using Mode = gnss::ClockElimination;
  const auto tukey = noiseModel::mEstimator::Tukey::Create(
      4.685, noiseModel::mEstimator::Base::Scalar);
  const std::vector<double> sigmas{0.7, 1.1, 0.3, 0.9};
  const auto sats = makeSatelliteGeometry(sigmas.size());
  const Point3 rover(1112012.0, -4840007.0, 3980004.0);
  Values values;
  values.insert(X(0), rover);
  for (size_t i = 0; i < sats.size(); ++i) values.insert(B(i), 0.0);

  for (const Mode mode : {Mode::DoubleDifference, Mode::Projection}) {
    for (const size_t rejected : {0, 2}) {
      SatelliteDifferencePseudorangeFactor all(X(0), mode, tukey);
      SatelliteDifferencePseudorangeFactor good(X(0), mode, tukey);
      NonlinearFactorGraph priors;
      priors.addPrior(X(0), rover, noiseModel::Unit::Create(3));
      for (size_t i = 0; i < sats.size(); ++i) {
        const double error =
            i == rejected ? 20.0 : 0.1 * static_cast<double>(i);
        const double measured = gnss::geometricRange(sats[i], rover) + error;
        all.add(B(i), {sats[i], 0.0}, measured, sigmas[i]);
        if (i == rejected) continue;
        good.add(B(i), {sats[i], 0.0}, measured, sigmas[i]);
        priors.addPrior(B(i), 0.0, noiseModel::Unit::Create(1));
      }

      GaussianFactorGraph actual, expected;
      actual.push_back(all.linearize(values));
      expected.push_back(good.linearize(values));
      gtsam::Ordering ordering(good.keys());
      const auto [H1, g1] = expected.hessian(ordering);
      ordering.push_back(B(rejected));
      const auto [H2, g2] = actual.hessian(ordering);
      const Eigen::Index n = g1.size();
      EXPECT(assert_equal(H1, Matrix(H2.topLeftCorner(n, n)), 1e-9));
      EXPECT(assert_equal(g1, Vector(g2.head(n)), 1e-9));
      EXPECT(H2.bottomRows(1).isZero(0.0) && g2(n) == 0.0);

      actual.push_back(*priors.linearize(values));
      CHECK_EXCEPTION(actual.optimize(), gtsam::IndeterminateSystemException);
    }
  }
}

/* ************************************************************************* */
// A loose Scalar loss reproduces the Gaussian factor. A tight one keeps its
// rows and dimension, and GNC can remove the loss to get the Gaussian factor
// back.
TEST(DifferentialGnssFactor, SatelliteWeightsGaussianLimit) {
  using Mode = gnss::ClockElimination;
  using Robust = noiseModel::mEstimator::Base;
  const auto sats = makeSatelliteGeometry(6);
  const Point3 base(1112000.0, -4840000.0, 3980000.0);
  Values values;
  values.insert(X(0), Point3(base + Point3(12, -7, 4)));

  for (const Mode mode : {Mode::DoubleDifference, Mode::Projection}) {
    DoubleDifferencePseudorangeFactor gaussian(X(0), mode);
    DoubleDifferencePseudorangeFactor loose(
        X(0), mode, noiseModel::mEstimator::Huber::Create(1e9, Robust::Scalar));
    DoubleDifferencePseudorangeFactor tight(
        X(0), mode,
        noiseModel::mEstimator::Huber::Create(1.345, Robust::Scalar));
    for (size_t i = 0; i < sats.size(); ++i) {
      for (auto* factor : {&gaussian, &loose, &tight}) {
        factor->add({base, sats[i], sats[i]}, static_cast<double>(i * i),
                    0.4 + 0.3 * static_cast<double>(i));
      }
    }
    EXPECT_LONGS_EQUAL(gaussian.dim(), tight.dim());
    EXPECT(assert_equal(gaussian.unwhitenedError(values),
                        tight.unwhitenedError(values)));
    EXPECT(tight.error(values) < 0.9 * gaussian.error(values));

    const auto robust =
        std::dynamic_pointer_cast<const noiseModel::Robust>(tight.noiseModel());
    CHECK(robust);
    const auto stripped = tight.cloneWithNewNoiseModel(robust->noise());
    const Matrix expected = gaussian.linearize(values)->augmentedInformation();
    for (const gtsam::NoiseModelFactor* factor :
         {static_cast<const gtsam::NoiseModelFactor*>(&loose),
          static_cast<const gtsam::NoiseModelFactor*>(stripped.get())}) {
      EXPECT_DOUBLES_EQUAL(gaussian.error(values), factor->error(values), 1e-7);
      EXPECT(assert_equal(
          expected, factor->linearize(values)->augmentedInformation(), 1e-6));
    }
  }
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}

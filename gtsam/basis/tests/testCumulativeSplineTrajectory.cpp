/**
 * @file testCumulativeSplineTrajectory.cpp
 * @brief Unit tests for continuous cardinal spline trajectories.
 * @author Brett Downing
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Testable.h>
#include <gtsam/basis/CardinalSplineBasis.h>
#include <gtsam/basis/CumulativeSplineTrajectory.h>
#include <gtsam/basis/IrwinHall.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/expressionTesting.h>

using namespace gtsam;

namespace {

constexpr double kEpsilon = 1e-4;
constexpr double kTolerance = kEpsilon / 4.0;

std::vector<Double_> scalarPath() {
  return {Double_(0.0), Double_(1.0), Double_(0.0), Double_(1.0)};
}

std::vector<Pose3_> posePath() {
  return {
      Pose3_(Pose3(Rot3::Rodrigues(0.3, 2.2, 0.1), Point3(0, 0, 0))),
      Pose3_(Pose3(Rot3::Rodrigues(0.2, 2.5, 0.1), Point3(0, 0, 0))),
      Pose3_(Pose3(Rot3::Rodrigues(0.0, 2.2, 0.1), Point3(0, 2, 0))),
      Pose3_(Pose3(Rot3::Rodrigues(0.2, 2.1, 0.4), Point3(0, 2, 0))),
  };
}

}  // namespace

/* ************************************************************************* */
namespace trajectory_bounds {

// Verifies rear padding reaches the first and last scalar control points.
TEST(CumulativeSplineTrajectory, BasicBounds) {
  Values values;
  const auto path = scalarPath();
  const KernelBase& kernel = kernels::IrwinHallCDF2;
  CumulativeSplineTrajectory<double> model(1.0, kernel, path);

  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 0.0);
  const Double_ sample = model.sampleTrajectory(Double_(timestampKey));

  values.update(timestampKey, 0.0);
  EXPECT_DOUBLES_EQUAL(path.front().value(values), sample.value(values),
                       kTolerance);
  values.update(timestampKey,
                static_cast<double>(path.size() - 1) + kernel.getLength());
  EXPECT_DOUBLES_EQUAL(path.back().value(values), sample.value(values),
                       kTolerance);
}

// Verifies front padding shifts the valid scalar trajectory interval.
TEST(CumulativeSplineTrajectory, FrontPadding) {
  Values values;
  const auto path = scalarPath();
  const KernelBase& kernel = kernels::IrwinHallCDF2;
  CumulativeSplineTrajectory<double> model(1.0, kernel, path, true);

  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 0.0);
  const Double_ sample = model.sampleTrajectory(Double_(timestampKey));

  values.update(timestampKey, -kernel.getLength());
  EXPECT_DOUBLES_EQUAL(path.front().value(values), sample.value(values),
                       kTolerance);
  values.update(timestampKey, static_cast<double>(path.size() - 1));
  EXPECT_DOUBLES_EQUAL(path.back().value(values), sample.value(values),
                       kTolerance);
}

// Verifies a padded control-point window matches the full expression.
TEST(CumulativeSplineTrajectory, WindowTruncation) {
  Values values;
  const std::vector<Double_> path = {
      Double_(4.0), Double_(-4.0), Double_(3.0), Double_(7.0),
      Double_(3.0), Double_(-8.0), Double_(2.0), Double_(6.0),
      Double_(4.0), Double_(1.0),  Double_(3.0), Double_(-2.0),
      Double_(5.0), Double_(2.0),  Double_(9.0), Double_(-2.0),
  };
  CumulativeSplineTrajectory<double> model(1.0, kernels::IrwinHallCDF2, path);

  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 0.0);
  const Double_ timestamp(timestampKey);
  const Double_ full = model.sampleTrajectory(timestamp);
  const Double_ truncated = model.sampleTrajectory(timestamp, 6.0, 8.0);

  for (int tick = 60; tick < 80; ++tick) {
    const double time = tick / 10.0;
    values.update(timestampKey, time);
    EXPECT_DOUBLES_EQUAL(full.value(values), truncated.value(values),
                         kTolerance);
  }
}

// Verifies the reusable Basis functor matches the expression trajectory.
TEST(CumulativeSplineTrajectory, BasisFrameworkCompatibility) {
  Values values;
  const auto path = scalarPath();
  CumulativeSplineTrajectory<double> model(1.0, kernels::IrwinHallCDF2, path);
  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 0.0);
  const Double_ sample = model.sampleTrajectory(Double_(timestampKey));
  const Vector parameters = (Vector(4) << 0.0, 1.0, 0.0, 1.0).finished();

  for (int tick = 0; tick < 70; ++tick) {
    const double time = tick / 10.0;
    values.update(timestampKey, time);
    const CardinalSplineBasis::EvaluationFunctor evaluate(4, time);
    EXPECT_DOUBLES_EQUAL(sample.value(values), evaluate(parameters),
                         kTolerance);
  }
}

}  // namespace trajectory_bounds
/* ************************************************************************* */

/* ************************************************************************* */
namespace trajectory_pose {

// Verifies Lie-group interpolation returns the expected translated pose.
TEST(CumulativeSplineTrajectory, Pose3Value) {
  Values values;
  const std::vector<Pose3_> path = {
      Pose3_(Pose3(Rot3(), Point3(0, 0, 0))),
      Pose3_(Pose3(Rot3(), Point3(0, 0, 0))),
      Pose3_(Pose3(Rot3(), Point3(0, 2, 0))),
      Pose3_(Pose3(Rot3(), Point3(0, 2, 0))),
  };
  CumulativeSplineTrajectory<Pose3> model(1.0, kernels::IrwinHallCDF2, path);

  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 3.5);
  const Pose3 actual =
      model.sampleTrajectory(Double_(timestampKey)).value(values);
  CHECK(assert_equal(Pose3(Rot3(), Point3(0, 1, 0)), actual, kTolerance));
}

// Verifies numeric sampling uses the production expression implementation.
TEST(CumulativeSplineTrajectory, ConstantValueSampling) {
  CumulativeSplineTrajectory<Pose3> model;
  model.addControlPoint(Pose3(Rot3(), Point3(0, 0, 0)));
  model.addControlPoint(Pose3(Rot3(), Point3(0, 0, 0)));
  model.addControlPoint(Pose3(Rot3(), Point3(0, 2, 0)));
  model.addControlPoint(Pose3(Rot3(), Point3(0, 2, 0)));

  const Pose3 actual = model.sampleTrajectory(3.5);
  CHECK(assert_equal(Pose3(Rot3(), Point3(0, 1, 0)), actual, kTolerance));

  const Vector6 tangentRate = model.sampleTrajectoryDerivative(3.5);
  EXPECT_LONGS_EQUAL(6, tangentRate.size());
  EXPECT(tangentRate.allFinite());
}

// Verifies a robot that drives 1 m, turns left 90 degrees in place, and drives
// 1 m ends at (1, 1), with or without a sample window. Adding the increments
// before applying a single exponential would end at (1.273, 1.273) instead.
TEST(CumulativeSplineTrajectory, Pose2TurnInPlace) {
  CumulativeSplineTrajectory<Pose2> model;
  model.addControlPoint(Pose2(0, 0, 0));
  model.addControlPoint(Pose2(1, 0, 0));
  model.addControlPoint(Pose2(1, 0, M_PI_2));
  model.addControlPoint(Pose2(1, 1, M_PI_2));

  // The last increment starts at time 3 and the cubic kernel has length 3, so
  // every increment is complete at time 6.
  const Pose2 expected(1, 1, M_PI_2);
  EXPECT(assert_equal(expected, model.sampleTrajectory(6.0), kTolerance));
  EXPECT(assert_equal(expected, model.sampleTrajectory(6.0, 5.0, 6.0),
                      kTolerance));
}

// Verifies each weighted increment is applied as its own exponential, in order.
TEST(CumulativeSplineTrajectory, Pose3Product) {
  const KernelBase& kernel = kernels::IrwinHallCDF2;
  const Values values;
  const auto path = posePath();
  CumulativeSplineTrajectory<Pose3> model(1.0, kernel, path);

  for (int tick = 0; tick < 70; ++tick) {
    const double time = tick / 10.0;
    Pose3 expected = path.front().value(values);
    for (size_t index = 1; index < path.size(); ++index) {
      const Vector6 increment = Pose3::Logmap(
          path[index - 1].value(values).between(path[index].value(values)));
      const double weight =
          kernel.evaluateDerivative(0, time - static_cast<double>(index), {});
      expected = expected * Pose3::Expmap(weight * increment);
    }
    EXPECT(assert_equal(expected, model.sampleTrajectory(time), kTolerance));
  }
}

// Verifies a rotating trajectory reaches the first and last control points.
TEST(CumulativeSplineTrajectory, Pose3Bounds) {
  const KernelBase& kernel = kernels::IrwinHallCDF2;
  const Values values;
  const auto path = posePath();
  CumulativeSplineTrajectory<Pose3> model(1.0, kernel, path);

  const double endTime =
      static_cast<double>(path.size() - 1) + kernel.getLength();
  EXPECT(assert_equal(path.front().value(values), model.sampleTrajectory(0.0),
                      kTolerance));
  EXPECT(assert_equal(path.back().value(values),
                      model.sampleTrajectory(endTime), kTolerance));
}

// Verifies a window that starts after completed rotations matches the full
// expression. Increments left out of the window must not change the sample.
TEST(CumulativeSplineTrajectory, Pose3WindowTruncation) {
  CumulativeSplineTrajectory<Pose3> model(1.0, kernels::IrwinHallCDF2,
                                          posePath());

  for (int tick = 50; tick < 60; ++tick) {
    const double time = tick / 10.0;
    EXPECT(assert_equal(model.sampleTrajectory(time),
                        model.sampleTrajectory(time, 5.0, 6.0), kTolerance));
  }
}

// Verifies the sample Jacobians for keyed control points and a keyed time.
TEST(CumulativeSplineTrajectory, Pose3Jacobians) {
  Values values;
  CumulativeSplineTrajectory<Pose3> model;
  const auto path = posePath();
  for (size_t index = 0; index < path.size(); ++index) {
    const Key poseKey = Symbol('x', index);
    model.addControlPoint(Pose3_(poseKey));
    values.insert(poseKey, path[index].value(Values()));
  }
  const Key timestampKey = Symbol('t', 0);
  values.insert(timestampKey, 3.5);

  const Pose3_ sample = model.sampleTrajectory(Double_(timestampKey));
  EXPECT_CORRECT_EXPRESSION_JACOBIANS(sample, values, 1e-5, 1e-7);
}

bool derivativesMatch(double density) {
  Values values;
  CumulativeSplineTrajectory<Pose3> model(density, kernels::IrwinHallCDF2,
                                          posePath());
  const Key referenceKey = Symbol('t', 0);
  const Key offsetKey = Symbol('t', 1);
  values.insert(referenceKey, 0.0);
  values.insert(offsetKey, 0.0);
  const Double_ referenceTime(referenceKey);
  const Double_ offsetTime(offsetKey);

  const size_t maximumDerivative =
      kernels::IrwinHallCDF2.getValidDerivatives() - 1;
  for (size_t order = 0; order < maximumDerivative; ++order) {
    const auto reference =
        model.sampleTrajectoryDerivative(referenceTime, 0.0, -1.0, order);
    const auto offset =
        model.sampleTrajectoryDerivative(offsetTime, 0.0, -1.0, order);
    const auto next =
        model.sampleTrajectoryDerivative(referenceTime, 0.0, -1.0, order + 1);
    for (int tick = 0; tick < 70 / density; ++tick) {
      const double time = tick / 10.0;
      values.update(referenceKey, time);
      values.update(offsetKey, time + kEpsilon);
      if (!assert_equal(
              offset.value(values),
              expmap(reference, Double_(kEpsilon) * next).value(values),
              kTolerance)) {
        return false;
      }
    }
  }
  return true;
}

// Verifies analytic trajectory derivatives match finite time increments.
TEST(CumulativeSplineTrajectory, Pose3Derivatives) {
  EXPECT(derivativesMatch(1.0));
}

// Verifies derivative scaling remains correct at a higher point density.
TEST(CumulativeSplineTrajectory, Pose3DerivativeDensity) {
  EXPECT(derivativesMatch(10.0));
}

}  // namespace trajectory_pose
/* ************************************************************************* */

/* ************************************************************************* */
namespace trajectory_mesh {

// Verifies trajectory expressions can serve as another model's control points.
TEST(CumulativeSplineTrajectory, MeshModel) {
  Values values;
  const std::vector<std::vector<Double_>> mesh = {
      {Double_(4.0), Double_(-4.0), Double_(3.0), Double_(7.0)},
      {Double_(3.0), Double_(-8.0), Double_(2.0), Double_(6.0)},
      {Double_(4.0), Double_(1.0), Double_(3.0), Double_(-2.0)},
      {Double_(5.0), Double_(2.0), Double_(9.0), Double_(-2.0)},
  };
  const Key xKey = Symbol('x', 0);
  const Key yKey = Symbol('y', 0);
  values.insert(xKey, 0.0);
  values.insert(yKey, 0.0);

  std::vector<Double_> columnPath;
  for (const auto& rowPath : mesh) {
    CumulativeSplineTrajectory<double> row(1.0, kernels::IrwinHallCDF2,
                                           rowPath);
    columnPath.push_back(row.sampleTrajectory(Double_(xKey)));
  }
  CumulativeSplineTrajectory<double> column(1.0, kernels::IrwinHallCDF2,
                                            columnPath);
  const Double_ sample = column.sampleTrajectory(Double_(yKey));

  for (int i = 0; i < 14; ++i) {
    const double x = 0.5 * i;
    for (int j = 0; j < 14; ++j) {
      const double y = 0.5 * j;
      values.update(xKey, x);
      values.update(yKey, y);
      EXPECT(sample.value(values) < 10.0);
      EXPECT(sample.value(values) > -10.0);
    }
  }
}

}  // namespace trajectory_mesh
/* ************************************************************************* */

int main() {
  TestResult result;
  return TestRegistry::runAllTests(result);
}

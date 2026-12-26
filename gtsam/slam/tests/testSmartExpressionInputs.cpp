/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/slam/SmartProjectionPoseFactor.h>
#include <gtsam/slam/expressions.h>
using namespace gtsam;

// Three poses share one estimated rotation. Compare each mode to its own
// unwrapped linearization, including cross-terms of the shared input.
TEST(SmartExpressionInputs, SharedRotation) {
  auto K = std::make_shared<Cal3_S2>(500, 500, 0, 320, 240);
  const Rot3 mount = Rot3::Ypr(.06, .04, -.02);
  const Point3 arm(.2, -.1, .3);
  const Pose3_ ext(Pose3::Create, Rot3_(Key{9}), Point3_(arm));
  Values x, local;
  x.insert(9, mount);
  FactorInputs inputs;
  Matrix D = Matrix::Zero(18, 21);
  for (Key i = 0; i < 3; ++i) {
    const Pose3 pose(Rot3::Ypr(.04 * i, .03 * i, -.05 * i),
                     Point3(i, .1 * i * i, 0));
    x.insert(i, pose);
    local.insert(i, pose.compose(Pose3(mount, arm)));
    const auto camera = compose(Pose3_(i), ext);
    inputs.emplace(i, camera);
    std::vector<Matrix> A(2);
    camera.value(x, A);
    D.block<6, 6>(6 * i, i == 0 ? 0 : 6 * i + 3) = A[0];
    D.block<6, 3>(6 * i, 6) = A[1];
  }
  for (auto mode : {IMPLICIT_SCHUR, HESSIAN, JACOBIAN_Q, JACOBIAN_SVD}) {
    SmartProjectionPoseFactor<Cal3_S2> smart(
        noiseModel::Isotropic::Sigma(2, .7), K, SmartProjectionParams(mode));
    for (Key i = 0; i < 3; ++i) {
      const PinholeCamera<Cal3_S2> camera(local.at<Pose3>(i), *K);
      smart.add(camera.project(Point3(.5, .3, 6)) + Point2(0, i == 1 ? .4 : 0.),
                i);
    }
    auto raw = smart.linearize(local);
    const ExpressionInputFactor wrapped(smart, inputs);
    auto mapped = wrapped.linearize(x);
    CHECK(raw && mapped);
    const KeyVector order{0, 9, 1, 2};
    CHECK(mapped->keys() == order);
    const Matrix H = D.transpose() * raw->information() * D;
    EXPECT(assert_equal(H, mapped->information(), 1e-6));
    const Vector g =
        D.transpose() * raw->gradientAtZero().vector(KeyVector{0, 1, 2});
    EXPECT(assert_equal(g, mapped->gradientAtZero().vector(order), 1e-6));
    if (mode != IMPLICIT_SCHUR) continue;
    const auto* op = dynamic_cast<const FlatGaussianFactor*>(mapped.get());
    CHECK(op);
    const Vector v = Vector::LinSpaced(21, -.02, .01);
    Vector y = Vector::Ones(21);
    op->multiplyHessianAdd(.5, {0, 6, 9, 15}, v.data(), y.data());
    EXPECT(assert_equal(Vector(Vector::Ones(21) + .5 * H * v), y, 1e-6));
    EXPECT(assert_equal(Vector(H.diagonal()),
                        mapped->hessianDiagonal().vector(order), 1e-6));
  }
}
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}

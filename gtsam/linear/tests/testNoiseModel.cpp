/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file testNoiseModel.cpp
 * @date Jan 13, 2010
 * @author Richard Roberts
 * @author Frank Dellaert
 * @author Fan Jiang
 */

#include <CppUnitLite/TestHarness.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/TestableAssertions.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/linear/NoiseModel.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <stdexcept>

using namespace std;
using namespace gtsam;
using namespace noiseModel;

static const double kSigma = 2, kInverseSigma = 1.0 / kSigma,
                    kVariance = kSigma * kSigma, prc = 1.0 / kVariance;
static const Matrix R = I_3x3 * kInverseSigma;
static const Matrix kCovariance = I_3x3 * kVariance;
static const Vector3 kSigmas(kSigma, kSigma, kSigma);

/* ************************************************************************* */
namespace augmented_whitening {

Matrix34 systemMatrix() {
  return Matrix34{{1, 2, 3, -6}, {4, 5, 6, 16}, {7, 8, 9, 0}};
}

// Compare all partitions of a three-column Jacobian, including a strided view.
template <class Model>
bool checkSystem(const Model& model, const Matrix& expected) {
  const Matrix34 input = systemMatrix();
  Matrix storage = Matrix::Constant(5, 7, 42.0);
  Matrix padded = storage;
  padded.block(1, 2, 3, 4) = expected;
  auto Ab = storage.block(1, 2, 3, 4);
  Ab = input;
  const noiseModel::Base* base = &model;
  base->WhitenSystem(Ab);
  if (!assert_equal(padded, storage, 1e-12)) return false;

  Matrix contiguous = input;
  model.WhitenSystem(contiguous.block(0, 0, 3, 4));
  if (!assert_equal(expected, contiguous, 1e-12)) return false;

  Matrix A = input.leftCols(3);
  Vector b = input.col(3);
  base->WhitenSystem(A, b);
  Ab << A, b;
  if (!assert_equal(expected, Ab, 1e-12)) return false;

  vector<Matrix> blocks{input.leftCols(1), input.middleCols(1, 2)};
  b = input.col(3);
  model.WhitenSystem(blocks, b);
  Ab << blocks[0], blocks[1], b;
  if (!assert_equal(expected, Ab, 1e-12)) return false;

  Matrix first = input.col(0), rest = input.middleCols(1, 2);
  b = input.col(3);
  model.WhitenSystem(first, rest, b);
  Ab << first, rest, b;
  if (!assert_equal(expected, Ab, 1e-12)) return false;

  first = input.col(0);
  Matrix second = input.col(1), third = input.col(2);
  b = input.col(3);
  model.WhitenSystem(first, second, third, b);
  Ab << first, second, third, b;
  return assert_equal(expected, Ab, 1e-12);
}

// Gaussian transforms act on every column and leave hard constraints intact.
TEST(NoiseModel, AugmentedGaussian) {
  const Matrix34 input = systemMatrix();
  const Matrix3 root{{2, -1, 0.5}, {0, 3, 1}, {0, 0, 4}};
  EXPECT(checkSystem(*Unit::Create(3), input));
  EXPECT(checkSystem(*Isotropic::Sigma(3, 2), input / 2));
  EXPECT(checkSystem(*Diagonal::Sigmas(Vector3{2, 4, 0.5}),
                     Vector3{0.5, 0.25, 2}.asDiagonal() * input));
  EXPECT(checkSystem(*Gaussian::SqrtInformation(root), root * input));
  EXPECT(checkSystem(*Constrained::MixedSigmas(Vector3{0, 4, 0.5}),
                     Vector3{1, 0.25, 2}.asDiagonal() * input));
  EXPECT(checkSystem(*Constrained::All(3), input));
}

// The whitened RHS is (-3, 4, 0). Its norm is five and only +4 is downweighted
// by the asymmetric scalar loss.
TEST(NoiseModel, AugmentedRobust) {
  const auto noise = Diagonal::Sigmas(Vector3{2, 4, 0.5});
  const Matrix34 white{{0.5, 1, 1.5, -3}, {1, 1.25, 1.5, 4}, {14, 16, 18, 0}};
  const auto huber = mEstimator::Huber::Create(1.25);
  EXPECT(checkSystem(*Robust::Create(huber, noise), 0.5 * white));
  const auto asymmetric =
      mEstimator::AsymmetricCauchy::Create(2, mEstimator::Base::Scalar);
  const Vector3 weights{1, 1 / sqrt(5.0), 1};
  EXPECT(checkSystem(*Robust::Create(asymmetric, noise),
                     weights.asDiagonal() * white));
  const auto mixed = Constrained::MixedSigmas(Vector3{2, 4, 0});
  CHECK_EXCEPTION(Robust::Create(huber, mixed), std::invalid_argument);
}

// A downstream model can keep its existing overloads and inherit the fallback.
class CustomNoise : public noiseModel::Base {
 public:
  CustomNoise() : Base(3) {}
  using Base::WhitenSystem;
  void print(const string&) const override {}
  bool equals(const Base& other, double) const override { return this == &other; }
  Vector whiten(const Vector& v) const override { return 2 * v; }
  Vector unwhiten(const Vector& v) const override { return v / 2; }
  Matrix Whiten(const Matrix& A) const override { return 2 * A; }
  void WhitenSystem(vector<Matrix>& blocks, Vector& b) const override {
    for (auto& A : blocks) A *= 2;
    b *= 2;
  }
  void WhitenSystem(Matrix& A, Vector& b) const override {
    A *= 2;
    b *= 2;
  }
  void WhitenSystem(Matrix& A, Matrix& B, Vector& b) const override {
    WhitenSystem(A, b);
    B *= 2;
  }
  void WhitenSystem(Matrix& A, Matrix& B, Matrix& C, Vector& b) const override {
    WhitenSystem(A, B, b);
    C *= 2;
  }
};

// The default implementation writes both outputs back into the original view.
TEST(NoiseModel, AugmentedFallback) {
  const auto custom = std::make_shared<CustomNoise>();
  EXPECT(checkSystem(*custom, 2 * systemMatrix()));
  const auto loss = mEstimator::Huber::Create(8, mEstimator::Base::Scalar);
  const Vector3 weights{sqrt(8.0 / 12), 0.5, 1};
  EXPECT(checkSystem(*Robust::Create(loss, custom),
                     weights.asDiagonal() * (2 * systemMatrix())));
}

}  // namespace augmented_whitening
/* ************************************************************************* */
// Both factories can produce a Constrained model with only soft rows.
TEST(NoiseModel, RobustAcceptsSoftConstrainedRows) {
  const auto huber = mEstimator::Huber::Create(1.0);
  const SharedDiagonal smart = Diagonal::Sigmas(Vector2{1e-9, 2.});
  const SharedDiagonal soft = Constrained::MixedSigmas(Vector2{1., 2.});
  for (const auto& noise : {smart, soft}) {
    CHECK(noise->isConstrained());
    const Vector2 residual = noise->sigmas().cwiseProduct(Vector2{3., 4.});
    const Vector2 expected = Vector2{3., 4.} / std::sqrt(5.);
    const Robust direct(huber, noise);
    EXPECT(assert_equal(expected, direct.whiten(residual), 1e-12));
    const auto robust = Robust::Create(huber, noise);
    EXPECT(assert_equal(expected, robust->whiten(residual), 1e-12));
  }
}

// Robust weighting must never discard the hard-row mask.
TEST(NoiseModel, RobustRejectsConstraints) {
  const auto huber = mEstimator::Huber::Create(1.0);
  const auto firstHard = Constrained::MixedSigmas(Vector2{0., 2.});
  const auto lastHard = Constrained::MixedSigmas(Vector2{2., 0.});
  const auto hard = Constrained::All(2);
  for (const auto& noise : {firstHard, lastHard, hard}) {
    CHECK_EXCEPTION(Robust(huber, noise), std::invalid_argument);
    CHECK_EXCEPTION(Robust::Create(huber, noise), std::invalid_argument);
  }
  CHECK_EXCEPTION(Robust::Create(huber, nullptr), std::invalid_argument);
  struct UnknownConstraint : augmented_whitening::CustomNoise {
    bool isConstrained() const override { return true; }
  };
  CHECK_EXCEPTION(Robust::Create(huber, std::make_shared<UnknownConstraint>()),
                  std::invalid_argument);
  const auto soft = Diagonal::Sigmas(Vector2{2., 3.});
  EXPECT(Robust::Create(huber, soft)->noise() == soft);
}

// Verifies sigmas for a correlated Gaussian square-root information matrix.
TEST(NoiseModel, GaussianSigmasFromUpperTriangularInformation) {
  const Matrix22 sqrtInformation{{2.0, 1.0}, {0.0, 4.0}};
  const Vector2 expected{std::sqrt(17.0) / 8.0, 0.25};
  const auto model = Gaussian::SqrtInformation(sqrtInformation, false);

  EXPECT(assert_equal(expected, model->sigmas(), 1e-12));
}

/* ************************************************************************* */
TEST(NoiseModel, constructors)
{
  Vector whitened = Vector3(5.0,10.0,15.0);
  Vector unwhitened = Vector3(10.0,20.0,30.0);

  // Construct noise models
  vector<Gaussian::shared_ptr> m;
  m.push_back(Gaussian::SqrtInformation(R,false));
  m.push_back(Gaussian::Covariance(kCovariance,false));
  m.push_back(Gaussian::Information(kCovariance.inverse(),false));
  m.push_back(Diagonal::Sigmas(kSigmas,false));
  m.push_back(Diagonal::Variances((Vector3(kVariance, kVariance, kVariance)),false));
  m.push_back(Diagonal::Precisions(Vector3(prc, prc, prc),false));
  m.push_back(Isotropic::Sigma(3, kSigma,false));
  m.push_back(Isotropic::Variance(3, kVariance,false));
  m.push_back(Isotropic::Precision(3, prc,false));

  // test kSigmas
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(kSigmas,mi->sigmas()));

  // test whiten
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(whitened,mi->whiten(unwhitened)));

  // test unwhiten
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(unwhitened,mi->unwhiten(whitened)));

  // test squared Mahalanobis distance
  double distance = 5*5+10*10+15*15;
  for(Gaussian::shared_ptr mi: m)
    DOUBLES_EQUAL(distance,mi->squaredMahalanobisDistance(unwhitened),1e-9);

  // test R matrix
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(R,mi->R()));

  // test covariance
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(kCovariance,mi->covariance()));

  // test covariance
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(kCovariance.inverse(),mi->information()));

  // test Whiten operator
  Matrix H{//
           {0.0, 0.0, 1.0, 1.0},
           {0.0, 1.0, 0.0, 1.0},
           {1.0, 0.0, 0.0, 1.0}};
  Matrix expected = kInverseSigma * H;
  for(Gaussian::shared_ptr mi: m)
    EXPECT(assert_equal(expected,mi->Whiten(H)));

  // can only test inplace version once :-)
  m[0]->WhitenInPlace(H);
  EXPECT(assert_equal(expected,H));
}

/* ************************************************************************* */
TEST(NoiseModel, Unit)
{
  Vector v = Vector3(5.0,10.0,15.0);
  Gaussian::shared_ptr u(Unit::Create(3));
  EXPECT(assert_equal(v,u->whiten(v)));
}

/* ************************************************************************* */
TEST(NoiseModel, UnitCreateMeasured)
{
  Matrix22 fixed = Matrix22::Identity();
  auto fixedModel = Unit::Create(fixed);
  EXPECT_LONGS_EQUAL(4, fixedModel->dim());
  EXPECT(fixedModel == Unit::Create(fixed));

  Matrix dynamic(2, 3);
  dynamic.setZero();
  EXPECT_LONGS_EQUAL(6, Unit::Create(dynamic)->dim());

  EXPECT_LONGS_EQUAL(2, Unit::Create(Point2(1.0, 2.0))->dim());
  EXPECT_LONGS_EQUAL(1, Unit::Create(1.0)->dim());
}

/* ************************************************************************* */
TEST(NoiseModel, MatchesDimension)
{
  Matrix22 fixed = Matrix22::Identity();
  EXPECT(matchesDimension(*Unit::Create(4), fixed));
  EXPECT(!matchesDimension(*Unit::Create(3), fixed));

  Matrix dynamic(2, 3);
  dynamic.setZero();
  EXPECT(matchesDimension(*Unit::Create(6), dynamic));

  EXPECT(matchesDimension(*Unit::Create(2), Point2(1.0, 2.0)));
  EXPECT(matchesDimension(*Unit::Create(1), 1.0));
}

/* ************************************************************************* */
TEST(NoiseModel, equals)
{
  Gaussian::shared_ptr g1 = Gaussian::SqrtInformation(R),
                       g2 = Gaussian::SqrtInformation(I_3x3);
  Diagonal::shared_ptr d1 = Diagonal::Sigmas(Vector3(kSigma, kSigma, kSigma)),
                       d2 = Diagonal::Sigmas(Vector3(0.1, 0.2, 0.3));
  Isotropic::shared_ptr i1 = Isotropic::Sigma(3, kSigma),
                        i2 = Isotropic::Sigma(3, 0.7);

  EXPECT(assert_equal(*g1,*g1));
  EXPECT(assert_inequal(*g1, *g2));

  EXPECT(assert_equal(*d1,*d1));
  EXPECT(assert_inequal(*d1,*d2));

  EXPECT(assert_equal(*i1,*i1));
  EXPECT(assert_inequal(*i1,*i2));
}

// TODO enable test once a mechanism for smart constraints exists
///* ************************************************************************* */
//TEST(NoiseModel, ConstrainedSmart )
//{
//  Gaussian::shared_ptr unconstrained = Constrained::MixedSigmas((Vector3(sigma, 0.0, sigma), true);
//  Diagonal::shared_ptr n1 = std::dynamic_pointer_cast<Diagonal>(unconstrained);
//  Constrained::shared_ptr n2 = std::dynamic_pointer_cast<Constrained>(unconstrained);
//  EXPECT(n1);
//  EXPECT(!n2);
//
//  Gaussian::shared_ptr constrained = Constrained::MixedSigmas(zero(3), true);
//  Diagonal::shared_ptr c1 = std::dynamic_pointer_cast<Diagonal>(constrained);
//  Constrained::shared_ptr c2 = std::dynamic_pointer_cast<Constrained>(constrained);
//  EXPECT(c1);
//  EXPECT(c2);
//}

/* ************************************************************************* */
TEST(NoiseModel, ConstrainedConstructors )
{
  Constrained::shared_ptr actual;
  size_t d = 3;
  double m = 100.0;
  const double kInfinity = std::numeric_limits<double>::infinity();
  Vector3 sigmas(kSigma, 0.0, 0.0);
  Vector3 mu(200.0, 300.0, 400.0);
  actual = Constrained::All(d);
  // TODO: why should this be a thousand ??? Dummy variable?
  EXPECT(assert_equal(Vector::Constant(d, 1000.0), actual->mu()));
  EXPECT(assert_equal(Vector::Constant(d, 0), actual->sigmas()));
  EXPECT(assert_equal(Vector::Constant(d, 0), actual->invsigmas())); // Actually zero as dummy value
  EXPECT(assert_equal(Vector::Constant(d, kInfinity), actual->precisions())); // Infinite precision for hard constraints

  actual = Constrained::All(d, m);
  EXPECT(assert_equal(Vector::Constant(d, m), actual->mu()));

  actual = Constrained::All(d, mu);
  EXPECT(assert_equal(mu, actual->mu()));

  actual = Constrained::MixedSigmas(mu, sigmas);
  EXPECT(assert_equal(mu, actual->mu()));

  actual = Constrained::MixedSigmas(m, sigmas);
  EXPECT(assert_equal(Vector::Constant(d, m), actual->mu()));
}

/* ************************************************************************* */
TEST(NoiseModel, ConstrainedMixed )
{
  Vector feasible = Vector3(1.0, 0.0, 1.0),
      infeasible = Vector3(1.0, 1.0, 1.0);
  Diagonal::shared_ptr d = Constrained::MixedSigmas(Vector3(kSigma, 0.0, kSigma));
  // NOTE: we catch constrained variables elsewhere, so whitening does nothing
  EXPECT(assert_equal(Vector3(0.5, 1.0, 0.5),d->whiten(infeasible)));
  EXPECT(assert_equal(Vector3(0.5, 0.0, 0.5),d->whiten(feasible)));

  DOUBLES_EQUAL(0.5 * (1000.0 + 0.25 + 0.25),d->loss(d->squaredMahalanobisDistance(infeasible)),1e-9);
  DOUBLES_EQUAL(0.5, d->squaredMahalanobisDistance(feasible),1e-9);
  DOUBLES_EQUAL(0.5 * 0.5, d->loss(0.5),1e-9);
}

/* ************************************************************************* */
TEST(NoiseModel, ConstrainedAll )
{
  Vector feasible = Vector3(0.0, 0.0, 0.0),
       infeasible = Vector3(1.0, 1.0, 1.0);

  Constrained::shared_ptr i = Constrained::All(3);
  // NOTE: we catch constrained variables elsewhere, so whitening does nothing
  EXPECT(assert_equal(Vector3(1.0, 1.0, 1.0),i->whiten(infeasible)));
  EXPECT(assert_equal(Vector3(0.0, 0.0, 0.0),i->whiten(feasible)));

  DOUBLES_EQUAL(0.5 * 1000.0 * 3.0,i->loss(i->squaredMahalanobisDistance(infeasible)),1e-9);
  DOUBLES_EQUAL(0.0, i->squaredMahalanobisDistance(feasible), 1e-9);
  DOUBLES_EQUAL(0.0, i->loss(0.0),1e-9);
}

/* ************************************************************************* */
TEST(NoiseModel, ConstrainedInformationFromA) {
  // Use one constrained row and one finite-precision row.
  Vector2 sigmas(0.0, 2.0);
  Constrained::shared_ptr model = Constrained::MixedSigmas(sigmas);

  Matrix A{{1.0, 0.0}, {0.0, 2.0}};

  Matrix info = model->informationFromA(A);

  EXPECT(std::isinf(info(0, 0)));
  DOUBLES_EQUAL(0.0, info(0, 1), 1e-12);
  DOUBLES_EQUAL(0.0, info(1, 0), 1e-12);
  DOUBLES_EQUAL(1.0, info(1, 1), 1e-12);

  // Constrained row with support in multiple columns should mark cross-terms.
  Matrix A_dense{{1.0, 1.0}, {0.0, 2.0}};

  Matrix info_dense = model->informationFromA(A_dense);

  EXPECT(std::isinf(info_dense(0, 0)));
  EXPECT(std::isinf(info_dense(0, 1)));
  EXPECT(std::isinf(info_dense(1, 0)));
  EXPECT(std::isinf(info_dense(1, 1)));
}

/* ************************************************************************* */
namespace exampleQR {
  // create a matrix to eliminate
Matrix Ab{{-1., 0., 1., 0., 0., 0., -0.2},
          {0., -1., 0., 1., 0., 0., 0.3},
          {1., 0., 0., 0., -1., 0., 0.2},
          {0., 1., 0., 0., 0., -1., -0.1}};
Vector sigmas{{0.2, 0.2, 0.1, 0.1}};

// the matrix AB yields the following factorized version:
Matrix Rd{{11.1803, 0.0, -2.23607, 0.0, -8.94427, 0.0, 2.23607},
          {0.0, 11.1803, 0.0, -2.23607, 0.0, -8.94427, -1.56525},
          {0.0, 0.0, 4.47214, 0.0, -4.47214, 0.0, 0.0},
          {0.0, 0.0, 0.0, 4.47214, 0.0, -4.47214, 0.894427}};

SharedDiagonal diagonal = noiseModel::Diagonal::Sigmas(sigmas);
}

/* ************************************************************************* */
TEST( NoiseModel, QR )
{
  Matrix Ab1 = exampleQR::Ab;
  Matrix Ab2 = exampleQR::Ab; // otherwise overwritten !

  // Call Gaussian version
  SharedDiagonal actual1 = exampleQR::diagonal->QR(Ab1);
  EXPECT(actual1->isUnit());
  EXPECT(linear_dependent(exampleQR::Rd,Ab1,1e-4)); // Ab was modified in place !!!

  // Expected result for constrained version
  Vector expectedSigmas{{0.0894427, 0.0894427, 0.223607, 0.223607}};
  SharedDiagonal expectedModel = noiseModel::Diagonal::Sigmas(expectedSigmas);
  Matrix expectedRd2{{1., 0., -0.2, 0., -0.8, 0., 0.2},
                     {0., 1., 0., -0.2, 0., -0.8, -0.14},
                     {0., 0., 1., 0., -1., 0., 0.0},
                     {0., 0., 0., 1., 0., -1., 0.2}};

  // Call Constrained version
  SharedDiagonal constrained = noiseModel::Constrained::MixedSigmas(exampleQR::sigmas);
  SharedDiagonal actual2 = constrained->QR(Ab2);
  EXPECT(assert_equal(*expectedModel, *actual2, 1e-6));
  EXPECT(linear_dependent(expectedRd2, Ab2, 1e-6));  // Ab was modified in place !!!
}

/* ************************************************************************* */
TEST(NoiseModel, OverdeterminedQR) {
  Matrix Ab1(9, 4);
  Ab1 << 0, 1, 0, 0,  //
      0, 0, 1, 0,    //
      Matrix74::Ones();
  Matrix Ab2 = Ab1; // otherwise overwritten !

  // Call Gaussian version
  Vector9 sigmas = Vector9::Ones() ;
  SharedDiagonal diagonal = noiseModel::Diagonal::Sigmas(sigmas);
  SharedDiagonal actual1 = diagonal->QR(Ab1);
  EXPECT(actual1->isUnit());
  Matrix expectedRd(9,4);
  expectedRd << -2.64575131, -2.64575131, -2.64575131, -2.64575131,  //
      0.0, -1, 0, 0,                                                 //
      0.0, 0.0, -1, 0,                                               //
      Matrix64::Zero();
  EXPECT(assert_equal(expectedRd, Ab1, 1e-4));  // Ab was modified in place !!!

  // Expected result for constrained version
  Vector3 expectedSigmas(0.377964473, 1, 1);
  SharedDiagonal expectedModel = noiseModel::Diagonal::Sigmas(expectedSigmas);

  // Call Constrained version
  SharedDiagonal constrained = noiseModel::Constrained::MixedSigmas(sigmas);
  SharedDiagonal actual2 = constrained->QR(Ab2);
  EXPECT(assert_equal(*expectedModel, *actual2, 1e-6));
  expectedRd.row(0) *= 0.377964473; // not divided by sigma!
  EXPECT(assert_equal(-expectedRd, Ab2, 1e-6));  // Ab was modified in place !!!
}

/* ************************************************************************* */
TEST( NoiseModel, MixedQR )
{
  // Call Constrained version, with first and third row treated as constraints
  // Naming the 6 variables u,v,w,x,y,z, we have
  // u = -z
  // w = -x
  // And let's have simple priors on variables
  Matrix Ab(5,6+1);
  Ab <<
      1,0,0,0,0,1,  0, // u+z = 0
      0,0,0,0,1,0,  0, // y^2
      0,0,1,1,0,0,  0, // w+x = 0
      0,1,0,0,0,0,  0, // v^2
      0,0,0,0,0,1,  0; // z^2
  Vector mixed_sigmas{{0, 1, 0, 1, 1}};
  SharedDiagonal constrained = noiseModel::Constrained::MixedSigmas(mixed_sigmas);

  // Expected result
  Vector expectedSigmas{{0, 1, 0, 1, 1}};
  SharedDiagonal expectedModel = noiseModel::Diagonal::Sigmas(expectedSigmas);
  Matrix expectedRd(5, 6+1);
  expectedRd << 1, 0, 0, 0, 0, 1, 0,  //
                0, 1, 0, 0, 0, 0, 0,  //
                0, 0, 1, 1, 0, 0, 0,  //
                0, 0, 0, 0, 1, 0, 0,  //
                0, 0, 0, 0, 0, 1, 0;  //

  SharedDiagonal actual = constrained->QR(Ab);
  EXPECT(assert_equal(*expectedModel,*actual,1e-6));
  EXPECT(linear_dependent(expectedRd,Ab,1e-6)); // Ab was modified in place !!!
}

/* ************************************************************************* */
TEST( NoiseModel, MixedQR2 )
{
  // Let's have three variables x,y,z, but x=z and y=z
  // Hence, all non-constraints are really measurements on z
  Matrix Ab(11,3+1);
  Ab <<
      1,0,0,  0, //
      0,1,0,  0, //
      0,0,1,  0, //
     -1,0,1,  0, // x=z
      1,0,0,  0, //
      0,1,0,  0, //
      0,0,1,  0, //
     0,-1,1,  0, // y=z
      1,0,0,  0, //
      0,1,0,  0, //
      0,0,1,  0; //

  Vector sigmas(11);
  sigmas.setOnes();
  sigmas[3] = 0;
  sigmas[7] = 0;
  SharedDiagonal constrained = noiseModel::Constrained::MixedSigmas(sigmas);

  // Expected result
  Vector3 expectedSigmas(0,0,1.0/3);
  SharedDiagonal expectedModel = noiseModel::Constrained::MixedSigmas(expectedSigmas);
  Matrix expectedRd(11, 3+1);
  expectedRd.setZero();
  expectedRd.row(0) << -1,  0, 1,  0;  // x=z
  expectedRd.row(1) <<  0, -1, 1,  0;  // y=z
  expectedRd.row(2) <<  0,  0, 1,  0;  // z=0 +/- 1/3

  SharedDiagonal actual = constrained->QR(Ab);
  EXPECT(assert_equal(*expectedModel,*actual,1e-6));
  EXPECT(assert_equal(expectedRd,Ab,1e-6)); // Ab was modified in place !!!
}

/* ************************************************************************* */
TEST( NoiseModel, FullyConstrained )
{
  Matrix Ab(3,7);
  Ab <<
      1,0,0,0,0,1,  2, // u+z = 2
      0,0,1,1,0,0,  4, // w+x = 4
      0,1,0,1,1,1,  8; // v+x+y+z=8
  SharedDiagonal constrained = noiseModel::Constrained::All(3);

  // Expected result
  SharedDiagonal expectedModel = noiseModel::Diagonal::Sigmas(Vector3 (0,0,0));
  Matrix expectedRd{{1, 0, 0, 0, 0, 1, 2},   //
                    {0, 1, 0, 1, 1, 1, 8},   //
                    {0, 0, 1, 1, 0, 0, 4}};  //

  SharedDiagonal actual = constrained->QR(Ab);
  EXPECT(assert_equal(*expectedModel,*actual,1e-6));
  EXPECT(linear_dependent(expectedRd,Ab,1e-6)); // Ab was modified in place !!!
}

/* ************************************************************************* */
// This matches constraint_eliminate2 in testJacobianFactor
TEST(NoiseModel, QRNan )
{
  SharedDiagonal constrained = noiseModel::Constrained::All(2);
  Matrix Ab = Matrix25{{2, 4, 2, 4, 6}, {2, 1, 2, 4, 4}};

  SharedDiagonal expected = noiseModel::Constrained::All(2);
  Matrix expectedAb = Matrix25{{1, 2, 1, 2, 3}, {0, 1, 0, 0, 2.0 / 3}};

  SharedDiagonal actual = constrained->QR(Ab);
  EXPECT(assert_equal(*expected,*actual));
  EXPECT(linear_dependent(expectedAb,Ab));
}

/* ************************************************************************* */
namespace scale_aware_constrained_qr {

// A finite direction with weak information must survive next to a hard constraint.
TEST(NoiseModel, ConstrainedQRRetainsWeakFiniteDirection) {
  Matrix augmented = Matrix::Zero(2, 3);
  augmented(0, 0) = 1.0;
  augmented(1, 1) = 1.0;
  const auto model = noiseModel::Constrained::MixedSigmas(Vector2{0.0, 1e6});

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(2, result->dim());
  EXPECT_DOUBLES_EQUAL(1.0, augmented(1, 1), 1e-12);
}

// Rescaling a finite row and its sigma must preserve its information.
TEST(NoiseModel, ConstrainedQRRetainsSmallWeightedCoefficients) {
  Matrix augmented{{1.0, 0.0, 0.0}, {0.0, 1e-10, 2e-10}};
  const auto model = noiseModel::Constrained::MixedSigmas(Vector2{0.0, 1e-10});

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(2, result->dim());
  EXPECT(assert_equal(Matrix{{1.0, 0.0, 0.0}, {0.0, 1.0, 2.0}}, augmented));
  if (result->dim() == 2)
    EXPECT(assert_equal(Vector2{0.0, 1.0}, result->sigmas()));
}

// Exact substitution must give newly populated finite columns a rank scale.
// The two copies of x=1 observe only y+z; roundoff must not add a third pivot.
TEST(NoiseModel, ConstrainedQRPropagatesFiniteColumnScale) {
  Matrix augmented{{1.0, -0.008, -0.008, 0.0},
                   {1.0, 0.0, 0.0, 1.0},
                   {1.0, 0.0, 0.0, 1.0}};
  const auto model = noiseModel::Constrained::MixedSigmas(Vector3{0.0, 1.0, 1.0});

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(2, result->dim());
  EXPECT(assert_equal(Matrix{{1.0, -0.008, -0.008, 0.0},
                             {0.0, 1.0, 1.0, 125.0},
                             {0.0, 0.0, 0.0, 0.0}},
                      augmented, 1e-12));
}

// Solve A * x = b with constrained QR. Return nothing if it finds another rank.
static Vector solveConstrained(const Matrix& A, const Vector& b,
                               const Vector& sigmas) {
  Matrix augmented(A.rows(), A.cols() + 1);
  augmented << A, b;
  const auto result =
      noiseModel::Constrained::MixedSigmas(sigmas)->QR(augmented);
  const Eigen::Index n = A.cols();
  if (result->dim() != static_cast<size_t>(n)) return Vector();
  return augmented.topLeftCorner(n, n).triangularView<Eigen::Upper>().solve(
      augmented.col(n).head(n));
}

// Solve for [1, 2, ...] with these exact rows and a measurement of each
// variable. All data agree. Return nothing if QR finds another rank.
static Vector solveWithExactRows(const Matrix& rows) {
  const Eigen::Index exact = rows.rows(), n = rows.cols();
  Matrix A(exact + n, n);
  A << rows, Matrix::Identity(n, n);
  Vector sigmas = Vector::Ones(exact + n);
  sigmas.head(exact).setZero();
  return solveConstrained(A, A * Vector::LinSpaced(n, 1, n), sigmas);
}

// If an exact row depends on the others, only roundoff is left of it. This must
// not count as one more exact equation. Here, one row is the difference of two
// others, or -2 times it. The first case also has an empty row. In the last
// one, a row is the sum of the others, but only the second one gives y
// accurately.
TEST(NoiseModel, ConstrainedQRDropsDependentExactRow) {
  for (const Matrix& rows : {Matrix{{0.0, 0.0, 0.0, 0.0},
                                    {1e7, 2e7, 0.0, 0.0},
                                    {1e7 + 1.0, 2e7, 3.0, 0.0},
                                    {1.0, 0.0, 3.0, 0.0}},
                             Matrix{{-1e7, 0.0, 1e7, 0.0},
                                    {-1e7, 2.0, 1e7 + 1.0, -1.0},
                                    {0.0, 2.0, 1.0, -1.0},
                                    {2e7, 2e7, 0.0, 0.0}},
                             Matrix{{3e8, 3e8, 0.0, 0.0},
                                    {3e8 + 10.0, 3e8, 10.0, 30.0},
                                    {-20.0, 0.0, -20.0, -60.0},
                                    {1e8, 1e8, 1e8, 0.0}},
                             Matrix{{0.0, 3000.0, 0.0, -2.0},
                                    {1e8, 0.0, 2.0, -1.0},
                                    {3.0, 3000.0, 0.0, -2.0},
                                    {-6.0, 0.0, 0.0, 0.0}},
                             Matrix{{3000.0, 0.0, -1e6, 0.0},
                                    {0.0, 1e-6, 0.0, 0.0},
                                    {2000.0, 0.0, -3e6, 0.0},
                                    {5000.0, 1e-6, -4e6, 0.0}}}) {
    EXPECT(assert_equal(Vector(Vector4(1, 2, 3, 4)), solveWithExactRows(rows),
                        1e-6));
  }
}

// The roundoff grows with the number of rows. Here, the second half of the
// exact rows depends on the first one, and the last variables are measured.
TEST(NoiseModel, ConstrainedQRDropsManyDependentExactRows) {
  const Eigen::Index exact = 100, measured = 20, n = exact + measured;
  std::mt19937 rng(42);
  const auto random = [&rng]() { return rng() / 4294967296.0 - 0.5; };
  Matrix A = Matrix::Zero(2 * exact + measured, n);
  A.topRows(exact) = 1e6 * Matrix::NullaryExpr(exact, n, random);
  const Matrix weights = Matrix::NullaryExpr(exact, exact, random);
  A.middleRows(exact, exact) = weights * A.topRows(exact);
  A.bottomRightCorner(measured, measured).setIdentity();
  const Vector expected = Vector::Ones(n);
  Vector sigmas = Vector::Ones(A.rows());
  sigmas.head(2 * exact).setZero();
  EXPECT(
      assert_equal(expected, solveConstrained(A, A * expected, sigmas), 1e-8));
}

// Roundoff can also be left of a single coefficient. Here, all exact rows are
// needed. In the first case, two coefficients of the first row are a third of
// those of the second one, so after one step, only z is left. In the other two,
// a coefficient vanishes after two steps.
TEST(NoiseModel, ConstrainedQRLeavesOutRoundoffInIndependentRow) {
  for (const Matrix& rows : {Matrix{{3.0, 1.0, 30.0}, {9.0, 3.0, 0.0}},
                             Matrix{{1.0, 1.0, 1.0, 9.0, 3.0},
                                    {1.0, 7.0, -1.0, 9.0, -2.0},
                                    {7.0, 2.0, 9.0, 7.0, 1.0},
                                    {0.0, 3.0, -1.0, 0.0, 1.0}},
                             Matrix{{2.0, 1.0, 0.0, 9.0, 3.0, 3.0},
                                    {7.0, 1.0, -1.0, 9.0, -1.0, 0.0},
                                    {-1.0, 0.0, 7.0, 0.0, 0.0, 1.0},
                                    {0.0, 0.0, -1.0, 0.0, 0.0, 2.0}}}) {
    const Vector expected = Vector::LinSpaced(rows.cols(), 1, rows.cols());
    EXPECT(assert_equal(expected, solveWithExactRows(1e7 * rows), 1e-6));
  }
}

// The position at time t on a 2D track, in a turned frame. The first n
// variables are the coefficients of the polynomial x(t), the others those of
// y(t).
static Matrix trackPosition(double t, Eigen::Index n, const Matrix2& turn) {
  Matrix position = Matrix::Zero(2, 2 * n);
  for (Eigen::Index i = 0; i < n; ++i)
    position(0, i) = position(1, n + i) = std::pow(t, i);
  return turn * position;
}

// The roundoff stays if terms cancel in two steps. Here, the positions at two
// times are known exactly. For t * t, the second step only subtracts the
// difference of the squares, but the roundoff is that of the squares.
TEST(NoiseModel, ConstrainedQRLeavesOutRoundoffOfEarlierTerms) {
  const Matrix2 turn{{0.8, -0.6}, {0.6, 0.8}};
  Matrix rows(4, 6);
  rows << trackPosition(10000.0, 3, turn), trackPosition(10001.0, 3, turn);
  EXPECT(
      assert_equal(Vector::LinSpaced(6, 1, 6), solveWithExactRows(rows), 1e-5));
}

// The roundoff grows during a long elimination. Here, a track of 30 s is
// measured every second, and known exactly at four times in a turned frame.
TEST(NoiseModel, ConstrainedQRLeavesOutRoundoffOfLongElimination) {
  const Matrix2 turn{{0.8, -0.6}, {0.6, 0.8}};
  Matrix A(70, 14);
  for (Eigen::Index i = 0; i < 4; ++i)
    A.middleRows<2>(2 * i) = trackPosition(13.0 + i, 7, turn);
  for (Eigen::Index i = 0; i <= 30; ++i)
    A.middleRows<2>(8 + 2 * i) = trackPosition(i, 7, I_2x2);
  const Vector expected = Vector::Ones(14);
  Vector sigmas = Vector::Ones(70);
  sigmas.head<8>().setZero();
  EXPECT(
      assert_equal(expected, solveConstrained(A, A * expected, sigmas), 1e-4));
}

// Roundoff of 1e-16 matters, too, if a finite row with a weak pivot is
// substituted. The first two rows say z = 3. Without the roundoff in the second
// column, there is no term with w in this equation.
TEST(NoiseModel, ConstrainedQRLeavesOutRoundoffNextToWeakPivot) {
  const Matrix A{{0.3, 0.9, 0.0, 0.0},
                 {3 * 0.3, 3 * 0.9, 1.0, 0.0},
                 {0.0, 1e-10, 0.0, 1.0},
                 {0.0, 0.0, 0.0, 1.0},
                 {0.0, 0.0, 1.0, 0.0}};
  const Vector4 expected(1.0, 2.0, 3.0, 4.0);
  Vector b = A * expected, sigmas = Vector::Ones(5);
  b(4) = 5.0;  // disagrees with the exact rows
  sigmas.head<2>().setZero();
  EXPECT(assert_equal(Vector(expected), solveConstrained(A, b, sigmas), 1e-3));
}

// Exact rows of very different sizes must be kept, but not the third one, which
// is the sum of the first two.
TEST(NoiseModel, ConstrainedQRKeepsExactRowsOfDifferentSizes) {
  const double large = std::sqrt(2.0) * 1e8, small = std::sqrt(3.0);
  const Matrix A{{1.0, 1e8, large, 1e8},
                 {1.0, 1.0, small, 1.0},
                 {2.0, 1e8 + 1.0, large + small, 1e8 + 1.0},
                 {0.0, 0.0, 0.0, 1e-7},
                 {0.0, 0.0, 1.0, 0.0},
                 {0.0, 0.0, 0.0, 1.0}};
  Vector sigmas = Vector::Zero(6);
  sigmas.tail<2>().setOnes();
  const Vector4 expected(1.0, 2.0, 3.0, 4.0);
  Vector b = A * expected;
  b(5) = 5.0;  // disagrees with the exact row
  EXPECT(assert_equal(Vector(expected), solveConstrained(A, b, sigmas), 1e-6));
}

// Exact rows that are nearly dependent must be kept, too. The position p + v *
// t is known at two GPS times that are only 0.1 ms apart, which gives v.
TEST(NoiseModel, ConstrainedQRKeepsNearlyDependentExactRows) {
  const double t = 1.45e9, dt = 1.0 / 8192, v = 2.0;
  const Matrix A{{1.0, t}, {1.0, t + dt}, {1.0, 0.0}, {0.0, 1.0}};
  const Vector4 b(0.0, v * dt, 0.0, 0.0);  // the last two disagree
  EXPECT(assert_equal(Vector(Vector2(-v * t, v)),
                      solveConstrained(A, b, Vector4(0.0, 0.0, 1e12, 1e3)),
                      1e-9));
}

// The given coefficients count as exact, also if they are tiny. Here, x is the
// electron content of the ionosphere and y the delay in meters.
TEST(NoiseModel, ConstrainedQRKeepsTinyCoefficient) {
  EXPECT(assert_equal(Vector(Vector2(2e17, 3.24)),
                      solveConstrained(Matrix{{1.62e-17, -1.0}, {5e-18, 0.0}},
                                       Vector2(0.0, 1.0), Vector2(0.0, 1.0)),
                      1e-9));
}

// The same with a large coefficient next to a small one.
TEST(NoiseModel, ConstrainedQRSmallTermInMixedUnits) {
  for (const double arm : {0.0, 1.0}) {
    const Matrix A{{1.0, 0.0, arm}, {0.0, 0.0, 1.0}, {1e-10, 1.0, 1e4}};
    const Vector3 b(1e10, 0.0, 1.0);
    const Vector x = solveConstrained(A, b, Vector3(1.0, 1.0, 0.0));
    LONGS_EQUAL(3, x.size());
    EXPECT_DOUBLES_EQUAL(0.0, x(1), 1e-12);
    EXPECT_DOUBLES_EQUAL(b(2), A.row(2).dot(x), 1e-12);
  }
}

// A zero next to large coefficients is exact, too. The difference of the first
// two rows says z = 1.
TEST(NoiseModel, ConstrainedQRStructuralZero) {
  const double M = 0x1p20, d = 0x1p-27;
  Matrix Ab{{M, M, 0.0, 0.0},
            {M, M, d, d},
            {0.0, 1.0, 0.0, 0.0},
            {0.0, 0.0, 1.0, 0.0}};
  const auto model =
      noiseModel::Constrained::MixedSigmas(Vector4(0.0, 0.0, 1.0, 1.0));
  const auto result = model->QR(Ab);
  LONGS_EQUAL(3, result->dim());
  EXPECT_DOUBLES_EQUAL(0.0, result->sigma(2), 0.0);
  EXPECT_DOUBLES_EQUAL(1.0, Ab(2, 3) / Ab(2, 2), 1e-12);
}

// The first column is empty, so it must be skipped.
TEST(NoiseModel, ConstrainedQRSkippedPrefix) {
  Matrix Ab{{0.0, 1.0, 0.0, 2.0}, {0.0, 1e-10, 1.0, 1.0}};
  const auto model = noiseModel::Constrained::MixedSigmas(Vector2(1.0, 0.0));
  const auto result = model->QR(Ab);
  LONGS_EQUAL(2, result->dim());
  EXPECT(assert_equal(Matrix{{0.0, 1.0, 0.0, 2.0}, {0.0, 0.0, 1.0, 1 - 2e-10}},
                      Ab, 1e-12));
}

// Ranges between two stations are known exactly in both directions, at two GPS
// times that are 1 s apart. This gives the range p + v * t in meters and the
// clock offset b + d * t in seconds. The second pivot is only 1, although its
// terms are 1.45e9. But this does not make the other rows less accurate.
TEST(NoiseModel, ConstrainedQRKeepsExactRowsAfterSmallPivot) {
  const double c = 299792458.0, t = 1.45e9;
  Matrix A(8, 4);
  A << 1.0, t, c, c * t,               //
      -1.0, -t, c, c * t,              //
      1.0, t + 1, c, c * (t + 1),      //
      -1.0, -(t + 1), c, c * (t + 1),  //
      Matrix::Identity(4, 4);
  const Vector4 expected(1000.0, 5.0, 1e-6, 1e-9);
  Vector b = A * expected, sigmas(8);
  b.tail<4>().setZero();  // disagrees with the exact rows
  sigmas << Vector4::Zero(), 1e12, 1.0, 1e3, 1e-8;
  const Vector actual = solveConstrained(A, b, sigmas);
  LONGS_EQUAL(4, actual.size());
  EXPECT_DOUBLES_EQUAL(5.0, actual(1), 1e-3);
  EXPECT_DOUBLES_EQUAL(1e-9, actual(3), 1e-12);
}

// A truly absent direction must still be rejected by the local rank test.
TEST(NoiseModel, ConstrainedQRRejectsNullDirection) {
  Matrix augmented = Matrix::Zero(2, 3);
  augmented(0, 0) = 1.0;
  const auto model = noiseModel::Constrained::MixedSigmas(Vector2{0.0, 1e6});

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(1, result->dim());
}

}  // namespace scale_aware_constrained_qr
/* ************************************************************************* */

namespace blocked_constrained_qr {

// Evaluate only finite rows; exact rows describe the feasible manifold.
Vector finiteGradient(const Matrix& augmented, const Vector& sigmas,
                      const Vector& point) {
  Vector gradient = Vector::Zero(point.size());
  for (Eigen::Index row = 0; row < sigmas.size(); ++row) {
    if (sigmas(row) == 0.0) continue;
    const Vector normal =
        augmented.row(row).head(point.size()).transpose() / sigmas(row);
    const double residual = normal.dot(point) -
                            augmented(row, point.size()) / sigmas(row);
    gradient.noalias() += normal * residual;
  }
  return gradient;
}

// Blocking must not mix an unrelated large RHS into a weak observation.
TEST(NoiseModel, ConstrainedQRBlockedWeakRightHandSide) {
  constexpr size_t variables = 192;
  Matrix augmented = Matrix::Zero(2 * variables, variables + 1);
  Vector expected = Vector::LinSpaced(variables, 0.0, 19.1);
  expected(0) = 2.0;
  expected(1) = 1.0;
  augmented(0, 1) = 1e10;
  augmented(1, 0) = 1e-10;
  for (size_t j = 2; j < variables; ++j) augmented(j, j) = 1.0;
  augmented.col(variables) = augmented.leftCols(variables) * expected;
  const auto model = noiseModel::Constrained::MixedSigmas(
      Vector::Ones(augmented.rows()));

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(variables, result->dim());
  if (result->dim() == variables) {
    const Vector actual = augmented.topLeftCorner(variables, variables)
                              .triangularView<Eigen::Upper>()
                              .solve(augmented.col(variables).head(variables));
    EXPECT(assert_equal(expected, actual, 1e-11));
  }
}

// A nearly dependent pair must not pick up an unrelated, large RHS via Q.
TEST(NoiseModel, ConstrainedQRBlockedNearDependentRightHandSide) {
  constexpr size_t variables = 192;
  Matrix augmented = Matrix::Zero(256, variables + 1);
  augmented(0, 2) = 1.0;
  augmented(0, variables) = 1e10;
  augmented(1, 0) = augmented(1, 1) = augmented(2, 0) = 1.0;
  augmented(2, 1) = 1.0 + 1e-10;
  augmented(2, variables) = 2e-10;
  for (size_t j = 3; j < variables; ++j) augmented(j, j) = 1.0;
  const double expected = 2e-10 / (augmented(2, 1) - 1.0);
  const auto model = noiseModel::Constrained::MixedSigmas(
      Vector::Ones(augmented.rows()));

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(variables, result->dim());
  if (result->dim() == variables) {
    const Vector actual = augmented.topLeftCorner(variables, variables)
                              .triangularView<Eigen::Upper>()
                              .solve(augmented.col(variables).head(variables));
    // This pair's condition number limits attainable accuracy to about 1e-6.
    EXPECT_DOUBLES_EQUAL(-expected, actual(0), 1e-4);
    EXPECT_DOUBLES_EQUAL(expected, actual(1), 1e-4);
    EXPECT_DOUBLES_EQUAL(1e10, actual(2), 1e-5);
  }
}

// Skipped and dependent columns must retain their original variable ordering.
TEST(NoiseModel, ConstrainedQRBlockedStaggeredRank) {
  constexpr size_t variables = 192, rows = 256;
  Matrix augmented(rows, variables + 1);
  for (size_t i = 0; i < rows; ++i)
    for (size_t j = 0; j <= variables; ++j)
      augmented(i, j) = std::sin(0.13 * (i + 1) * (j + 3));
  for (size_t j : {0, 3, 7, 20}) augmented.col(j).setZero();
  augmented.col(19) = 0.008 * augmented.col(11);
  const Matrix original = augmented;
  const Vector sigmas = Vector::Ones(rows);
  const auto model = noiseModel::Constrained::MixedSigmas(sigmas);

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(variables - 5, result->dim());
  const Vector point = Vector::LinSpaced(variables, -0.1, 0.2);
  EXPECT(assert_equal(finiteGradient(original, sigmas, point),
                      finiteGradient(augmented, result->sigmas(), point),
                      1e-8));
}

// Affine, opposing and redundant hard rows must preserve finite information.
TEST(NoiseModel, ConstrainedQRBlockedAffineWeightedInformation) {
  constexpr size_t variables = 192, finiteRows = 256;
  Matrix augmented = Matrix::Zero(finiteRows + 4, variables + 1);
  Vector sigmas = Vector::Zero(augmented.rows());
  for (size_t i = 0; i < finiteRows; ++i) {
    sigmas(i) = std::pow(10.0, static_cast<int>(i % 5) - 2);
    for (size_t j = 0; j <= variables; ++j)
      augmented(i, j) = sigmas(i) *
                        std::sin(0.17 * (i + 2) * (j + 1));
  }
  augmented(finiteRows, 0) = 1.0;
  augmented(finiteRows, variables) = 0.25;
  augmented.row(finiteRows + 1) = -augmented.row(finiteRows);
  augmented(finiteRows + 2, 30) = 1.0;
  augmented(finiteRows + 2, variables) = -0.1;
  augmented.row(finiteRows + 3) =
      augmented.row(finiteRows) + 2.0 * augmented.row(finiteRows + 2);
  const Matrix original = augmented;
  const auto model = noiseModel::Constrained::MixedSigmas(sigmas);

  const auto result = model->QR(augmented);
  EXPECT_LONGS_EQUAL(variables, result->dim());
  Vector point = Vector::LinSpaced(variables, -0.1, 0.2);
  point(0) = 0.25;
  point(30) = -0.1;
  Vector expected = finiteGradient(original, sigmas, point);
  Vector actual = finiteGradient(augmented, result->sigmas(), point);
  // Gradients are compared along the hard constraints' free directions.
  expected(0) = actual(0) = expected(30) = actual(30) = 0.0;
  EXPECT(assert_equal(expected, actual, 1e-8));
  for (Eigen::Index row = 0; row < result->sigmas().size(); ++row) {
    if (result->sigmas()(row) != 0.0) continue;
    EXPECT_DOUBLES_EQUAL(augmented(row, variables),
                        augmented.row(row).head(variables).dot(point), 1e-10);
  }
}

}  // namespace blocked_constrained_qr
/* ************************************************************************* */

/* ************************************************************************* */
TEST(NoiseModel, SmartSqrtInformation )
{
  bool smart = true;
  gtsam::SharedGaussian expected = Unit::Create(3);
  gtsam::SharedGaussian actual = Gaussian::SqrtInformation(I_3x3, smart);
  EXPECT(assert_equal(*expected,*actual));
}

/* ************************************************************************* */
TEST(NoiseModel, SmartSqrtInformation2 )
{
  bool smart = true;
  gtsam::SharedGaussian expected = Unit::Isotropic::Sigma(3,2);
  gtsam::SharedGaussian actual = Gaussian::SqrtInformation(0.5*I_3x3, smart);
  EXPECT(assert_equal(*expected,*actual));
}

/* ************************************************************************* */
TEST(NoiseModel, SmartInformation )
{
  bool smart = true;
  gtsam::SharedGaussian expected = Unit::Isotropic::Variance(3,2);
  Matrix M = 0.5*I_3x3;
  EXPECT(checkIfDiagonal(M));
  gtsam::SharedGaussian actual = Gaussian::Information(M, smart);
  EXPECT(assert_equal(*expected,*actual));
}

/* ************************************************************************* */
TEST(NoiseModel, SmartCovariance )
{
  bool smart = true;
  gtsam::SharedGaussian expected = Unit::Create(3);
  gtsam::SharedGaussian actual = Gaussian::Covariance(I_3x3, smart);
  EXPECT(assert_equal(*expected,*actual));
}

/* ************************************************************************* */
// Verifies that the smart constructors keep a correlation in any units, such as
// seconds for clock states, whose variances are far below 1e-9.
TEST(NoiseModel, SmartKeepsCorrelationInAnyUnits) {
  const Vector2 v(1.0, -2.0);
  for (const double correlation : {1e-6, 0.9, 0.999}) {
    const Matrix2 covariance{{4.0, 2.0 * correlation},
                             {2.0 * correlation, 1.0}};
    const auto expected = Gaussian::Covariance(covariance, false);
    for (const double unit1 : {1e-10, 1.0, 1e10}) {
      for (const double unit2 : {1e-10, 1.0, 1e10}) {
        const Matrix2 units = Vector2(unit1, unit2).asDiagonal();
        const Matrix2 inverse = Vector2(1.0 / unit1, 1.0 / unit2).asDiagonal();
        for (const auto& model :
             {Gaussian::Covariance(units * covariance * units),
              Gaussian::Information(inverse * expected->information() *
                                    inverse),
              Gaussian::SqrtInformation(expected->R() * inverse)}) {
          EXPECT(assert_equal(expected->whiten(v), model->whiten(units * v)));
        }
      }
    }
  }
}

/* ************************************************************************* */
// Verifies that correlations as small as round-off give a diagonal model.
TEST(NoiseModel, SmartDropsNegligibleCorrelation) {
  for (const double unit : {1e-10, 1.0, 1e10}) {
    const Matrix2 M = unit * Matrix2{{4.0, 1e-12}, {1e-12, 1.0}};
    for (const auto& model :
         {Gaussian::Covariance(M), Gaussian::Information(M)}) {
      EXPECT(std::dynamic_pointer_cast<Diagonal>(model) != nullptr);
      EXPECT(!model->isConstrained());
    }
  }
  const auto model = Gaussian::SqrtInformation(Matrix2{{4.0, 1e-12}, {0, 1}});
  EXPECT(std::dynamic_pointer_cast<Diagonal>(model) != nullptr);
}

/* ************************************************************************* */
// Verifies that a nearly diagonal square root stays dense if its other entry is
// above 1e-9. Diagonal::Sigmas would reject the negative diagonal entry, and
// turn the large one into a constraint.
TEST(NoiseModel, SmartKeepsSignedAndLargeRoots) {
  const Vector2 v(1.0, -1.0);
  for (const Matrix2& R :
       {Matrix2{{-2.0, 1e-6}, {0.0, 1e4}}, Matrix2{{2.0, 1e-3}, {0.0, 1e10}}}) {
    const auto expected = Gaussian::SqrtInformation(R, false);
    const auto actual = Gaussian::SqrtInformation(R);
    EXPECT(!actual->isConstrained());
    EXPECT(assert_equal(expected->whiten(v), actual->whiten(v)));
  }
}

/* ************************************************************************* */
// Verifies that a nearly perfect correlation keeps its accuracy in any units.
// All numbers are powers of two, so that the covariance has no roundoff.
TEST(NoiseModel, SmartKeepsNearlyPerfectCorrelation) {
  const double tiny = std::ldexp(1.0, -21);  // unexplained part of sigma 1
  const Matrix2 U{{tiny, 1.0}, {0.0, 1.0}};
  const Matrix2 R{{1.0 / tiny, -1.0 / tiny}, {0.0, 1.0}};
  for (const int exponent1 : {-33, 0, 33}) {
    for (const int exponent2 : {-33, 0, 33}) {
      const Vector2 units(std::ldexp(1.0, exponent1),
                          std::ldexp(1.0, exponent2));
      const Matrix2 scaledU = units.asDiagonal() * U;
      const auto model = Gaussian::Covariance(scaledU * scaledU.transpose());
      EXPECT(assert_equal(Matrix(R), Matrix(model->R() * units.asDiagonal())));
    }
  }
}

/* ************************************************************************* */
// Verifies that perfectly correlated variables, whose covariance has no
// inverse, keep their variances. In the last covariance, roundoff leaves a tiny
// positive pivot instead of zero.
TEST(NoiseModel, SmartDropsPerfectCorrelation) {
  const Vector2 v(0.1, 0.7);
  for (const Matrix& covariance :
       {Matrix(Matrix2{{4.0, 2.0}, {2.0, 1.0}}), Matrix(Matrix3::Ones()),
        Matrix(v * v.transpose())}) {
    const SharedGaussian expected = Diagonal::Variances(covariance.diagonal());
    const SharedGaussian actual = Gaussian::Covariance(covariance);
    EXPECT(assert_equal(*expected, *actual));
  }

  // Without this simplification, a decomposition that fails gives NaN.
  EXPECT(Gaussian::Covariance(Matrix3::Ones(), false)->R().hasNaN());

  // For two variables, up to 2^-49 of a variance counts as roundoff.
  for (const int exponent : {-50, -48}) {
    const Matrix2 covariance{{1.0 + std::ldexp(1.0, exponent), 1.0},
                             {1.0, 1.0}};
    const auto model = Gaussian::Covariance(covariance);
    const bool diagonal = std::dynamic_pointer_cast<Diagonal>(model) != nullptr;
    EXPECT(diagonal == (exponent == -50));
  }
}

/* ************************************************************************* */
// Verifies that a singular covariance is recognized in any units, although its
// last two variables are nearly equal. Together they explain the first one, but
// that amplifies roundoff.
TEST(NoiseModel, SmartDropsCombinedPerfectCorrelation) {
  // The variables a + b, a and a + b / 1000, for independent a and b
  const Matrix32 J{{1.0, 1.0}, {1.0, 0.0}, {1.0, 1e-3}};
  for (const double unit1 : {1e-10, 1.0, 1e10}) {
    for (const double unit2 : {1e-10, 1.0, 1e10}) {
      const Matrix32 A = Vector3(unit1, unit2, 1.0).asDiagonal() * J;
      const Matrix3 covariance = A * A.transpose();
      const SharedGaussian expected =
          Diagonal::Variances(covariance.diagonal());
      EXPECT(assert_equal(*expected, *Gaussian::Covariance(covariance)));
    }
  }
}

/* ************************************************************************* */
// Verifies that the information about a position survives if there is none
// about the attitude, which comes first in the tangent space of a Pose3.
TEST(NoiseModel, InformationOfPositionOnly) {
  const Matrix3 sigma5cm = 0.0025 * Matrix3{{1.0, 0.5, 0.2},  //
                                            {0.5, 1.0, 0.3},
                                            {0.2, 0.3, 4.0}};
  Matrix6 information = Matrix6::Zero();
  information.bottomRightCorner<3, 3>() = sigma5cm.inverse();
  const auto model = Gaussian::Information(information);
  EXPECT(assert_equal(Matrix(information), model->information(), 1e-9));
}

/* ************************************************************************* */
// Verifies that an information matrix with one measured direction, which is
// singular, gives the whitened error of that direction in any units.
TEST(NoiseModel, InformationOfOneDirection) {
  const Vector3 direction(1.0, -0.3, 0.7), v(0.4, 2.0, -1.0);
  for (const double unit1 : {1e-10, 1.0, 1e10}) {
    for (const double unit2 : {1e-10, 1.0, 1e10}) {
      const Vector3 units(unit1, unit2, 1.0);
      const Vector3 h = direction.cwiseQuotient(units);
      const auto model = Gaussian::Information(h * h.transpose());
      EXPECT_DOUBLES_EQUAL(std::abs(direction.dot(v)),
                           model->whiten(units.cwiseProduct(v)).norm(), 1e-7);
    }
  }
}

/* ************************************************************************* */
// Verifies that singular matrices may be slightly indefinite in any units. The
// first one is from the direction (sqrt(3), 1), rounded to six digits.
TEST(NoiseModel, AcceptsRoundedSingularMatrices) {
  for (const Matrix2& rounded : {Matrix2{{1.0, 0.577350}, {0.577350, 0.333333}},
                                 Matrix2{{1.0, 1.00009}, {1.00009, 1.0}}}) {
    for (const double unit1 : {1e-10, 1.0, 1e10}) {
      for (const double unit2 : {1e-10, 1.0, 1e10}) {
        const Matrix2 units = Vector2(unit1, unit2).asDiagonal();
        const Matrix2 inverse = Vector2(1.0 / unit1, 1.0 / unit2).asDiagonal();
        const Matrix2 M = units * rounded * units;
        const Matrix information = Gaussian::Information(M)->information();
        EXPECT(assert_equal(Matrix(rounded),
                            Matrix(inverse * information * inverse), 1e-4));
        const SharedGaussian variances = Diagonal::Variances(M.diagonal());
        EXPECT(assert_equal(*variances, *Gaussian::Covariance(M)));
      }
    }
  }
}

/* ************************************************************************* */
// Verifies that a correlation above 1 is rejected in any units of its two
// variables, also if both have hardly any information of their own.
TEST(NoiseModel, RejectsIndefiniteMatrices) {
  for (const Matrix2& indefinite : {Matrix2{{1.0, 1.00011}, {1.00011, 1.0}},
                                    Matrix2{{1.0, 2.0}, {2.0, 1.0}}}) {
    for (const double unit1 : {1e-10, 1.0, 1e10}) {
      for (const double unit2 : {1e-10, 1.0, 1e10}) {
        const Matrix2 units = Vector2(unit1, unit2).asDiagonal();
        const Matrix2 M = units * indefinite * units;
        CHECK_EXCEPTION(Gaussian::Information(M), std::invalid_argument);
        CHECK_EXCEPTION(Gaussian::Covariance(M), std::invalid_argument);
      }
    }
  }
  const Matrix3 M{{1e-12, 0.1, 0.0}, {0.1, 1e-12, 0.0}, {0.0, 0.0, 1.0}};
  CHECK_EXCEPTION(Gaussian::Information(M), std::invalid_argument);
}

/* ************************************************************************* */
// Verifies that a diagonal entry can't be negative, or zero if the variable has
// correlations. The units can only differ a little here, because Information()
// takes such an entry for roundoff below 1e-9 of the other one. Covariance()
// doesn't, because a variance close to zero would be a constraint.
TEST(NoiseModel, RejectsNegativeDiagonal) {
  for (const Matrix2& indefinite :
       {Matrix2{{-1.0, 2.0}, {2.0, 1.0}}, Matrix2{{-1.0, 0.0}, {0.0, 1.0}},
        Matrix2{{0.0, 1.0}, {1.0, 1.0}}}) {
    for (const double unit1 : {1e-2, 1.0, 1e2}) {
      for (const double unit2 : {1e-2, 1.0, 1e2}) {
        const Matrix2 units = Vector2(unit1, unit2).asDiagonal();
        const Matrix2 M = units * indefinite * units;
        CHECK_EXCEPTION(Gaussian::Information(M), std::invalid_argument);
        CHECK_EXCEPTION(Gaussian::Covariance(M), std::invalid_argument);
      }
    }
  }
  CHECK_EXCEPTION(Gaussian::Covariance(Matrix2{{1.0, 0.0}, {0.0, -1e-14}}),
                  std::invalid_argument);
}

/* ************************************************************************* */
// Verifies that the last two variables can have indefinite roundoff instead of
// information, which marginalization leaves, for example. The other variables
// keep their information in any units.
TEST(NoiseModel, InformationWithRoundoff) {
  const Vector4 v(1.0, 2.0, 3.0, 4.0);
  for (const Matrix2& roundoff :
       {Matrix2{{1e-14, 0.0}, {0.0, -1e-14}},      // no correlations
        Matrix2{{0.0, 1e-14}, {1e-14, 1e-14}},     // zero, but correlated
        Matrix2{{1e-14, 2e-14}, {2e-14, 1e-14}}})  // correlation above 1
  {
    for (const double correlation : {0.0, 0.5}) {
      for (const double unit1 : {1.0, 1e10}) {
        for (const double unit2 : {1.0, 1e10}) {
          Matrix4 M = Matrix4::Zero();
          M.topLeftCorner<2, 2>() = Matrix2{{1.0, correlation},  //
                                            {correlation, 1.0}};
          M.bottomRightCorner<2, 2>() = roundoff;
          const Vector4 units(unit1, unit2, 1.0, 1.0);
          M = units.asDiagonal() * M * units.asDiagonal();
          const auto model = Gaussian::Information(M);
          EXPECT_DOUBLES_EQUAL(
              5.0 + 4.0 * correlation,
              model->squaredMahalanobisDistance(v.cwiseQuotient(units)), 1e-9);
        }
      }
    }
  }
}

/* ************************************************************************* */
TEST(NoiseModel, ScalarOrVector )
{
  bool smart = true;
  SharedGaussian expected = Unit::Create(3);
  SharedGaussian actual = Gaussian::Covariance(I_3x3, smart);
  EXPECT(assert_equal(*expected,*actual));
}

/* ************************************************************************* */
TEST(NoiseModel, WhitenInPlace)
{
  Vector sigmas = Vector3(0.1, 0.1, 0.1);
  SharedDiagonal model = Diagonal::Sigmas(sigmas);
  Matrix A = I_3x3;
  model->WhitenInPlace(A);
  Matrix expected = I_3x3 * 10;
  EXPECT(assert_equal(expected, A));
}

/* ************************************************************************* */
TEST(NoiseModel, InPlaceVectorOperations)
{
  SharedGaussian gaussian = Gaussian::SqrtInformation(R, false);
  Vector v = Vector3(5.0, 10.0, 15.0);
  Vector expected = gaussian->unwhiten(v);
  Vector actual = v;
  gaussian->unwhitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));

  SharedDiagonal diagonal = Diagonal::Sigmas(kSigmas, false);
  v = Vector3(10.0, 20.0, 30.0);
  expected = diagonal->whiten(v);
  actual = v;
  diagonal->whitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));

  v = Vector3(1.0, 2.0, 3.0);
  expected = diagonal->unwhiten(v);
  actual = v;
  diagonal->unwhitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));

  SharedIsotropic isotropic = Isotropic::Sigma(3, kSigma, false);
  v = Vector3(1.0, 2.0, 3.0);
  expected = isotropic->unwhiten(v);
  actual = v;
  isotropic->unwhitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));

  SharedConstrained constrained =
      Constrained::MixedSigmas(Vector3(kSigma, 0.0, kSigma));
  v = Vector3(2.0, 3.0, 4.0);
  expected = constrained->whiten(v);
  actual = v;
  constrained->whitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));
  EXPECT_DOUBLES_EQUAL(v(1), actual(1), 1e-12);

  SharedNoiseModel robust = Robust::Create(mEstimator::Huber::Create(1.345),
                                           diagonal);
  v = Vector3(1.0, 2.0, 3.0);
  expected = robust->whiten(v);
  actual = v;
  robust->whitenInPlace(actual);
  EXPECT(assert_equal(expected, actual));
}

/* ************************************************************************* */
TEST(NoiseModel, InPlaceVectorBlockOperations)
{
  SharedGaussian gaussian = Gaussian::SqrtInformation(R, false);
  SharedDiagonal diagonal = Diagonal::Sigmas(kSigmas, false);
  SharedIsotropic isotropic = Isotropic::Sigma(3, kSigma, false);
  SharedConstrained constrained =
      Constrained::MixedSigmas(Vector3(kSigma, 0.0, kSigma));

  Vector v = Vector::LinSpaced(5, 1.0, 5.0);
  Eigen::Block<Vector> block(v, 1, 0, 3, 1);
  Vector expected = diagonal->whiten(Vector(block));
  diagonal->whitenInPlace(block);
  EXPECT(assert_equal(expected, Vector(block)));

  v = Vector::LinSpaced(5, 1.0, 5.0);
  Eigen::Block<Vector> block_unwhiten(v, 1, 0, 3, 1);
  expected = diagonal->unwhiten(Vector(block_unwhiten));
  diagonal->unwhitenInPlace(block_unwhiten);
  EXPECT(assert_equal(expected, Vector(block_unwhiten)));

  v = Vector::LinSpaced(5, 1.0, 5.0);
  Eigen::Block<Vector> block_constrained(v, 1, 0, 3, 1);
  expected = constrained->whiten(Vector(block_constrained));
  constrained->whitenInPlace(block_constrained);
  EXPECT(assert_equal(expected, Vector(block_constrained)));

  v = Vector::LinSpaced(5, 1.0, 5.0);
  Eigen::Block<Vector> block_iso(v, 1, 0, 3, 1);
  expected = isotropic->unwhiten(Vector(block_iso));
  isotropic->unwhitenInPlace(block_iso);
  EXPECT(assert_equal(expected, Vector(block_iso)));

  v = Vector::LinSpaced(5, 1.0, 5.0);
  Eigen::Block<Vector> block_gauss(v, 1, 0, 3, 1);
  expected = gaussian->unwhiten(Vector(block_gauss));
  gaussian->unwhitenInPlace(block_gauss);
  EXPECT(assert_equal(expected, Vector(block_gauss)));
}

/* ************************************************************************* */

/*
 * These tests are responsible for testing the weight functions for the m-estimators in GTSAM.
 * The weight function is related to the analytic derivative of the loss function. See
 *  https://members.loria.fr/MOBerger/Enseignement/Master2/Documents/ZhangIVC-97-01.pdf
 * for details. This weight function is required when optimizing cost functions with robust
 * penalties using iteratively re-weighted least squares.
 */

TEST(NoiseModel, robustFunctionFair)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::Fair::shared_ptr fair = mEstimator::Fair::Create(k);
  DOUBLES_EQUAL(0.8333333333333333, fair->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.3333333333333333, fair->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(0.3333333333333333, fair->weight(error3), 1e-8);
  DOUBLES_EQUAL(0.8333333333333333, fair->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.441961080151135, fair->loss(error1), 1e-8);
  DOUBLES_EQUAL(22.534692783297260, fair->loss(error2), 1e-8);
  DOUBLES_EQUAL(22.534692783297260, fair->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.441961080151135, fair->loss(error4), 1e-8);
}

// All robust reweight overloads apply identical block and scalar weights.
TEST(NoiseModel, RobustReweightOverloadEquivalence) {
  for (const auto scheme : {mEstimator::Base::Block,
                            mEstimator::Base::Scalar}) {
    const auto model = mEstimator::Huber::Create(1.345, scheme);
    const Matrix A1{{1.0, 2.0}, {3.0, 4.0}};
    const Matrix A2{{5.0}, {6.0}};
    const Matrix A3{{7.0, 8.0}, {9.0, 10.0}};
    const Vector error{{2.0, -0.5}};

    vector<Matrix> expectedMatrices{A1, A2, A3};
    Vector expectedError = error;
    model->reweight(expectedMatrices, expectedError);

    Matrix actual1 = A1, actual2 = A2, actual3 = A3;
    Vector actualError = error;
    model->reweight(actual1, actual2, actual3, actualError);
    EXPECT(assert_equal(expectedMatrices[0], actual1));
    EXPECT(assert_equal(expectedMatrices[1], actual2));
    EXPECT(assert_equal(expectedMatrices[2], actual3));
    EXPECT(assert_equal(expectedError, actualError));

    vector<Matrix> noMatrices;
    Vector vectorExpected = error, vectorActual = error;
    model->reweight(noMatrices, vectorExpected);
    model->reweight(vectorActual);
    EXPECT(assert_equal(vectorExpected, vectorActual));
  }
}

/* ************************************************************************* */
TEST(NoiseModel, robustFunctionHuber)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::Huber::shared_ptr huber = mEstimator::Huber::Create(k);
  DOUBLES_EQUAL(1.0, huber->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.5, huber->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(0.5, huber->weight(error3), 1e-8);
  DOUBLES_EQUAL(1.0, huber->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.5000, huber->loss(error1), 1e-8);
  DOUBLES_EQUAL(37.5000, huber->loss(error2), 1e-8);
  DOUBLES_EQUAL(37.5000, huber->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.5000, huber->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionCauchy)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::Cauchy::shared_ptr cauchy = mEstimator::Cauchy::Create(k);
  DOUBLES_EQUAL(0.961538461538461, cauchy->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.2000, cauchy->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(0.2000, cauchy->weight(error3), 1e-8);
  DOUBLES_EQUAL(0.961538461538461, cauchy->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.490258914416017, cauchy->loss(error1), 1e-8);
  DOUBLES_EQUAL(20.117973905426254, cauchy->loss(error2), 1e-8);
  DOUBLES_EQUAL(20.117973905426254, cauchy->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.490258914416017, cauchy->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionAsymmetricCauchy)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::AsymmetricCauchy::shared_ptr cauchy = mEstimator::AsymmetricCauchy::Create(k);
  DOUBLES_EQUAL(0.961538461538461, cauchy->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.2000, cauchy->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(1.0, cauchy->weight(error3), 1e-8);
  DOUBLES_EQUAL(1.0, cauchy->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.490258914416017, cauchy->loss(error1), 1e-8);
  DOUBLES_EQUAL(20.117973905426254, cauchy->loss(error2), 1e-8);
  DOUBLES_EQUAL(50.0, cauchy->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.5, cauchy->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionGemanMcClure)
{
  const double k = 1.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::GemanMcClure::shared_ptr gmc = mEstimator::GemanMcClure::Create(k);
  DOUBLES_EQUAL(0.25      , gmc->weight(error1), 1e-8);
  DOUBLES_EQUAL(9.80296e-5, gmc->weight(error2), 1e-8);
  DOUBLES_EQUAL(9.80296e-5, gmc->weight(error3), 1e-8);
  DOUBLES_EQUAL(0.25      , gmc->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.2500, gmc->loss(error1), 1e-8);
  DOUBLES_EQUAL(0.495049504950495, gmc->loss(error2), 1e-8);
  DOUBLES_EQUAL(0.495049504950495, gmc->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.2500, gmc->loss(error4), 1e-8);
}

/* ************************************************************************* */
TEST(NoiseModel, robustFunctionGemanMcClureGraduatedScaleInvariant) {
  mEstimator::GemanMcClure::shared_ptr gmc = mEstimator::GemanMcClure::Create(
      1.0, mEstimator::GemanMcClure::GradScheme::SCALE_INVARIANT);
  // At r=zero, error is not dependent on mu
  DOUBLES_EQUAL(0.0, gmc->graduatedLoss(0.0, 0.0), 1e-9);
  DOUBLES_EQUAL(0.0, gmc->graduatedLoss(0.0, 0.5), 1e-9);
  DOUBLES_EQUAL(0.0, gmc->graduatedLoss(0.0, 1.0), 1e-9);

  // At mu=0.0, error is quadratic
  DOUBLES_EQUAL(0.0025, gmc->graduatedLoss(0.1, 0.0), 1e-9);
  DOUBLES_EQUAL(0.4225, gmc->graduatedLoss(1.3, 0.0), 1e-9);
  DOUBLES_EQUAL(38.750625, gmc->graduatedLoss(12.45, 0.0), 1e-9);

  // At mu>0.0, error depends on shape
  DOUBLES_EQUAL(0.00454545454, gmc->graduatedLoss(0.1, 0.5), 1e-9);
  DOUBLES_EQUAL(0.36739130434, gmc->graduatedLoss(1.3, 0.5), 1e-9);
  DOUBLES_EQUAL(5.76217472119, gmc->graduatedLoss(12.45, 0.5), 1e-9);

  // at mu=1.0, error depends is Geman-Mcclure
  DOUBLES_EQUAL(gmc->loss(0.1), gmc->graduatedLoss(0.1, 1.0), 1e-9);
  DOUBLES_EQUAL(gmc->loss(1.3), gmc->graduatedLoss(1.3, 1.0), 1e-9);
  DOUBLES_EQUAL(gmc->loss(12.45), gmc->graduatedLoss(12.45, 1.0), 1e-9);

  // At mu=0, weights are identical at 0.5
  DOUBLES_EQUAL(0.5, gmc->graduatedWeight(0.1, 0.0), 1e-9);
  DOUBLES_EQUAL(0.5, gmc->graduatedWeight(1.3, 0.0), 1e-9);
  DOUBLES_EQUAL(0.5, gmc->graduatedWeight(12.45, 0.0), 1e-9);

  // At mu=1, weights are higher for low error
  DOUBLES_EQUAL(0.9802960494, gmc->graduatedWeight(0.1, 1.0), 1e-9);
  DOUBLES_EQUAL(0.13819598955, gmc->graduatedWeight(1.3, 1.0), 1e-9);
  DOUBLES_EQUAL(0.00004109007, gmc->graduatedWeight(12.45, 1.0), 1e-9);

  // At mu=1, large residuals have ~0 weight
  DOUBLES_EQUAL(0.0, gmc->graduatedWeight(2000.0, 1.0), 1e-9);

  // Across mu, residual of 0 will have weight = 1
  DOUBLES_EQUAL(1.0, gmc->graduatedWeight(0.0, 0.1), 1e-9);
  DOUBLES_EQUAL(1.0, gmc->graduatedWeight(0.0, 0.5), 1e-9);
  DOUBLES_EQUAL(1.0, gmc->graduatedWeight(0.0, 0.8), 1e-9);
}

/* ************************************************************************* */
TEST(NoiseModel, GemanMcClureShapeParameterFromInfluenceThreshold) {
  const double t = 0.1;
  // Tabulated chi2 95th percentiles for dof 1, 2, 3, 6.
  for (const auto& [dof, quantile] : std::map<size_t, double>{
           {1, 3.841459}, {2, 5.991465}, {3, 7.814728}, {6, 12.591587}}) {
    const double c =
        mEstimator::GemanMcClure::ShapeParameterFromInfluenceThreshold(t, dof,
                                                                       0.95);
    const double r = std::sqrt(quantile);
    EXPECT_DOUBLES_EQUAL(t, r * mEstimator::GemanMcClure::Weight(r * r, c * c),
                         1e-5);
    // The influence threshold must lie in (0, r).
    CHECK_EXCEPTION(
        mEstimator::GemanMcClure::ShapeParameterFromInfluenceThreshold(
            1.1 * r, dof, 0.95),
        std::invalid_argument);
    CHECK_EXCEPTION(
        mEstimator::GemanMcClure::ShapeParameterFromInfluenceThreshold(0.0, dof,
                                                                       0.95),
        std::invalid_argument);
  }
}

TEST(NoiseModel, robustFunctionTLS)
{
  const double k = 4.0, error1 = 0.5, error2 = 10.0, error3 = -10.0, error4 = -0.5;
  const mEstimator::TruncatedLeastSquares::shared_ptr tls = mEstimator::TruncatedLeastSquares::Create(k);
  DOUBLES_EQUAL(1.0, tls->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.0, tls->weight(error2), 1e-8);
  DOUBLES_EQUAL(0.0, tls->weight(error3), 1e-8);
  DOUBLES_EQUAL(1.0, tls->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.1250, tls->loss(error1), 1e-8);
  DOUBLES_EQUAL(8.0, tls->loss(error2), 1e-8);
  DOUBLES_EQUAL(8.0, tls->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.1250, tls->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionWelsch)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::Welsch::shared_ptr welsch = mEstimator::Welsch::Create(k);
  DOUBLES_EQUAL(0.960789439152323, welsch->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.018315638888734, welsch->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(0.018315638888734, welsch->weight(error3), 1e-8);
  DOUBLES_EQUAL(0.960789439152323, welsch->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.490132010595960, welsch->loss(error1), 1e-8);
  DOUBLES_EQUAL(12.271054513890823, welsch->loss(error2), 1e-8);
  DOUBLES_EQUAL(12.271054513890823, welsch->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.490132010595960, welsch->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionTukey)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::Tukey::shared_ptr tukey = mEstimator::Tukey::Create(k);
  DOUBLES_EQUAL(0.9216, tukey->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.0, tukey->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(0.0, tukey->weight(error3), 1e-8);
  DOUBLES_EQUAL(0.9216, tukey->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.480266666666667, tukey->loss(error1), 1e-8);
  DOUBLES_EQUAL(4.166666666666667, tukey->loss(error2), 1e-8);
  DOUBLES_EQUAL(4.166666666666667, tukey->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.480266666666667, tukey->loss(error4), 1e-8);
}


TEST(NoiseModel, robustFunctionAsymmetricTukey)
{
  const double k = 5.0, error1 = 1.0, error2 = 10.0, error3 = -10.0, error4 = -1.0;
  const mEstimator::AsymmetricTukey::shared_ptr tukey = mEstimator::AsymmetricTukey::Create(k);
  DOUBLES_EQUAL(0.9216, tukey->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.0, tukey->weight(error2), 1e-8);
  // Test negative value to ensure we take absolute value of error.
  DOUBLES_EQUAL(1.0, tukey->weight(error3), 1e-8);
  DOUBLES_EQUAL(1.0, tukey->weight(error4), 1e-8);

  DOUBLES_EQUAL(0.480266666666667, tukey->loss(error1), 1e-8);
  DOUBLES_EQUAL(4.166666666666667, tukey->loss(error2), 1e-8);
  DOUBLES_EQUAL(50.0, tukey->loss(error3), 1e-8);
  DOUBLES_EQUAL(0.5, tukey->loss(error4), 1e-8);
}

TEST(NoiseModel, robustFunctionDCS)
{
  const double k = 1.0, error1 = 1.0, error2 = 10.0;
  const mEstimator::DCS::shared_ptr dcs = mEstimator::DCS::Create(k);

  DOUBLES_EQUAL(1.0       , dcs->weight(error1), 1e-8);
  DOUBLES_EQUAL(0.00039211, dcs->weight(error2), 1e-8);

  DOUBLES_EQUAL(0.5         , dcs->loss(error1), 1e-8);
  DOUBLES_EQUAL(1.4801980198, dcs->loss(error2), 1e-8);
}

TEST(NoiseModel, robustFunctionL2WithDeadZone)
{
  const double k = 1.0, e0 = -10.0, e1 = -1.01, e2 = -0.99, e3 = 0.99, e4 = 1.01, e5 = 10.0;
  const mEstimator::L2WithDeadZone::shared_ptr lsdz = mEstimator::L2WithDeadZone::Create(k);

  DOUBLES_EQUAL(0.9,           lsdz->weight(e0), 1e-8);
  DOUBLES_EQUAL(0.00990099009, lsdz->weight(e1), 1e-8);
  DOUBLES_EQUAL(0.0,           lsdz->weight(e2), 1e-8);
  DOUBLES_EQUAL(0.0,           lsdz->weight(e3), 1e-8);
  DOUBLES_EQUAL(0.00990099009, lsdz->weight(e4), 1e-8);
  DOUBLES_EQUAL(0.9,           lsdz->weight(e5), 1e-8);

  DOUBLES_EQUAL(40.5,    lsdz->loss(e0), 1e-8);
  DOUBLES_EQUAL(0.00005, lsdz->loss(e1), 1e-8);
  DOUBLES_EQUAL(0.0,     lsdz->loss(e2), 1e-8);
  DOUBLES_EQUAL(0.0,     lsdz->loss(e3), 1e-8);
  DOUBLES_EQUAL(0.00005, lsdz->loss(e4), 1e-8);
  DOUBLES_EQUAL(40.5,    lsdz->loss(e5), 1e-8);
}

/* ************************************************************************* */
TEST(NoiseModel, robustNoiseHuber)
{
  const double k = 10.0, error1 = 1.0, error2 = 100.0;
  Matrix A{{1.0, 10.0}, {100.0, 1000.0}};
  Vector b = Vector2(error1, error2);
  const Robust::shared_ptr robust = Robust::Create(
    mEstimator::Huber::Create(k, mEstimator::Huber::Scalar),
    Unit::Create(2));

  robust->WhitenSystem(A, b);

  DOUBLES_EQUAL(error1, b(0), 1e-8);
  DOUBLES_EQUAL(sqrt(k*error2), b(1), 1e-8);

  DOUBLES_EQUAL(1.0, A(0,0), 1e-8);
  DOUBLES_EQUAL(10.0, A(0,1), 1e-8);
  DOUBLES_EQUAL(sqrt(k*100.0), A(1,0), 1e-8);
  DOUBLES_EQUAL(sqrt(k/100.0)*1000.0, A(1,1), 1e-8);
}

TEST(NoiseModel, robustNoiseGemanMcClure)
{
  const double k = 1.0, error1 = 1.0, error2 = 100.0;
  const double a00 = 1.0, a01 = 10.0, a10 = 100.0, a11 = 1000.0;
  Matrix A{{a00, a01}, {a10, a11}};
  Vector b = Vector2(error1, error2);
  const Robust::shared_ptr robust =
      Robust::Create(mEstimator::GemanMcClure::Create(
                         k, mEstimator::GemanMcClure::GradScheme::STANDARD,
                         mEstimator::GemanMcClure::Scalar),
                     Unit::Create(2));

  robust->WhitenSystem(A, b);

  const double k2 = k*k;
  const double k4 = k2*k2;
  const double k2error = k2 + error2*error2;

  const double sqrt_weight_error1 = sqrt(0.25);
  const double sqrt_weight_error2 = sqrt(k4/(k2error*k2error));

  DOUBLES_EQUAL(sqrt_weight_error1*error1, b(0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*error2, b(1), 1e-8);

  DOUBLES_EQUAL(sqrt_weight_error1*a00, A(0,0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error1*a01, A(0,1), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*a10, A(1,0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*a11, A(1,1), 1e-8);
}

TEST(NoiseModel, robustNoiseTLS)
{
  const double k = 1.0, error1 = 1.0, error2 = 100.0;
  const double a00 = 1.0, a01 = 10.0, a10 = 100.0, a11 = 1000.0;
  Matrix A{{a00, a01}, {a10, a11}};
  Vector b = Vector2(error1, error2);
  const Robust::shared_ptr robust = Robust::Create(
      mEstimator::TruncatedLeastSquares::Create(
          k, mEstimator::TruncatedLeastSquares::GradScheme::STANDARD,
          mEstimator::TruncatedLeastSquares::Scalar),
      Unit::Create(2));

  robust->WhitenSystem(A, b);

  const double sqrt_weight_error1 = 1.0;
  const double sqrt_weight_error2 = 0.0;

  DOUBLES_EQUAL(sqrt_weight_error1*error1, b(0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*error2, b(1), 1e-8);

  DOUBLES_EQUAL(sqrt_weight_error1*a00, A(0,0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error1*a01, A(0,1), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*a10, A(1,0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight_error2*a11, A(1,1), 1e-8);
}

// DCS must match the derivative of its loss, including graduation and clipping.
TEST(NoiseModel, DCSLossDerivative) {
  const double step = 1e-6;
  for (double c : {0.5, 1.0, 5.0}) {
    const auto dcs = mEstimator::DCS::Create(c);
    for (double mu : {0.0, 0.2, 0.7, 1.0}) {
      for (double residual : {-10.0, -2.0, -0.5, 0.0, 0.5, 2.0, 10.0}) {
        const double derivative =
            (dcs->graduatedLoss(residual + step, mu) -
             dcs->graduatedLoss(residual - step, mu)) / (2 * step);
        DOUBLES_EQUAL(residual * dcs->graduatedWeight(residual, mu),
                     derivative, 1e-7);
      }
      if (mu > 0) {
        const double threshold = std::sqrt(c / mu);
        DOUBLES_EQUAL(0.5 * threshold * threshold,
                     dcs->graduatedLoss(threshold, mu), 1e-12);
        const double derivative =
            (dcs->graduatedLoss(threshold + step, mu) -
             dcs->graduatedLoss(threshold - step, mu)) / (2 * step);
        DOUBLES_EQUAL(threshold, derivative, 2e-6);
      }
    }
  }
}

// Checks DCS row weighting without changing the established IRLS weights.
TEST(NoiseModel, robustNoiseDCS)
{
  const double k = 1.0, error1 = 1.0, error2 = 100.0;
  const double a00 = 1.0, a01 = 10.0, a10 = 100.0, a11 = 1000.0;
  Matrix A{{a00, a01}, {a10, a11}};
  Vector b = Vector2(error1, error2);
  const Robust::shared_ptr robust = Robust::Create(
    mEstimator::DCS::Create(k, mEstimator::DCS::Scalar),
    Unit::Create(2));

  robust->WhitenSystem(A, b);

  const double sqrt_weight = 2.0*k/(k + error2*error2);

  DOUBLES_EQUAL(error1, b(0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight*error2, b(1), 1e-8);

  DOUBLES_EQUAL(a00, A(0,0), 1e-8);
  DOUBLES_EQUAL(a01, A(0,1), 1e-8);
  DOUBLES_EQUAL(sqrt_weight*a10, A(1,0), 1e-8);
  DOUBLES_EQUAL(sqrt_weight*a11, A(1,1), 1e-8);
}

TEST(NoiseModel, robustNoiseL2WithDeadZone)
{
  double dead_zone_size = 1.0;
  auto robust = noiseModel::Robust::Create(
      noiseModel::mEstimator::L2WithDeadZone::Create(dead_zone_size),
      Unit::Create(3));

  for (int i = 0; i < 5; i++) {
    Vector error = Vector3(i, 0, 0);
    robust->WhitenSystem(error);
    DOUBLES_EQUAL(std::fmax(0, i - dead_zone_size) * i,
                  robust->squaredMahalanobisDistance(error), 1e-8);
  }
}

/* ************************************************************************* */
TEST(NoiseModel, robustNoiseCustomHuber) {
  const double k = 10.0, error1 = 1.0, error2 = 100.0;
  Matrix A{{1.0, 10.0}, {100.0, 1000.0}};
  Vector b = Vector2(error1, error2);
  const Robust::shared_ptr robust =
      Robust::Create(mEstimator::Custom::Create(
                         [k](double e) {
                           const auto abs_e = std::abs(e);
                           return abs_e <= k ? 1.0 : k / abs_e;
                         },
                         [k](double e) {
                           const auto abs_e = std::abs(e);
                           return abs_e <= k ? abs_e * abs_e / 2.0 : k * abs_e - k * k / 2.0;
                         },
                         noiseModel::mEstimator::Custom::Scalar, "Huber"),
                     Unit::Create(2));

  robust->WhitenSystem(A, b);

  DOUBLES_EQUAL(error1, b(0), 1e-8);
  DOUBLES_EQUAL(sqrt(k * error2), b(1), 1e-8);

  DOUBLES_EQUAL(1.0, A(0, 0), 1e-8);
  DOUBLES_EQUAL(10.0, A(0, 1), 1e-8);
  DOUBLES_EQUAL(sqrt(k * 100.0), A(1, 0), 1e-8);
  DOUBLES_EQUAL(sqrt(k / 100.0) * 1000.0, A(1, 1), 1e-8);
}

TEST(NoiseModel, graduatedWeightLossAll) {
  const double e1 = 1.0, e2 = 10.0, k = 5.0;
  auto testWeight = [&](const mEstimator::Base::shared_ptr mest) -> void {
    // Convex \mu = 0.0
    DOUBLES_EQUAL(1.0, mest->graduatedWeight(e1, 0.0), 1e-5);
    DOUBLES_EQUAL(1.0, mest->graduatedWeight(e2, 0.0), 1e-5);
    // Standard for \mu = 1.0
    DOUBLES_EQUAL(mest->weight(e1), mest->graduatedWeight(e1, 1.0), 1e-5);
    DOUBLES_EQUAL(mest->weight(e2), mest->graduatedWeight(e2, 1.0), 1e-5);
  };
  auto testLoss = [&](const mEstimator::Base::shared_ptr mest) -> void {
    // Convex for \mu = 0.0
    DOUBLES_EQUAL(0.5 * e1 * e1, mest->graduatedLoss(e1, 0.0), 1e-5);
    DOUBLES_EQUAL(0.5 * e2 * e2, mest->graduatedLoss(e2, 0.0), 1e-5);
    // Standard for \mu = 1.0
    DOUBLES_EQUAL(mest->loss(e1), mest->graduatedLoss(e1, 1.0), 1e-5);
    DOUBLES_EQUAL(mest->loss(e2), mest->graduatedLoss(e2, 1.0), 1e-5);
  };

  auto huber = mEstimator::Huber::Create(k);
  testWeight(huber);
  testLoss(huber);
  auto cauchy = mEstimator::Cauchy::Create(k);
  testWeight(cauchy);
  testLoss(cauchy);
  auto gmc = mEstimator::GemanMcClure::Create(k);
  testWeight(gmc);
  testLoss(gmc);
  auto welsch = mEstimator::Welsch::Create(k);
  testWeight(welsch);
  testLoss(welsch);
  auto tukey = mEstimator::Tukey::Create(k);
  testWeight(tukey);
  testLoss(tukey);
  auto dcs = mEstimator::DCS::Create(k);
  testWeight(dcs);
  testLoss(dcs);
  auto tlsStandard = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::STANDARD);
  testWeight(tlsStandard);
  testLoss(tlsStandard);
}

TEST(NoiseModel, graduatedWeightLossNonStandard) {
  const double e1 = 1.0, e2 = 10.0, k = 5.0;

  auto tlsGncLinear = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::GNC_LINEAR);
  // Yang's theta -> 0 surrogate is degenerate (all weights vanish), so mu=0 is
  // defined as the all-inlier least-squares initialization step.
  DOUBLES_EQUAL(1.0, tlsGncLinear->graduatedWeight(e1, 0.0), 1e-8);
  DOUBLES_EQUAL(1.0, tlsGncLinear->graduatedWeight(e2, 0.0), 1e-8);
  DOUBLES_EQUAL(0.5 * e1 * e1, tlsGncLinear->graduatedLoss(e1, 0.0), 1e-8);
  DOUBLES_EQUAL(0.5 * e2 * e2, tlsGncLinear->graduatedLoss(e2, 0.0), 1e-8);
  // TLS Linear matches TLS for mu=1
  DOUBLES_EQUAL(tlsGncLinear->weight(e1),
                tlsGncLinear->graduatedWeight(e1, 1.0), 1e-8);
  DOUBLES_EQUAL(tlsGncLinear->weight(e2),
                tlsGncLinear->graduatedWeight(e2, 1.0), 1e-8);
  DOUBLES_EQUAL(tlsGncLinear->loss(e1), tlsGncLinear->graduatedLoss(e1, 1.0),
                1e-8);
  DOUBLES_EQUAL(tlsGncLinear->loss(e2), tlsGncLinear->graduatedLoss(e2, 1.0),
                1e-8);

  auto tlsGncSuperlinear = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::GNC_SUPERLINEAR);
  // TLS Super is never generally convex by construction and has no loss
  DOUBLES_EQUAL(1.0, tlsGncSuperlinear->graduatedWeight(e1, 0.0), 1e-8);
  DOUBLES_EQUAL(0.5, tlsGncSuperlinear->graduatedWeight(e2, 0.0), 1e-8);
  DOUBLES_EQUAL(tlsGncSuperlinear->weight(e1),
                tlsGncSuperlinear->graduatedWeight(e1, 1.0), 1e-8);
  DOUBLES_EQUAL(tlsGncSuperlinear->weight(e2),
                tlsGncSuperlinear->graduatedWeight(e2, 1.0), 1e-8);

  auto gmcScaleInvariant = mEstimator::GemanMcClure::Create(
      k, mEstimator::GemanMcClure::GradScheme::SCALE_INVARIANT);
  // GM Scale Invariant, at mu=0.0 weight depends on shape param
  DOUBLES_EQUAL(0.961538, gmcScaleInvariant->graduatedWeight(e1, 0.0), 1e-6);
  DOUBLES_EQUAL(0.961538, gmcScaleInvariant->graduatedWeight(e2, 0.0), 1e-6);
}

TEST(NoiseModel, lossFunctionAtZero) {
  const double k = 5.0;
  auto fair = mEstimator::Fair::Create(k);
  DOUBLES_EQUAL(fair->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(fair->weight(0), 1, 1e-8);
  auto huber = mEstimator::Huber::Create(k);
  DOUBLES_EQUAL(huber->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(huber->weight(0), 1, 1e-8);
  auto cauchy = mEstimator::Cauchy::Create(k);
  DOUBLES_EQUAL(cauchy->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(cauchy->weight(0), 1, 1e-8);
  auto gmc = mEstimator::GemanMcClure::Create(k);
  DOUBLES_EQUAL(gmc->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(gmc->weight(0), 1, 1e-8);
  auto welsch = mEstimator::Welsch::Create(k);
  DOUBLES_EQUAL(welsch->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(welsch->weight(0), 1, 1e-8);
  auto tukey = mEstimator::Tukey::Create(k);
  DOUBLES_EQUAL(tukey->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(tukey->weight(0), 1, 1e-8);
  auto dcs = mEstimator::DCS::Create(k);
  DOUBLES_EQUAL(dcs->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(dcs->weight(0), 1, 1e-8);
  auto lsdz = mEstimator::L2WithDeadZone::Create(k);
  DOUBLES_EQUAL(lsdz->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(lsdz->weight(0), 0, 1e-8);
  auto assy_cauchy = mEstimator::AsymmetricCauchy::Create(k);
  DOUBLES_EQUAL(assy_cauchy->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(assy_cauchy->weight(0), 1, 1e-8);
  auto assy_tukey = mEstimator::AsymmetricTukey::Create(k);
  DOUBLES_EQUAL(assy_tukey->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(assy_tukey->weight(0), 1, 1e-8);
  auto tls = mEstimator::TruncatedLeastSquares::Create(k);
  DOUBLES_EQUAL(tls->loss(0), 0, 1e-8);
  DOUBLES_EQUAL(tls->weight(0), 1, 1e-8);
}

TEST(NoiseModel, lossFunctionAtZeroGraduated) {
  const double k = 5.0;
  const double mu = 10;
  auto huber = mEstimator::Huber::Create(k);
  DOUBLES_EQUAL(huber->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(huber->graduatedWeight(0, mu), 1, 1e-8);
  auto cauchy = mEstimator::Cauchy::Create(k);
  DOUBLES_EQUAL(cauchy->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(cauchy->graduatedWeight(0, mu), 1, 1e-8);
  auto gmc = mEstimator::GemanMcClure::Create(k);
  DOUBLES_EQUAL(gmc->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(gmc->graduatedWeight(0, mu), 1, 1e-8);
  auto gmcScaleInvariant = mEstimator::GemanMcClure::Create(
      k, mEstimator::GemanMcClure::GradScheme::SCALE_INVARIANT);
  DOUBLES_EQUAL(gmcScaleInvariant->graduatedLoss(0, 0.5), 0, 1e-8);
  DOUBLES_EQUAL(gmcScaleInvariant->graduatedWeight(0, 0.5), 1, 1e-8);
  auto welsch = mEstimator::Welsch::Create(k);
  DOUBLES_EQUAL(welsch->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(welsch->graduatedWeight(0, mu), 1, 1e-8);
  auto tukey = mEstimator::Tukey::Create(k);
  DOUBLES_EQUAL(tukey->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(tukey->graduatedWeight(0, mu), 1, 1e-8);
  auto dcs = mEstimator::DCS::Create(k);
  DOUBLES_EQUAL(dcs->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(dcs->graduatedWeight(0, mu), 1, 1e-8);
  auto tlsStandard = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::STANDARD);
  DOUBLES_EQUAL(tlsStandard->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(tlsStandard->graduatedWeight(0, mu), 1, 1e-8);
  auto tlsGncLinear = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::GNC_LINEAR);
  DOUBLES_EQUAL(tlsGncLinear->graduatedLoss(0, mu), 0, 1e-8);
  DOUBLES_EQUAL(tlsGncLinear->graduatedWeight(0, mu), 1, 1e-8);
  auto tlsGncSuperlinear = mEstimator::TruncatedLeastSquares::Create(
      k, mEstimator::TruncatedLeastSquares::GradScheme::GNC_SUPERLINEAR);
  DOUBLES_EQUAL(tlsGncSuperlinear->graduatedWeight(0, mu), 1, 1e-8);
}

/* ************************************************************************* */
#define TEST_GAUSSIAN(gaussian)\
  EQUALITY(info, gaussian->information());\
  EQUALITY(cov, gaussian->covariance());\
  EXPECT(assert_equal(white, gaussian->whiten(e)));\
  EXPECT(assert_equal(e, gaussian->unwhiten(white)));\
  EXPECT_DOUBLES_EQUAL(251.0, gaussian->squaredMahalanobisDistance(e), 1e-9);\
  EXPECT_DOUBLES_EQUAL(0.5 * 251.0, gaussian->loss(251.0), 1e-9);\
  Matrix A = R.inverse(); Vector b = e;\
  gaussian->WhitenSystem(A, b);\
  EXPECT(assert_equal(I, A));\
  EXPECT(assert_equal(white, b));

TEST(NoiseModel, NonDiagonalGaussian)
{
  Matrix3 R{{6, 5, 4}, {0, 3, 2}, {0, 0, 1}};
  const Matrix3 info = R.transpose() * R;
  const Matrix3 cov = info.inverse();
  const Vector3 e(1, 1, 1), white = R * e;
  Matrix I = I_3x3;


  {
  SharedGaussian gaussian = Gaussian::SqrtInformation(R);
  TEST_GAUSSIAN(gaussian);
  }

  {
  SharedGaussian gaussian = Gaussian::Information(info);
  TEST_GAUSSIAN(gaussian);
  }

  {
  SharedGaussian gaussian = Gaussian::Covariance(cov);
  TEST_GAUSSIAN(gaussian);
  }
}

TEST(NoiseModel, NegLogNormalizationConstant1D) {
  // Very simple 1D noise model, which we can compute by hand.
  double sigma = 0.1;
  // For expected values, we compute -log(1/sqrt(|2πΣ|)) by hand.
  // = 0.5*(log(2π) - log(Σ)) (since it is 1D)
  double expected_value = 0.5 * log(2 * M_PI * sigma * sigma);

  // Gaussian
  {
    Matrix11 R{{1 / sigma}};
    auto noise_model = Gaussian::SqrtInformation(R);
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Diagonal
  {
    auto noise_model = Diagonal::Sigmas(Vector1(sigma));
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Isotropic
  {
    auto noise_model = Isotropic::Sigma(1, sigma);
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Unit
  {
    auto noise_model = Unit::Create(1);
    double actual_value = noise_model->negLogConstant();
    double sigma = 1.0;
    expected_value = 0.5 * log(2 * M_PI * sigma * sigma);
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
}

TEST(NoiseModel, NegLogNormalizationConstant3D) {
  // Simple 3D noise model, which we can compute by hand.
  double sigma = 0.1;
  size_t n = 3;
  // We compute the expected values just like in the NegLogNormalizationConstant1D
  // test, but we multiply by 3 due to the determinant.
  double expected_value = 0.5 * n * log(2 * M_PI * sigma * sigma);

  // Gaussian
  {
    Matrix33 R{{1 / sigma, 2, 3},  //
               {0, 1 / sigma, 4},  //
               {0, 0, 1 / sigma}};
    auto noise_model = Gaussian::SqrtInformation(R);
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Diagonal
  {
    auto noise_model = Diagonal::Sigmas(Vector3(sigma, sigma, sigma));
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Isotropic
  {
    auto noise_model = Isotropic::Sigma(n, sigma);
    double actual_value = noise_model->negLogConstant();
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
  // Unit
  {
    auto noise_model = Unit::Create(3);
    double actual_value = noise_model->negLogConstant();
    double sigma = 1.0;
    expected_value = 0.5 * n * log(2 * M_PI * sigma * sigma);
    EXPECT_DOUBLES_EQUAL(expected_value, actual_value, 1e-9);
  }
}

/* ************************************************************************* */
// Negative sigma values should throw (#695)
TEST(NoiseModel, NegativeSigmaThrows) {
  CHECK_EXCEPTION(noiseModel::Isotropic::Sigma(2, -2.0), std::invalid_argument);
  CHECK_EXCEPTION(noiseModel::Isotropic::Variance(2, -1.0), std::invalid_argument);
  CHECK_EXCEPTION(noiseModel::Diagonal::Sigmas(Vector3(-1.0, 2.0, 3.0)), std::invalid_argument);
}

/* ************************************************************************* */
int main() {  TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */

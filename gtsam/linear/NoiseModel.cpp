/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file NoiseModel.cpp
 * @date Jan 13, 2010
 * @author Richard Roberts
 * @author Frank Dellaert
 */

#include <gtsam/base/cholesky.h>
#include <gtsam/base/timing.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/internal/ConstrainedQR.h>

#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <typeinfo>

using namespace std;

namespace gtsam {
namespace noiseModel {

/* ************************************************************************* */
// update A, b
// A' \define A_{S}-ar and b'\define b-ad
// Linear algebra: takes away projection on latest orthogonal
// Graph: make a new factor on the separator S
// __attribute__ ((noinline))  // uncomment to prevent inlining when profiling
template<class MATRIX>
void updateAb(MATRIX& Ab, int j, const Vector& a, const Vector& rd) {
  size_t n = Ab.cols()-1;
  Ab.middleCols(j+1,n-j) -= a * rd.segment(j+1, n-j).transpose();
}

/* ************************************************************************* */
// Check *above the diagonal* for entries that aren't negligible next to
// scale(i, j). A fixed threshold would depend on the units of the variables:
// clock states in seconds have covariances far below 1e-9.
template <typename SCALE>
static bool isDiagonal(const Matrix& M, const SCALE& scale) {
  for (Eigen::Index i = 0; i < M.rows(); ++i) {
    for (Eigen::Index j = i + 1; j < M.cols(); ++j) {
      if (std::abs(M(i, j)) > 1e-9 * scale(i, j)) return false;
    }
  }
  return true;
}

/* ************************************************************************* */
std::optional<Vector> checkIfDiagonal(const Matrix& M) {
  assert(M.rows() > 0);
  if ((M.diagonal().array() < 0.0).any()) return {};
  const Vector scale = M.diagonal().cwiseSqrt();
  if (!isDiagonal(M, [&](auto i, auto j) { return scale(i) * scale(j); }))
    return {};
  return M.diagonal();
}

/* ************************************************************************* */
// Return an upper-triangular R with R'*R = M, where M can be singular. Throw if
// M is indefinite by more than the two kinds of rounding errors below.
static Matrix semidefiniteRoot(const Matrix& M, double negligible) {
  // Scale the diagonal to 1, so that the units of the variables don't matter.
  // Leave out variables whose diagonal entry is zero or negative.
  const Vector scale = M.diagonal().cwiseMax(0.0).cwiseSqrt();
  const Matrix units = scale * scale.transpose();
  const Matrix scaled =
      (units.array() > 0.0).select(M.array() / units.array(), 0.0);
  const Eigen::SelfAdjointEigenSolver<Matrix> eigen(scaled);

  // Rounding a singular matrix to six digits gives eigenvalues down to about
  // -1e-5, so accept -1e-4. Lower ones, and the entries of variables left out,
  // can only be roundoff of larger numbers. Their part of M is negligible then.
  const Vector size =
      (scale.asDiagonal() * eigen.eigenvectors()).colwise().squaredNorm();
  const Vector part = eigen.eigenvalues().cwiseProduct(size);
  if (!(units.array() > 0.0 || M.array().abs() <= negligible).all() ||
      !(eigen.eigenvalues().array() >= -1e-4 || part.array() >= -negligible)
           .all())
    throw invalid_argument("Gaussian: matrix is not positive semidefinite");

  // Decompose the closest semidefinite matrix. Unlike QR, this gives a positive
  // diagonal, and zeros for directions without information.
  Matrix R = eigen.eigenvectors() *
             eigen.eigenvalues().cwiseMax(0.0).asDiagonal() *
             eigen.eigenvectors().transpose();
  choleskyCareful(R);
  return Matrix(R.triangularView<Eigen::Upper>()) * scale.asDiagonal();
}

/* ************************************************************************* */
void Base::WhitenSystem(Eigen::Block<Matrix> Ab) const {
  const Eigen::Index n = Ab.cols() - 1;
  Matrix A = Ab.leftCols(n);
  Vector b = Ab.col(n);
  WhitenSystem(A, b);
  Ab.leftCols(n) = A;
  Ab.col(n) = b;
}

/* ************************************************************************* */
Vector Base::sigmas() const {
  throw runtime_error("Base::sigmas: sigmas() not implemented for this noise model");
}

/* ************************************************************************* */
double Base::squaredMahalanobisDistance(const Vector& v) const {
  // Note: for Diagonal, which does ediv_, will be correct for constraints
  Vector w = whiten(v);
  return w.dot(w);
}

/* ************************************************************************* */
Gaussian::shared_ptr Gaussian::SqrtInformation(const Matrix& R, bool smart) {
  size_t m = R.rows(), n = R.cols();
  if (m != n)
    throw invalid_argument("Gaussian::SqrtInformation: R not square");
  // An entry of R has the same units as the diagonal entry of its column.
  // Diagonal::Sigmas rejects negative diagonal entries, and makes those above
  // 1e8 constraints. So R also stays dense if any other entry is above 1e-9.
  const auto scale = [&](auto, auto j) {
    return std::min(1.0, std::abs(R(j, j)));
  };
  if (smart && isDiagonal(R, scale))
    return Diagonal::Sigmas(R.diagonal().cwiseInverse(), true);
  // NOTE(frank): only reaches here if !(smart && diagonal)
  return std::make_shared<Gaussian>(R.rows(), R);
}

/* ************************************************************************* */
Gaussian::shared_ptr Gaussian::Information(const Matrix& information, bool smart) {
  size_t m = information.rows(), n = information.cols();
  if (m != n)
    throw invalid_argument("Gaussian::Information: R not square");
  std::optional<Vector> diagonal = {};
  if (smart)
    diagonal = checkIfDiagonal(information);
  if (diagonal)
    return Diagonal::Precisions(*diagonal, true);
  else {
    // Cholesky stops at a variable without information, for example at the
    // attitude if only the position of a pose is measured. Marginalization can
    // leave negative roundoff there.
    const Eigen::LLT<Matrix> llt(information);
    if (llt.info() != Eigen::Success) {
      const double negligible = 1e-9 * information.diagonal().maxCoeff();
      return std::make_shared<Gaussian>(
          n, semidefiniteRoot(information, negligible));
    }
    return std::make_shared<Gaussian>(n, Matrix(llt.matrixU()));
  }
}

/* ************************************************************************* */
Gaussian::shared_ptr Gaussian::Covariance(const Matrix& covariance,
    bool smart) {
  size_t m = covariance.rows(), n = covariance.cols();
  if (m != n)
    throw invalid_argument("Gaussian::Covariance: covariance not square");
  std::optional<Vector> variances = {};
  if (smart)
    variances = checkIfDiagonal(covariance);
  if (variances)
    return Diagonal::Variances(*variances, true);
  else {
    // If covariance = U*U' with an upper-triangular U, then R = inv(U). In
    // reverse order, U is the lower-triangular Cholesky factor. Unlike for
    // inv(covariance), the units of the variables don't affect the accuracy.
    const Eigen::LLT<Matrix> llt(covariance.reverse());
    const bool failed = llt.info() != Eigen::Success;
    if (failed) semidefiniteRoot(covariance, 0.0);  // throws if indefinite
    Matrix R = Matrix::Identity(n, n);
    llt.matrixL().solveInPlace(R);
    R.reverseInPlace();

    // The other variables explain all but 1 / (variance * precision) of each
    // variance. If only roundoff is left, the covariance has no usable inverse,
    // for example for an ImuFactor with one measurement and no integration
    // covariance. Keep only the variances then.
    const Vector variance = covariance.diagonal();
    const Vector precision = R.colwise().squaredNorm();
    const double roundoff = 4.0 * n * std::numeric_limits<double>::epsilon();
    const bool singular =
        failed ||
        (roundoff * variance.array() * precision.array() >= 1.0).any();
    if (smart && singular && (variance.array() > 0.0).all())
      return Diagonal::Variances(variance, true);

    if (failed) R.setConstant(std::numeric_limits<double>::quiet_NaN());
    return std::make_shared<Gaussian>(n, R);
  }
}

/* ************************************************************************* */
void Gaussian::print(const string& name) const {
  gtsam::print(thisR(), name + "Gaussian ");
}

/* ************************************************************************* */
bool Gaussian::equals(const Base& expected, double tol) const {
  const Gaussian* p = dynamic_cast<const Gaussian*> (&expected);
  if (p == nullptr) return false;
  if (typeid(*this) != typeid(*p)) return false;
  return equal_with_abs_tol(R(), p->R(), sqrt(tol));
}

/* ************************************************************************* */
Matrix Gaussian::covariance() const {
  // Uses a fast version of `covariance = information().inverse();`
  const Matrix& R = this->R();
  Matrix I = Matrix::Identity(R.rows(), R.cols());
  // Fast inverse of upper-triangular matrix R using forward-substitution
  Matrix Rinv = R.triangularView<Eigen::Upper>().solve(I);
  // (R' * R)^{-1} = R^{-1} * R^{-1}'
  return Rinv * Rinv.transpose();
}

/* ************************************************************************* */
Vector Gaussian::sigmas() const {
  const Matrix& R = this->R();
  Matrix Rinv = Matrix::Identity(R.rows(), R.cols());
  R.triangularView<Eigen::Upper>().solveInPlace(Rinv);
  return Rinv.rowwise().squaredNorm().cwiseSqrt();
}

/* ************************************************************************* */
Vector Gaussian::whiten(const Vector& v) const {
  return thisR() * v;
}

/* ************************************************************************* */
Vector Gaussian::unwhiten(const Vector& v) const {
  return thisR().triangularView<Eigen::Upper>().solve(v);
}

void Gaussian::unwhitenInPlace(Vector& v) const {
  thisR().triangularView<Eigen::Upper>().solveInPlace(v);
}

void Gaussian::unwhitenInPlace(Eigen::Block<Vector>& v) const {
  thisR().triangularView<Eigen::Upper>().solveInPlace(v);
}

/* ************************************************************************* */
Matrix Gaussian::Whiten(const Matrix& H) const {
  return thisR() * H;
}

/* ************************************************************************* */
void Gaussian::WhitenInPlace(Matrix& H) const {
  H = thisR() * H;
}

/* ************************************************************************* */
void Gaussian::WhitenInPlace(Eigen::Block<Matrix> H) const {
  H = thisR() * H;
}

/* ************************************************************************* */
// General QR, see also special version in Constrained
SharedDiagonal Gaussian::QR(Matrix& Ab) const {

  gttic(Gaussian_noise_model_QR);

  // get size(A) and maxRank
  // TODO: really no rank problems ?
   size_t m = Ab.rows(), n = Ab.cols()-1;
   size_t maxRank = min(m,n);

  // pre-whiten everything (cheaply if possible)
  WhitenInPlace(Ab);

  // Eigen QR - much faster than older householder approach
  inplace_QR(Ab);

  return noiseModel::Unit::Create(maxRank);
}

void Gaussian::WhitenSystem(Eigen::Block<Matrix> Ab) const {
  WhitenInPlace(Ab);
}

void Gaussian::WhitenSystem(vector<Matrix>& A, Vector& b) const {
  for(Matrix& Aj: A) { WhitenInPlace(Aj); }
  whitenInPlace(b);
}

void Gaussian::WhitenSystem(Matrix& A, Vector& b) const {
  WhitenInPlace(A);
  whitenInPlace(b);
}

void Gaussian::WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const {
  WhitenInPlace(A1);
  WhitenInPlace(A2);
  whitenInPlace(b);
}

void Gaussian::WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3, Vector& b) const{
  WhitenInPlace(A1);
  WhitenInPlace(A2);
  WhitenInPlace(A3);
  whitenInPlace(b);
}

Matrix Gaussian::information() const { return R().transpose() * R(); }

/* *******************************************************************************/
double Gaussian::logDetR() const {
  double logDetR =
      R().diagonal().unaryExpr([](double x) { return log(x); }).sum();
  return logDetR;
}

/* *******************************************************************************/
double Gaussian::logDeterminant() const {
  // Since noise models are Gaussian, we can get the logDeterminant easily
  // Sigma = (R'R)^{-1}, det(Sigma) = det((R'R)^{-1}) = det(R'R)^{-1}
  // log det(Sigma) = -log(det(R'R)) = -2*log(det(R))
  // Hence, log det(Sigma)) = -2.0 * logDetR()
  return -2.0 * logDetR();
}

/* *******************************************************************************/
double Gaussian::negLogConstant() const {
  // log(det(Sigma)) = -2.0 * logDetR
  // which gives neg-log = 0.5*n*log(2*pi) + 0.5*(-2.0 * logDetR())
  //     = 0.5*n*log(2*pi) - (0.5*2.0 * logDetR())
  //     = 0.5*n*log(2*pi) - logDetR()
  size_t n = dim();
  constexpr double log2pi = 1.8378770664093454835606594728112;
  // Get -log(1/\sqrt(|2pi Sigma|)) = 0.5*log(|2pi Sigma|)
  return 0.5 * n * log2pi - logDetR();
}

/* ************************************************************************* */
// Diagonal
/* ************************************************************************* */
Diagonal::Diagonal() : Gaussian() {}

/* ************************************************************************* */
Diagonal::Diagonal(const Vector& sigmas)
    : Gaussian(sigmas.size()),
      sigmas_(sigmas),
      invsigmas_(sigmas.array().inverse()),
      precisions_(invsigmas_.array().square()) {
  if ((sigmas.array() < 0).any()) {
    throw invalid_argument(
        "Diagonal noise model: sigma values must be non-negative");
  }
}

/* ************************************************************************* */
Diagonal::shared_ptr Diagonal::Variances(const Vector& variances, bool smart) {
  // check whether all the same entry
  return (smart && (variances.array() == variances(0)).all())
             ? Isotropic::Variance(variances.size(), variances(0), true)
             : shared_ptr(new Diagonal(variances.cwiseSqrt()));
}

/* ************************************************************************* */
Diagonal::shared_ptr Diagonal::Sigmas(const Vector& sigmas, bool smart) {
  if (smart) {
    size_t n = sigmas.size();
    if (n == 0) goto full;

    // look for zeros to make a constraint
    if ((sigmas.array() < 1e-8).any()) {
      return Constrained::MixedSigmas(sigmas);
    }

    // check whether all the same entry
    if ((sigmas.array() == sigmas(0)).all()) {
      return Isotropic::Sigma(n, sigmas(0), true);
    }
  }
full:
  return Diagonal::shared_ptr(new Diagonal(sigmas));
}

/* ************************************************************************* */
Diagonal::shared_ptr Diagonal::Precisions(const Vector& precisions,
                                          bool smart) {
  return Variances(precisions.array().inverse(), smart);
}

/* ************************************************************************* */
void Diagonal::print(const string& name) const {
  gtsam::print(sigmas_, name + "diagonal sigmas ");
}

/* ************************************************************************* */
Vector Diagonal::whiten(const Vector& v) const {
  return v.cwiseProduct(invsigmas_);
}

Vector Diagonal::unwhiten(const Vector& v) const {
  return v.cwiseProduct(sigmas_);
}

void Diagonal::whitenInPlace(Vector& v) const {
  v.array() *= invsigmas_.array();
}

void Diagonal::unwhitenInPlace(Vector& v) const {
  v.array() *= sigmas_.array();
}

Matrix Diagonal::Whiten(const Matrix& H) const {
  return (H.array().colwise() * invsigmas().array()).matrix();
}

void Diagonal::WhitenInPlace(Matrix& H) const {
  H.array().colwise() *= invsigmas().array();
}

void Diagonal::WhitenInPlace(Eigen::Block<Matrix> H) const {
  H.array().colwise() *= invsigmas().array();
}

void Diagonal::whitenInPlace(Eigen::Block<Vector>& v) const {
  v.array() *= invsigmas_.array();
}

void Diagonal::unwhitenInPlace(Eigen::Block<Vector>& v) const {
  v.array() *= sigmas_.array();
}

/* *******************************************************************************/
double Diagonal::logDetR() const {
  return invsigmas_.unaryExpr([](double x) { return log(x); }).sum();
}

/* ************************************************************************* */
// Constrained
/* ************************************************************************* */

namespace internal {
// Keep invsigmas finite for constrained entries while preserving infinite
// precision so downstream information matrices reflect determinism.
static void fix(const Vector& sigmas, Vector& precisions, Vector& invsigmas) {
  static const double kInfinity = std::numeric_limits<double>::infinity();
  for (Vector::Index i = 0; i < sigmas.size(); ++i)
    if (!std::isfinite(1. / sigmas[i])) {
      // Preserve the infinite precision so downstream information matrices
      // reflect deterministic constraints. We still zero invsigmas to avoid
      // scaling constraint rows during whitening.
      precisions[i] = kInfinity;
      invsigmas[i] = 0.0;
    }
}
}

/* ************************************************************************* */
Constrained::Constrained(const Vector& sigmas)
  : Diagonal(sigmas), mu_(Vector::Constant(sigmas.size(), 1000.0)) {
  internal::fix(sigmas, precisions_, invsigmas_);
}

/* ************************************************************************* */
Constrained::Constrained(const Vector& mu, const Vector& sigmas)
  : Diagonal(sigmas), mu_(mu) {
  internal::fix(sigmas, precisions_, invsigmas_);
}

/* ************************************************************************* */
Constrained::shared_ptr Constrained::MixedSigmas(const Vector& mu,
    const Vector& sigmas) {
  return shared_ptr(new Constrained(mu, sigmas));
}

/* ************************************************************************* */
bool Constrained::constrained(size_t i) const {
  // TODO why not just check sigmas_[i]==0.0 ?
  return !std::isfinite(1./sigmas_[i]);
}

/* ************************************************************************* */
void Constrained::print(const std::string& name) const {
  gtsam::print(sigmas_, name + "constrained sigmas ");
  gtsam::print(mu_, name + "constrained mu ");
}

/* ************************************************************************* */
Vector Constrained::whiten(const Vector& v) const {
  // If sigmas[i] is not 0 then divide v[i] by sigmas[i], as usually done in
  // other normal Gaussian noise model. Otherwise, sigmas[i] = 0 indicating
  // a hard constraint, we don't do anything.
  const Vector& a = v;
  const Vector& b = sigmas_;
  size_t n = a.size();
  assert (b.size()==a.size());
  Vector c(n);
  for( size_t i = 0; i < n; i++ ) {
    const double& ai = a(i), bi = b(i);
    c(i) = (bi==0.0) ? ai : ai/bi; // NOTE: not ediv_()
  }
  return c;
}

void Constrained::whitenInPlace(Vector& v) const {
  const size_t n = v.size();
  for (size_t i = 0; i < n; ++i) {
    const double si = sigmas_(i);
    if (si != 0.0) {
      v(i) /= si;
    }
  }
}

void Constrained::whitenInPlace(Eigen::Block<Vector>& v) const {
  const DenseIndex n = v.rows();
  for (DenseIndex i = 0; i < n; ++i) {
    const double si = sigmas_(static_cast<size_t>(i));
    if (si != 0.0) {
      v(i, 0) /= si;
    }
  }
}

/* ************************************************************************* */
Constrained::shared_ptr Constrained::MixedSigmas(const Vector& sigmas) {
  return MixedSigmas(Vector::Constant(sigmas.size(), 1000.0), sigmas);
}

Constrained::shared_ptr Constrained::MixedSigmas(double m,
                                                 const Vector& sigmas) {
  return MixedSigmas(Vector::Constant(sigmas.size(), m), sigmas);
}

Constrained::shared_ptr Constrained::MixedVariances(const Vector& mu,
                                                    const Vector& variances) {
  return shared_ptr(new Constrained(mu, variances.cwiseSqrt()));
}
Constrained::shared_ptr Constrained::MixedVariances(const Vector& variances) {
  return shared_ptr(new Constrained(variances.cwiseSqrt()));
}

Constrained::shared_ptr Constrained::MixedPrecisions(const Vector& mu,
                                                     const Vector& precisions) {
  return MixedVariances(mu, precisions.array().inverse());
}
Constrained::shared_ptr Constrained::MixedPrecisions(const Vector& precisions) {
  return MixedVariances(precisions.array().inverse());
}

/* ************************************************************************* */
double Constrained::squaredMahalanobisDistance(const Vector& v) const {
  Vector w = Diagonal::whiten(v); // get noisemodel for constrained elements
  for (size_t i=0; i<dim_; ++i)  // add mu weights on constrained variables
    if (constrained(i)) // whiten makes constrained variables zero
      w[i] = v[i] * sqrt(mu_[i]); // TODO: may want to store sqrt rather than rebuild
  return w.dot(w);
}

/* ************************************************************************* */
Matrix Constrained::Whiten(const Matrix& H) const {
  Matrix A = H;
  for (DenseIndex i=0; i<(DenseIndex)dim_; ++i)
    if (!constrained(i)) // if constrained, leave row of A as is
      A.row(i) *= invsigmas_(i);
  return A;
}

/* ************************************************************************* */
void Constrained::WhitenInPlace(Matrix& H) const {
  for (DenseIndex i=0; i<(DenseIndex)dim_; ++i)
    if (!constrained(i)) // if constrained, leave row of H as is
      H.row(i) *= invsigmas_(i);
}

/* ************************************************************************* */
void Constrained::WhitenInPlace(Eigen::Block<Matrix> H) const {
  for (DenseIndex i=0; i<(DenseIndex)dim_; ++i)
    if (!constrained(i)) // if constrained, leave row of H as is
      H.row(i) *= invsigmas_(i);
}

/* ************************************************************************* */
Matrix Constrained::informationFromA(const Matrix& A) const {
  const double kZeroTol = 1e-12;
  const double kInfinity = std::numeric_limits<double>::infinity();
  Matrix info = Matrix::Zero(A.cols(), A.cols());
  assert(static_cast<DenseIndex>(precisions_.size()) == A.rows());
  // Accumulate row-wise contributions so constrained rows can mark infinite entries.
  for (DenseIndex row = 0; row < A.rows(); ++row) {
    const double precision = precisions_(row);
    if (precision == 0.0) {
      continue;
    }
    const auto a = A.row(row);
    if (std::isinf(precision)) {
      // Constrained rows force infinite information wherever they have support.
      for (DenseIndex i = 0; i < a.cols(); ++i) {
        if (std::abs(a(i)) <= kZeroTol) {
          continue;
        }
        for (DenseIndex j = 0; j < a.cols(); ++j) {
          if (std::abs(a(j)) <= kZeroTol) {
            continue;
          }
          info(i, j) = kInfinity;
        }
      }
    } else {
      // Finite precisions reduce to the standard weighted outer product.
      info.noalias() += precision * a.transpose() * a;
    }
  }
  return info;
}

/* ************************************************************************* */
Constrained::shared_ptr Constrained::unit() const {
  Vector sigmas = Vector::Ones(dim());
  for (size_t i=0; i<dim(); ++i)
    if (constrained(i))
      sigmas(i) = 0.0;
  return MixedSigmas(mu_, sigmas);
}

/* ************************************************************************* */
// One constrained square-root implementation serves fronts of every size.
SharedDiagonal Constrained::QR(Matrix& Ab) const {
  return internal::constrainedQR(Ab, sigmas_, mu_);
}

/* ************************************************************************* */
// Isotropic
/* ************************************************************************* */
Isotropic::shared_ptr Isotropic::Sigma(size_t dim, double sigma, bool smart)  {
  if (sigma < 0)
    throw invalid_argument("Isotropic::Sigma: sigma value must be non-negative");
  if (smart && std::abs(sigma-1.0)<1e-9) return Unit::Create(dim);
  return shared_ptr(new Isotropic(dim, sigma));
}

/* ************************************************************************* */
Isotropic::shared_ptr Isotropic::Variance(size_t dim, double variance, bool smart)  {
  if (variance < 0)
    throw invalid_argument("Isotropic::Variance: variance must be non-negative");
  if (smart && std::abs(variance-1.0)<1e-9) return Unit::Create(dim);
  return shared_ptr(new Isotropic(dim, sqrt(variance)));
}

/* ************************************************************************* */
void Isotropic::print(const string& name) const {
  cout << "isotropic dim=" << dim() << " sigma=" << sigma_ << endl;
}

/* ************************************************************************* */
double Isotropic::squaredMahalanobisDistance(const Vector& v) const {
  return v.dot(v) * invsigma_ * invsigma_;
}

/* ************************************************************************* */
Vector Isotropic::whiten(const Vector& v) const {
  return v * invsigma_;
}

/* ************************************************************************* */
Vector Isotropic::unwhiten(const Vector& v) const {
  return v * sigma_;
}

/* ************************************************************************* */
Matrix Isotropic::Whiten(const Matrix& H) const {
  return invsigma_ * H;
}

/* ************************************************************************* */
void Isotropic::WhitenInPlace(Matrix& H) const {
  H *= invsigma_;
}

/* ************************************************************************* */
void Isotropic::whitenInPlace(Vector& v) const {
  v *= invsigma_;
}

/* ************************************************************************* */
void Isotropic::WhitenInPlace(Eigen::Block<Matrix> H) const {
  H *= invsigma_;
}

/* ************************************************************************* */
void Isotropic::unwhitenInPlace(Vector& v) const {
  v *= sigma_;
}

/* ************************************************************************* */
void Isotropic::unwhitenInPlace(Eigen::Block<Vector>& v) const {
  v *= sigma_;
}

/* *******************************************************************************/
double Isotropic::logDetR() const { return log(invsigma_) * dim(); }

/* ************************************************************************* */
// Unit
/* ************************************************************************* */
void Unit::print(const std::string& name) const {
  cout << name << "unit (" << dim_ << ") " << endl;
}

/* ************************************************************************* */
double Unit::squaredMahalanobisDistance(const Vector& v) const {
  return v.dot(v);
}

/* *******************************************************************************/
double Unit::logDetR() const { return 0.0; }

/* ************************************************************************* */
// Robust
/* ************************************************************************* */

size_t Robust::checkedDimension(const NoiseModel::shared_ptr& noise) {
  if (!noise) throw std::invalid_argument("Robust requires a noise model.");
  if (noise->isConstrained()) {
    // Diagonal::Sigmas can select Constrained for small positive sigmas.
    const auto* constrained = dynamic_cast<const Constrained*>(noise.get());
    if (!constrained) {
      throw std::invalid_argument(
          "Robust cannot identify hard rows in this constrained noise model.");
    }
    for (size_t i = 0; i < noise->dim(); ++i) {
      if (constrained->constrained(i)) {
        throw std::invalid_argument(
            "Robust cannot wrap hard constraints. Use separate factors "
            "for hard constraints and robust measurements.");
      }
    }
  }
  return noise->dim();
}

void Robust::print(const std::string& name) const {
  robust_->print(name);
  noise_->print(name);
}

bool Robust::equals(const Base& expected, double tol) const {
  const Robust* p = dynamic_cast<const Robust*> (&expected);
  if (p == nullptr) return false;
  return noise_->equals(*p->noise_,tol) && robust_->equals(*p->robust_,tol);
}

double Robust::loss(const Vector& v) const {
  if (robust_->reweightScheme() == RobustModel::Block) {
    return Base::loss(v);
  }
  const Vector whitened = noise_->whiten(v);
  double result = 0.0;
  // Linearization reweights the right-hand side -v. Match that convention
  // here so asymmetric losses agree with the existing linearized gradient.
  for (Eigen::Index i = 0; i < whitened.size(); ++i) {
    result += robust_->loss(-whitened[i]);
  }
  return result;
}

void Robust::WhitenSystem(Vector& b) const {
  noise_->whitenInPlace(b);
  robust_->reweight(b);
}

void Robust::WhitenSystem(Eigen::Block<Matrix> Ab) const {
  // Robust weights depend on the signed RHS in whitened units.
  noise_->WhitenSystem(Ab);
  robust_->reweight(Ab);
}

void Robust::WhitenSystem(vector<Matrix>& A, Vector& b) const {
  noise_->WhitenSystem(A,b);
  robust_->reweight(A,b);
}

void Robust::WhitenSystem(Matrix& A, Vector& b) const {
  noise_->WhitenSystem(A,b);
  robust_->reweight(A,b);
}

void Robust::WhitenSystem(Matrix& A1, Matrix& A2, Vector& b) const {
  noise_->WhitenSystem(A1,A2,b);
  robust_->reweight(A1,A2,b);
}

void Robust::WhitenSystem(Matrix& A1, Matrix& A2, Matrix& A3, Vector& b) const{
  noise_->WhitenSystem(A1,A2,A3,b);
  robust_->reweight(A1,A2,A3,b);
}

Vector Robust::unweightedWhiten(const Vector& v) const {
  return noise_->unweightedWhiten(v);
}
double Robust::weight(const Vector& v) const {
  return robust_->weight(noise_->whiten(v).norm());
}

Robust::shared_ptr Robust::Create(
const RobustModel::shared_ptr &robust, const NoiseModel::shared_ptr noise){
  return shared_ptr(new Robust(robust,noise));
}

/* ************************************************************************* */
}  // namespace noiseModel
} // gtsam

/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file   Similarity3.cpp
 * @brief  Implementation of Similarity3 transform
 * @author Paul Drews
 * @author John Lambert
 */

#include <gtsam/base/Manifold.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Similarity3.h>
#include <gtsam/slam/KarcherMeanFactor-inl.h>

namespace gtsam {

namespace internal {
/// Subtract centroids from point pairs.
static Point3Pairs subtractCentroids(const Point3Pairs &abPointPairs,
                                    const Point3Pair &centroids) {
  Point3Pairs d_abPointPairs;
  for (const auto& [a, b] : abPointPairs) {
    Point3 da = a - centroids.first;
    Point3 db = b - centroids.second;
    d_abPointPairs.emplace_back(da, db);
  }
  return d_abPointPairs;
}

/// Form inner products x and y and calculate scale.
// We force the scale to be a non-negative quantity
// (see Section 10.1 of https://ethaneade.com/lie_groups.pdf)
static double calculateScale(const Point3Pairs &d_abPointPairs,
                             const Rot3 &aRb) {
  double x = 0, y = 0;
  for (const auto& [da, db] : d_abPointPairs) {
    const Vector3 da_prime = aRb * db;
    y += da.transpose() * da_prime;
    x += da_prime.transpose() * da_prime;
  }
  const double s = std::fabs(y / x);
  return s;
}

/// Form outer product H.
static Matrix3 calculateH(const Point3Pairs &d_abPointPairs) {
  Matrix3 H = Z_3x3;
  for (const auto& [da, db] : d_abPointPairs) {
    H += da * db.transpose();
  }
  return H;
}

/// This method estimates the similarity transform from differences point pairs,
// given a known or estimated rotation and point centroids.
static Similarity3 align(const Point3Pairs &d_abPointPairs, const Rot3 &aRb,
                         const Point3Pair &centroids) {
  const double s = calculateScale(d_abPointPairs, aRb);
  // dividing aTb by s is required because the registration cost function
  // minimizes ||a - sRb - t||, whereas Sim(3) computes s(Rb + t)
  const Point3 aTb = (centroids.first - s * (aRb * centroids.second)) / s;
  return Similarity3(aRb, aTb, s);
}

/// This method estimates the similarity transform from point pairs, given a known or estimated rotation.
// Refer to: http://www5.informatik.uni-erlangen.de/Forschung/Publikationen/2005/Zinsser05-PSR.pdf Chapter 3
static Similarity3 alignGivenR(const Point3Pairs &abPointPairs,
                               const Rot3 &aRb) {
  auto centroids = means(abPointPairs);
  auto d_abPointPairs = internal::subtractCentroids(abPointPairs, centroids);
  return align(d_abPointPairs, aRb, centroids);
}
}  // namespace internal

Similarity3::Similarity3() :
    t_(0,0,0), s_(1) {
}

Similarity3::Similarity3(double s) :
    t_(0,0,0), s_(s) {
}

Similarity3::Similarity3(const Rot3& R, const Point3& t, double s) :
    R_(R), t_(t), s_(s) {
}

Similarity3::Similarity3(const Matrix3& R, const Vector3& t, double s) :
    R_(R), t_(t), s_(s) {
}

Similarity3::Similarity3(const Matrix4& T) :
    R_(T.topLeftCorner<3, 3>()), t_(T.topRightCorner<3, 1>()), s_(1.0 / T(3, 3)) {
}

bool Similarity3::equals(const Similarity3& other, double tol) const {
  return R_.equals(other.R_, tol) && traits<Point3>::Equals(t_, other.t_, tol)
      && s_ < (other.s_ + tol) && s_ > (other.s_ - tol);
}

bool Similarity3::operator==(const Similarity3& other) const {
  return R_.matrix() == other.R_.matrix() && t_ == other.t_ && s_ == other.s_;
}

void Similarity3::print(const std::string& s) const {
  std::cout << std::endl;
  std::cout << s;
  rotation().print("\nR:\n");
  std::cout << "t: " << translation().transpose() << " s: " << scale() << std::endl;
}

Rot3 Similarity3::rotation(OptionalJacobian<3, 7> Hself) const { 
  if (Hself) {
    Hself->setZero();
    Hself->block<3, 3>(0, 0) = I_3x3;
  }
  return R_;
}

Point3 Similarity3::translation(OptionalJacobian<3, 7> Hself) const {
  if (Hself) {
    *Hself << Z_3x3, rotation().matrix(), -t_; 
  }
  return t_;
}

double Similarity3::scale(OptionalJacobian<1, 7> Hself) const {
  if (Hself) {
    Hself->setZero();
    (*Hself)(0, 6) = s_; 
  }
  return s_;
}

Similarity3 Similarity3::Identity() {
  return Similarity3();
}
Similarity3 Similarity3::operator*(const Similarity3& S) const {
  return Similarity3(R_ * S.R_, ((1.0 / S.s_) * t_) + R_ * S.t_, s_ * S.s_);
}

Similarity3 Similarity3::inverse() const {
  const Rot3 Rt = R_.inverse();
  const Point3 sRt = Rt * (-s_ * t_);
  return Similarity3(Rt, sRt, 1.0 / s_);
}

Point3 Similarity3::transformFrom(const Point3& p, //
    OptionalJacobian<3, 7> H1, OptionalJacobian<3, 3> H2) const {
  const Point3 q = R_ * p + t_;
  if (H1) {
    // For this derivative, see LieGroups.pdf
    const Matrix3 sR = s_ * R_.matrix();
    const Matrix3 DR = sR * skewSymmetric(-p.x(), -p.y(), -p.z());
    *H1 << DR, sR, sR * p;
  }
  if (H2)
    *H2 = s_ * R_.matrix(); // just 3*3 sub-block of matrix()
  return s_ * q;
}

Pose3 Similarity3::transformFrom(const Pose3& bTi, 
  OptionalJacobian<6, 7> Hself, OptionalJacobian<6, 6> H_bTi) const {
  const Rot3& bRi = bTi.rotation();
  const Point3& bti = bTi.translation();
  if (!Hself && !H_bTi) {
    return Pose3(R_ * bRi, transformFrom(bti));
  }

  const Rot3 R = R_ * bRi;

  // Delegate the translation jacobians to the point3 transformFrom.
  Matrix37 Dt_dsim;
  Matrix3 Dt_dp;
  const Point3 t = transformFrom(bti, Hself ? &Dt_dsim : nullptr, H_bTi ? &Dt_dp : nullptr);

  if (Hself) {
    Hself->setZero();
    Hself->block<3, 3>(0, 0) = bRi.transpose(); // DR_dsimR
    // Chain D_result_t (ie R.T) * D_t_sim (3x7).
    Hself->block<3, 7>(3, 0) = R.transpose() * Dt_dsim;
  }

  if (H_bTi) {
    H_bTi->setIdentity();
    // DR_dTR = I_3x3
    // Chain D_result_t (ie R.T) * D_t_p (ie s * R_) * D_p_bTi (ie [Z_3x3, bRi])
    // bRi.T * R_.T * s * R * bRi => s * I_3x3
    H_bTi->block<3, 3>(3, 3) *= s_;
  }
  return Pose3(R, t);
}

Point3 Similarity3::operator*(const Point3& p) const {
  return transformFrom(p);
}

Similarity3 Similarity3::Align(const Point3Pairs &abPointPairs) {
  // Refer to Chapter 3 of
  // http://www5.informatik.uni-erlangen.de/Forschung/Publikationen/2005/Zinsser05-PSR.pdf
  if (abPointPairs.size() < 3)
    throw std::runtime_error("input should have at least 3 pairs of points");
  auto centroids = means(abPointPairs);
  auto d_abPointPairs = internal::subtractCentroids(abPointPairs, centroids);
  Matrix3 H = internal::calculateH(d_abPointPairs);
  // ClosestTo finds rotation matrix closest to H in Frobenius sense
  Rot3 aRb = Rot3::ClosestTo(H);
  return internal::align(d_abPointPairs, aRb, centroids);
}

Similarity3 Similarity3::Align(const Pose3Pairs &abPosePairs) {
  const size_t n = abPosePairs.size();
  if (n < 2)
    throw std::runtime_error("input should have at least 2 pairs of poses");

  // calculate rotation
  std::vector<Rot3> rotations;
  Point3Pairs abPointPairs;
  rotations.reserve(n);
  abPointPairs.reserve(n);
  // Below denotes the pose of the i'th object/camera/etc in frame "a" or frame "b"
  Pose3 aTi, bTi;
  for (const auto &[aTi, bTi] : abPosePairs) {
    const Rot3 aRb = aTi.rotation().compose(bTi.rotation().inverse());
    rotations.emplace_back(aRb);
    abPointPairs.emplace_back(aTi.translation(), bTi.translation());
  }
  const Rot3 aRb_estimate = FindKarcherMean<Rot3>(rotations);

  return internal::alignGivenR(abPointPairs, aRb_estimate);
}

Matrix4 Similarity3::Hat(const Vector7 &xi) {
  // http://www.ethaneade.org/latex2html/lie/node29.html
  const auto w = xi.head<3>();
  const auto u = xi.segment<3>(3);
  const double lambda = xi[6];
  Matrix4 W;
  W << skewSymmetric(w), u, 0, 0, 0, -lambda;
  return W;
}

Vector7 Similarity3::Vee(const Matrix4 &Xi) {
  Vector7 xi;
  xi.head<3>() = Rot3::Vee(Xi.topLeftCorner<3, 3>());
  xi.segment<3>(3) = Xi.topRightCorner<3, 1>();
  xi[6] = -Xi(3, 3);
  return xi;
}

Matrix7 Similarity3::AdjointMap() const {
  // http://www.ethaneade.org/latex2html/lie/node30.html
  const Matrix3 R = R_.matrix();
  const Vector3 t = t_;
  const Matrix3 A = s_ * skewSymmetric(t) * R;
  Matrix7 adj;
  adj << R, Z_3x3, Matrix31::Zero(), // 3*7
  A, s_ * R, -s_ * t, // 3*7
  Matrix16::Zero(), 1; // 1*7
  return adj;
}

Matrix7 Similarity3::adjointMap(const Vector7& xi) {
  const Vector3 w = xi.head<3>();
  const Vector3 u = xi.segment<3>(3);
  const double lambda = xi(6);

  Matrix7 adj = Matrix7::Zero();
  const Matrix3 W = skewSymmetric(w);
  adj.block<3, 3>(0, 0) = W;
  adj.block<3, 3>(3, 0) = skewSymmetric(u);
  adj.block<3, 3>(3, 3) = W + lambda * I_3x3;
  adj.block<3, 1>(3, 6) = -u;
  return adj;
}

namespace {
// Functor that implements the Similarity3 V(ω, λ) kernel and its derivatives:
// See http://www.ethaneade.org/latex2html/lie/node29.html and doc/Jacobians.md
struct LocalV : public so3::DexpFunctor {
  double lambda;  ///< scale log parameter
  double inverseNorm2{0};  // 1/(λ²+θ²), or zero when both are tiny
  double alpha{0}, beta{0}, mu{0}, nu{0};
  double P{0}, Q{0}, R{0};

  explicit LocalV(const Vector3& omega, double lambda,
                  double nearZeroThresholdSq, double nearPiThresholdSq)
      : so3::DexpFunctor(omega, nearZeroThresholdSq, nearPiThresholdSq),
        lambda(lambda) {
    compute_();
  }

  explicit LocalV(const Vector3& omega, double lambda)
      : so3::DexpFunctor(omega), lambda(lambda) {
    compute_();
  }

  void compute_() {
    // P, beta, mu, and nu are the series Σⱼ (-λ)ʲ/(j+k)! for k = 1, 2, 3, 4.
    // Each one equals 1/k! - λ * (the next one). Near zero, sum the last series
    // and recur backwards, because dividing by a small λ amplifies roundoff.
    const double lambda2 = lambda * lambda;
    if (lambda2 > 1e-6) {
      const double inverse = 1.0 / lambda;
      P = -std::expm1(-lambda) * inverse;
      beta = (1.0 - P) * inverse;
      mu = (0.5 - beta) * inverse;
      nu = (1.0 / 6.0 - mu) * inverse;
    } else {
      nu = 1.0 / 24.0 - lambda / 120.0 + lambda2 / 720.0 -
           lambda2 * lambda / 5040.0;
      mu = 1.0 / 6.0 - lambda * nu;
      beta = 0.5 - lambda * mu;
      P = 1.0 - lambda * beta;
    }

    // Below the threshold, the two sides of each blend differ by under 1e-13.
    const double norm2 = lambda2 + theta2;
    inverseNorm2 = norm2 > 1e-12 ? 1.0 / norm2 : 0.0;
    alpha = lambda2 * inverseNorm2;

    const double one_minus_alpha = 1.0 - alpha;
    const double C_value = C();
    Q = alpha * beta + one_minus_alpha * (B - lambda * C_value);
    R = alpha * mu + one_minus_alpha * (C_value - lambda * E());
  }

  Matrix3 V() const { return P * I_3x3 + Q * W + R * WW; }

  // Kernel for V, with radial derivatives to differentiate with respect to ω.
  so3::Kernel kernel() const {
    const double dalpha = -2.0 * alpha * inverseNorm2;
    const double C_value = C(), dC_value = dC();
    const double dQ = (beta - (B - lambda * C_value)) * dalpha +
                      (1.0 - alpha) * (dB() - lambda * dC_value);
    const double dR = (mu - (C_value - lambda * E())) * dalpha +
                      (1.0 - alpha) * (dC_value - lambda * dE());
    return so3::Kernel{this, P, Q, R, dQ, dR};
  }

  // Kernel for ∂V/∂λ, the partial derivatives of P, Q, and R.
  so3::Kernel lambdaKernel() const {
    const double dalpha = 2.0 * lambda * (1.0 - alpha) * inverseNorm2;
    const double C_value = C(), E_value = E();
    const double dP = beta - P;
    const double dQ = (beta - (B - lambda * C_value)) * dalpha +
                      alpha * (2.0 * mu - beta) - (1.0 - alpha) * C_value;
    const double dR = (mu - (C_value - lambda * E_value)) * dalpha +
                      alpha * (3.0 * nu - mu) - (1.0 - alpha) * E_value;
    return so3::Kernel{this, dP, dQ, dR, 0.0, 0.0};
  }
};
}  // namespace

Vector7 Similarity3::Logmap(const Similarity3& s, OptionalJacobian<7, 7> Hs) {
  // To get the logmap, calculate w and lambda, then solve for u as shown by Ethan at
  // www.ethaneade.org/latex2html/lie/node29.html
  const Vector3 w = Rot3::Logmap(s.R_);
  const double lambda = log(s.s_);
  const LocalV local(w, lambda);
  const Matrix3 Vinv = local.V().inverse();
  const Vector3 u = Vinv * s.t_;

  if (Hs) {
    // Blockwise inverse of the lower-triangular Jacobian in Expmap below.
    const Matrix3 Jr_inv = local.InvJacobian().right();
    Matrix3 t_H_w;
    local.kernel().applyLeft(u, t_H_w);
    const Vector3 t_H_lambda = local.lambdaKernel().applyLeft(u);
    *Hs << Jr_inv, Z_3x3, Matrix31::Zero(),  //
        -Vinv * t_H_w * Jr_inv, Vinv * s.R_.matrix(), -Vinv * t_H_lambda - u,
        Matrix16::Zero(), 1.0;
  }

  Vector7 result;
  result << w, u, lambda;
  return result;
}

Similarity3 Similarity3::Expmap(const Vector7& v, OptionalJacobian<7, 7> Hv) {
  const Vector3 w = v.head<3>(), u = v.segment<3>(3);
  const double lambda = v[6];
  const LocalV local(w, lambda);
  const Matrix3 V = local.V();
#ifdef GTSAM_USE_QUATERNIONS
  const Rot3 R = Rot3::Expmap(w);
#else
  const Rot3 R(local.expmap());
#endif
  const Point3 t = V * u;

  if (Hv) {
    // Right Jacobian, see doc/Jacobians.md. The translation in inv(S) * dS is
    // R' * (dt + t * dλ), where the last term comes from the 1/s matrix entry.
    const Matrix3 Rt = R.transpose();
    Matrix3 t_H_w;
    local.kernel().applyLeft(u, t_H_w);
    const Vector3 t_H_lambda = local.lambdaKernel().applyLeft(u);
    *Hv << local.rightJacobian(), Z_3x3, Matrix31::Zero(),  //
        Rt * t_H_w, Rt * V, Rt * (t_H_lambda + t),          //
        Matrix16::Zero(), 1.0;
  }

  return Similarity3(R, t, exp(lambda));
}

std::ostream &operator<<(std::ostream &os, const Similarity3& p) {
  os << "[" << p.rotation().xyz().transpose() << " "
      << p.translation().transpose() << " " << p.scale() << "]\';";
  return os;
}

Matrix4 Similarity3::matrix() const {
  Matrix4 T;
  T.topRows<3>() << R_.matrix(), t_;
  T.bottomRows<1>() << 0, 0, 0, 1.0 / s_;
  return T;
}




} // namespace gtsam

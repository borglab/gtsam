/* ----------------------------------------------------------------------------
 * @file WnoaInterpolator-inl.h
 *
 * Note: References to (Barfoot 2024) refer to the following textbook:
 * Barfoot, Timothy D. State estimation for robotics. Cambridge University
 * Press, 2024.
 * -------------------------------------------------------------------------- */

#pragma once

#include "WnoaInterpolator.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
    /** Assign a fixed-size block so Eigen uses compile-time extents. Avoids GCC -Werror=
        array bounds false positives in the SSE vectorizer when a fixed-size source is assigned
        to a dynamic destination
    */
    template <typename DstType, typename SrcType>
    void assignBlock(const SrcType& src, DstType* dst) {
        constexpr int R = SrcType::RowsAtCompileTime;
        constexpr int C = SrcType::ColsAtCompileTime;
        if constexpr (R != Eigen::Dynamic && C != Eigen::Dynamic) {
            dst->resize(R, C);
            dst->template block<R, C>(0, 0) = src;
        } else {
            *dst = src;
        }
    }
}

namespace gtsam {

// ---- Constructors ----
template <typename PoseType>
Interpolator<PoseType>::Interpolator(
    const VectorN& q_psd_diag,
    std::function<Matrix(double dt)> transitionFunction,
    std::function<Matrix(double dt, const VectorN& q_psd_diag)>
        covarianceFunction,
    std::function<Matrix(double dt, const VectorN& q_psd_diag)>

        inverseCovarianceFunction,
    std::function<Matrix(const std::pair<PoseType, VelocityType>&,
                         const std::pair<PoseType, VelocityType>&, double)>
        computeJacobianPrev,
    std::function<Matrix(const std::pair<PoseType, VelocityType>&,
                         const std::pair<PoseType, VelocityType>&, double)>
        computeJacobianNext,
    bool exactJacobians)
    : q_psd_diag_(q_psd_diag),
      exactJacobians_(exactJacobians),
      transitionFunction_(transitionFunction),
      covarianceFunction_(covarianceFunction),
      inverseCovarianceFunction_(inverseCovarianceFunction),
      computeJacobianPrev_(computeJacobianPrev),
      computeJacobianNext_(computeJacobianNext) {}

template <typename PoseType>
Interpolator<PoseType>::Interpolator(const VectorN& q_psd_diag,
                                     bool exactJacobians)
    : Interpolator(q_psd_diag, WnoaMotionFactor<PoseType>::TransitionFunction,
                   WnoaMotionFactor<PoseType>::BuildWnoaCovariance,
                   WnoaMotionFactor<PoseType>::BuildInverseWnoaCovariance,
                   WnoaMotionFactor<PoseType>::ComputeJacobianPrev,
                   WnoaMotionFactor<PoseType>::ComputeJacobianNext,
                   exactJacobians) {}

// ---- Member Functions ----
template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::interpolatePoseAndVelocity(
    const std::optional<TimestampedPoseVel>& tPoseVel_k,
    const std::optional<TimestampedPoseVel>& tPoseVel_kp1, double t_tau,
    OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut,
    const std::shared_ptr<const LambdaPsiMats>& LambdaPsiPreComp,
    const std::shared_ptr<const LocalStateVecs>& localStateVecsPreComp,
    const std::shared_ptr<const StateJacobians>& stateJacobiansPreComp) const {
  if (!tPoseVel_k && !tPoseVel_kp1) {
    throw std::invalid_argument("Interpolation requires at least one state");
  }
  // second point not defined, extrap from first
  if (!tPoseVel_kp1.has_value()) {
    const auto& [poseVel, t] = tPoseVel_k.value();
    double t_diff = t_tau - t;
    return extrapolatePoseAndVelocity(poseVel, t_diff, H,
                                      mainSolveMarginalMatrix, covarianceOut);
  }
  // first point not defined, extrapolated from second
  if (!tPoseVel_k.has_value()) {
    const auto& [poseVel, t] = tPoseVel_kp1.value();
    double t_diff = t_tau - t;
    return extrapolatePoseAndVelocity(poseVel, t_diff, H,
                                      mainSolveMarginalMatrix, covarianceOut);
  }

  // extract both values
  const auto& [poseVel_k, t_k] = tPoseVel_k.value();
  const auto& [poseVel_kp1, t_kp1] = tPoseVel_kp1.value();
  // interpolate
  if (t_tau == t_k) {
    // t_tau equal to left boundary time
    return interpolateBoundaryLeft(poseVel_k, H, mainSolveMarginalMatrix,
                                   covarianceOut);

  } else if (t_tau == t_kp1) {
    // t_tau equal to right boundary time
    return interpolateBoundaryRight(poseVel_kp1, H, mainSolveMarginalMatrix,
                                    covarianceOut);

  } else if (t_tau < t_k) {
    // Extrapolation from left boundary
    double t_diff = t_tau - t_k;
    return extrapolatePoseAndVelocity(poseVel_k, t_diff, H,
                                      mainSolveMarginalMatrix, covarianceOut);
  } else if (t_tau > t_kp1) {
    // Extrapolation from right boundary
    double t_diff = t_tau - t_kp1;
    return extrapolatePoseAndVelocity(poseVel_kp1, t_diff, H,
                                      mainSolveMarginalMatrix, covarianceOut);
  } else {
    // only remaining case is that t_tau is within border states
    // call protected overload of interpolate function
    return interpolatePoseAndVelocity_(
        tPoseVel_k.value(), tPoseVel_kp1.value(), t_tau, H,
        mainSolveMarginalMatrix, covarianceOut, LambdaPsiPreComp,
        localStateVecsPreComp, stateJacobiansPreComp);
  }
}

template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::interpolateBoundaryLeft(
    const PoseVelocity<PoseType>& poseVel_k, OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut) const {
  if (H) {
    // dTtau_dTk
    (*H)[0] = MatrixN::Identity();
    // dTtau_dvarpik
    (*H)[1] = MatrixN::Zero();
    // dTtau_dTkp1
    (*H)[2] = MatrixN::Zero();
    // dTtau_dvarpikp1
    (*H)[3] = MatrixN::Zero();
    // dvarpitau_dTk
    (*H)[4] = MatrixN::Zero();
    // dvarpitau_dvarpik
    (*H)[5] = MatrixN::Identity();
    // dvarpitau_dTkp1
    (*H)[6] = MatrixN::Zero();
    // dvarpitau_dvarpikp1
    (*H)[7] = MatrixN::Zero();
  }
  if (covarianceOut && mainSolveMarginalMatrix) {
    // if t_tau == t_k, then the covariance is the same as that of Tvarpi_k
    *covarianceOut = mainSolveMarginalMatrix->topLeftCorner(dim * 2, dim * 2);
  }
  return poseVel_k;
}

template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::interpolateBoundaryRight(
    const PoseVelocity<PoseType>& poseVel_kp1, OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut) const {
  if (H) {
    (*H)[0] = MatrixN::Zero();      // dTtau_dTk
    (*H)[1] = MatrixN::Zero();      // dTtau_dvarpik
    (*H)[2] = MatrixN::Identity();  // dTtau_dTkp1
    (*H)[3] = MatrixN::Zero();      // dTtau_dvarpikp1
    (*H)[4] = MatrixN::Zero();      // dvarpitau_dTk
    (*H)[5] = MatrixN::Zero();      // dvarpitau_dvarpik
    (*H)[6] = MatrixN::Zero();      // dvarpitau_dTkp1
    (*H)[7] = MatrixN::Identity();  // dvarpitau_dvarpikp1
  }
  if (covarianceOut && mainSolveMarginalMatrix) {
    // if t_tau == t_kp1, then the covariance is the same as that of Tvarpi_kp1
    *covarianceOut =
        mainSolveMarginalMatrix->bottomRightCorner(dim * 2, dim * 2);
  }
  return poseVel_kp1;
}

template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::extrapolatePoseAndVelocity(
    const PoseVelocity<PoseType>& poseVel_ex, double t_diff,
    OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut) const {
  // follows (11.5) in (Barfoot 2024)
  const auto& [T_ex, varpi_ex] = poseVel_ex;
  // Define local state vector at time k, in the Lie algebra of Pose at time k
  Vector2N gamma_k;
  gamma_k.topRows(dim).setZero();
  gamma_k.bottomRows(dim) = varpi_ex;
  // Extrapolate pose and velocity to time tau, using WNOA extrapolation
  // equations
  const Matrix2N Psi = transitionFunction_(t_diff);
  auto gamma_ex = Psi * gamma_k;
  // Map back to manifold
  const bool computeCovariance = mainSolveMarginalMatrix && covarianceOut;
  MatrixN right_jac, dTtau_dTex;
  const VectorN xi = gamma_ex.topRows(dim);
  const PoseType T_tau = traits<PoseType>::Compose(
      T_ex,
      traits<PoseType>::Expmap(xi, computeCovariance ? &right_jac : nullptr),
      computeCovariance ? &dTtau_dTex : nullptr);
  auto varpi_tau = gamma_ex.bottomRows(dim);
  const PoseVel poseVel_tau{T_tau, varpi_tau};

  // compute covariance of the extrapolated pose and velocity
  // assume that mainSolveMarginalMatrix corresponds to the covariance of
  // Tvarpi_extrapolate_point
  if (computeCovariance) {
    assert(mainSolveMarginalMatrix->rows() == 2 * dim &&
           mainSolveMarginalMatrix->cols() == 2 * dim);
    // Transport the border covariance with the Jacobian of the extrapolation
    // above. For vector spaces this is Psi, as in (11.5) in (Barfoot 2024).
    Matrix2N J;
    J.template topLeftCorner<dim, dim>() = dTtau_dTex;
    J.template topRightCorner<dim, dim>() =
        right_jac * Psi.template topRightCorner<dim, dim>();
    J.template bottomLeftCorner<dim, dim>().setZero();
    J.template bottomRightCorner<dim, dim>() =
        Psi.template bottomRightCorner<dim, dim>();

    // Process noise of the motion prior over |t_diff|, mapped from the prior
    // residual to the extrapolated state. The prior runs forward in time, so
    // the extrapolated state comes first when extrapolating backward.
    const double dt = std::abs(t_diff);
    const Matrix2N E = t_diff < 0
                           ? computeJacobianPrev_(poseVel_tau.asPair(),
                                                  poseVel_ex.asPair(), dt)
                           : computeJacobianNext_(poseVel_ex.asPair(),
                                                  poseVel_tau.asPair(), dt);
    const Matrix2N E_inv = E.inverse();
    const Matrix2N Q = covarianceFunction_(dt, q_psd_diag_);
    *covarianceOut = E_inv * Q * E_inv.transpose() +
                     J * *mainSolveMarginalMatrix * J.transpose();
  }
  return poseVel_tau;
}

template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::interpolatePoseAndVelocity_(
    const TimestampedPoseVel& tPoseVel_k,
    const TimestampedPoseVel& tPoseVel_kp1, double t_tau,
    OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut,
    const std::shared_ptr<const LambdaPsiMats>& LambdaPsiPreComp,
    const std::shared_ptr<const LocalStateVecs>& localStateVecsPreComp,
    const std::shared_ptr<const StateJacobians>& stateJacobiansPreComp) const {
  // The covariance needs the Jacobians, even if the caller does not.
  std::vector<Matrix> covarianceJacobians;
  if (!H && mainSolveMarginalMatrix && covarianceOut) {
    covarianceJacobians.resize(8);
    H = &covarianceJacobians;
  }

  // unpack poses and velocities
  const auto& [poseVel_k, t_k] = tPoseVel_k;
  const auto& [T_k, varpi_k] = poseVel_k;
  const auto& [poseVel_kp1, t_kp1] = tPoseVel_kp1;

  // 1. Form local state vectors and Jacobians
  // Form local state vectors at time k, in the Lie algebra of Pose at time k
  // Follows Eq. (11.45) in (Barfoot 2024)
  VectorN xi_k, xi_dot_k, xi_kp1, xi_dot_kp1;
  xi_k.setZero();
  // Intermediate Jacobians for xi and xi_dot at next time step with respect to
  // the bordering states and velocities
  StateJacobians localJacs;
  // Covariances always use the exact Jacobians. Precomputed ones may be
  // approximate, so they are not used in that case.
  const bool computeCovariance = mainSolveMarginalMatrix && covarianceOut;
  const bool exact = exactJacobians_ || computeCovariance;
  if (H) {
    formLocalStateAndJacobians_(
        tPoseVel_k, tPoseVel_kp1, localStateVecsPreComp,
        computeCovariance ? nullptr : stateJacobiansPreComp, &xi_dot_k, &xi_kp1,
        &xi_dot_kp1, &localJacs, exact);
  } else {
    formLocalStateAndJacobians_(tPoseVel_k, tPoseVel_kp1, localStateVecsPreComp,
                                stateJacobiansPreComp, &xi_dot_k, &xi_kp1,
                                &xi_dot_kp1);
  }
  // 2. Interpolation
  // Retrieve interpolation matrices
  Matrix2N Lambda, Psi;
  // Compute local state vectors at time tau, in the Lie algebra of Pose at time
  // k, using WNOA interpolation equations
  VectorN xi_tau, xidot_tau;
  interpolateLocalState_(t_k, t_kp1, t_tau, xi_dot_k, xi_kp1, xi_dot_kp1,
                         LambdaPsiPreComp, &Lambda, &Psi, &xi_tau, &xidot_tau);
  // 3. Map to manifold
  // Additional intermediate Jacobians
  MatrixN right_jac_tau, dTtau_dTk, dTtau_dxitau;
  // Map the local state vector at time tau back to the manifold to get the
  // interpolated pose Eq. (11.45) in (Barfoot 2024)
  PoseVel poseVel_tau;
  if (H) {
    poseVel_tau = mapLocalStateToManifold_(
        T_k, xi_tau, xidot_tau, &right_jac_tau, &dTtau_dTk, &dTtau_dxitau);
  } else {
    poseVel_tau =
        mapLocalStateToManifold_(T_k, xi_tau, xidot_tau, &right_jac_tau);
  }

  // 4. Compute complete Jacobians
  if (H) {
    computeCompleteJacobians_(Lambda, Psi, xi_tau, xidot_tau, right_jac_tau,
                              dTtau_dTk, dTtau_dxitau, localJacs, exact, H);
  }

  // 5. Compute covariance of the interpolated pose and velocity
  // compute covariance of the interpolated pose (and velocity, if required)
  // using the Jacobians with respect to the bordering states. For vector spaces
  // these are Lambda and Psi from (11.41) in (Barfoot 2024). On a Lie group,
  // Lambda and Psi do not account for the different tangent spaces of the
  // bordering poses.
  computeInterpolationCovariance_(tPoseVel_k, tPoseVel_kp1, poseVel_tau, t_tau,
                                  H, mainSolveMarginalMatrix, covarianceOut);
  return poseVel_tau;
}

template <typename PoseType>
void Interpolator<PoseType>::formLocalStateAndJacobians_(
    const TimestampedPoseVel& tPoseVel_k,
    const TimestampedPoseVel& tPoseVel_kp1,
    const std::shared_ptr<const LocalStateVecs>& localStateVecsPreComp,
    const std::shared_ptr<const StateJacobians>& stateJacobiansPreComp,
    VectorN* xi_dot_k, VectorN* xi_kp1, VectorN* xi_dot_kp1,
    StateJacobians* jacs, bool exact) const {
  *xi_dot_k = tPoseVel_k.poseVel.vel;

  const bool needComputedState =
      !localStateVecsPreComp || (jacs && !stateJacobiansPreComp);

  LocalStateVecs local_state;
  StateJacobians localJacs;
  if (needComputedState) {
    local_state = computeLocalStateVecs(tPoseVel_k, tPoseVel_kp1,
                                        jacs ? &localJacs : nullptr, exact);
  }

  // State vectors come from precompute if available, otherwise from local.
  if (localStateVecsPreComp) {
    *xi_kp1 = localStateVecsPreComp->first;
    *xi_dot_kp1 = localStateVecsPreComp->second;
  } else {
    *xi_kp1 = local_state.first;
    *xi_dot_kp1 = local_state.second;
  }

  if (jacs) {
    // Jacobians come from precompute if available, otherwise from local.
    *jacs = stateJacobiansPreComp ? *stateJacobiansPreComp : localJacs;
  }
}

template <typename PoseType>
void Interpolator<PoseType>::interpolateLocalState_(
    double t_k, double t_kp1, double t_tau, const VectorN& xi_dot_k,
    const VectorN& xi_kp1, const VectorN& xi_dot_kp1,
    const std::shared_ptr<const LambdaPsiMats>& LambdaPsiPreComp,
    Matrix2N* Lambda, Matrix2N* Psi, VectorN* xi_tau,
    VectorN* xidot_tau) const {
  if (!LambdaPsiPreComp) {
    std::tie(*Lambda, *Psi) = getLambdaPsi(t_k, t_kp1, t_tau);
  } else {
    std::tie(*Lambda, *Psi) = *LambdaPsiPreComp;
  }

  *xi_tau = Lambda->block(0, dim, dim, dim) * xi_dot_k +
            Psi->block(0, 0, dim, dim) * xi_kp1 +
            Psi->block(0, dim, dim, dim) *
                xi_dot_kp1;  // Dropping xi_k term here since it's zero
  *xidot_tau = Lambda->block(dim, dim, dim, dim) * xi_dot_k +
               Psi->block(dim, 0, dim, dim) * xi_kp1 +
               Psi->block(dim, dim, dim, dim) *
                   xi_dot_kp1;  // Dropping xi_k term here since it's zero
}

template <typename PoseType>
typename Interpolator<PoseType>::PoseVel
Interpolator<PoseType>::mapLocalStateToManifold_(
    const PoseType& T_k, const VectorN& xi_tau, const VectorN& xidot_tau,
    MatrixN* right_jac_tau, MatrixN* dTtau_dTk, MatrixN* dTtau_dxitau) const {
  PoseType T_tau;
  if (dTtau_dTk && dTtau_dxitau) {
    T_tau = traits<PoseType>::Compose(
        T_k, traits<PoseType>::Expmap(xi_tau, right_jac_tau), dTtau_dTk,
        dTtau_dxitau);
    *dTtau_dxitau = *dTtau_dxitau * *right_jac_tau;
  } else {
    T_tau = traits<PoseType>::Compose(
        T_k, traits<PoseType>::Expmap(xi_tau, right_jac_tau));
  }
  auto varpi_tau = *right_jac_tau * xidot_tau;
  return PoseVel{T_tau, varpi_tau};
}

template <typename PoseType>
typename Interpolator<PoseType>::MatrixN
Interpolator<PoseType>::RightJacobianProductDerivative(const VectorN& x,
                                                       const VectorN& w) {
  MatrixN D = MatrixN::Zero();
  if constexpr (!std::is_same_v<typename traits<PoseType>::structure_category,
                                vector_space_tag>) {
    // Jr(x) * w is the sum of the terms u_k = -ad_x * u_{k-1} / (k + 1), with
    // u_0 = w. As ad_x * u = -ad_u * x, the derivative of u_k with respect to x
    // is (ad_{u_{k-1}} - ad_x * D_{k-1}) / (k + 1). The factorial in the
    // denominator makes the series converge for every x.
    const MatrixN ad_x = PoseType::adjointMap(x);
    VectorN u = w;
    MatrixN D_k = MatrixN::Zero();
    constexpr int kMaxTerms = 100;
    for (int k = 1; k <= kMaxTerms; ++k) {
      D_k = ((PoseType::adjointMap(u) - ad_x * D_k) / (k + 1)).eval();
      u = (ad_x * u / -(k + 1)).eval();
      D += D_k;
      if (D_k.norm() <= std::numeric_limits<double>::epsilon() * D.norm())
        break;
    }
  }
  return D;
}

template <typename PoseType>
void Interpolator<PoseType>::computeCompleteJacobians_(
    const Matrix2N& Lambda, const Matrix2N& Psi, const VectorN& xi_tau,
    const VectorN& xidot_tau, const MatrixN& right_jac_tau,
    const MatrixN& dTtau_dTk, const MatrixN& dTtau_dxitau,
    const StateJacobians& jacs, bool exact, OptionalMatrixVecType H) const {
  // varpi_tau = Jr(xi_tau) * xidot_tau. Zero for vector spaces, first-order
  // approximation for Lie groups unless the exact derivative is requested.
  MatrixN dvarpitau_dxitau;
  if constexpr (std::is_same_v<typename traits<PoseType>::structure_category,
                               vector_space_tag>) {
    dvarpitau_dxitau.setZero();
  } else if (exact) {
    dvarpitau_dxitau = RightJacobianProductDerivative(xi_tau, xidot_tau);
  } else {
    dvarpitau_dxitau = PoseType::adjointMap(xidot_tau) / 2.0;
  }

  // derivatives of local state position at time tau with respect to bordering
  // states and velocities
  MatrixN dxitau_dTk = Psi(0, 0) * jacs.dxi_dTk + Psi(0, dim) * jacs.dxidot_dTk;
  MatrixN dxitau_dvarpik =
      Lambda(0, dim) * MatrixN::Identity();  // xi does not depend on varpi_k
                                             // and xi_dot is exactly varpi_k
  MatrixN dxitau_dTkp1 =
      Psi(0, 0) * jacs.dxi_dTkp1 + Psi(0, dim) * jacs.dxidot_dTkp1;
  MatrixN dxitau_dvarpikp1 =
      Psi(0, dim) *
      jacs.dxidotkp1_dvarpikp1;  // dxikp1 does not depend on varpi_kp1
  // derivatives of local state velocity at time tau with respect to bordering
  // states and velocities
  MatrixN dxidottau_dTk =
      Psi(dim, 0) * jacs.dxi_dTk + Psi(dim, dim) * jacs.dxidot_dTk;
  MatrixN dxidottau_dvarpik =
      Lambda(dim, dim) * MatrixN::Identity();  // xi does not depend on varpi_k
                                               // and xi_dot is exactly varpi_k
  MatrixN dxidottau_dTkp1 =
      Psi(dim, 0) * jacs.dxi_dTkp1 + Psi(dim, dim) * jacs.dxidot_dTkp1;
  MatrixN dxidottau_dvarpikp1 =
      Psi(dim, dim) *
      jacs.dxidotkp1_dvarpikp1;  // dxikp1 does not depend on varpi_kp1
  // Compose final Jacobians using chain rule
  // dTtau_dTk
  assignBlock(dTtau_dTk + dTtau_dxitau * dxitau_dTk, &(*H)[0]);
  // dTtau_dvarpik
  assignBlock(dTtau_dxitau * dxitau_dvarpik, &(*H)[1]);
  // dTtau_dTkp1
  assignBlock(dTtau_dxitau * dxitau_dTkp1, &(*H)[2]);
  // dTtau_dvarpikp1
  assignBlock(dTtau_dxitau * dxitau_dvarpikp1, &(*H)[3]);
  // dvarpitau_dTk
  assignBlock(right_jac_tau * dxidottau_dTk + dvarpitau_dxitau * dxitau_dTk,
              &(*H)[4]);
  // dvarpitau_dvarpik
  assignBlock(
      right_jac_tau * dxidottau_dvarpik + dvarpitau_dxitau * dxitau_dvarpik,
      &(*H)[5]);
  // dvarpitau_dTkp1
  assignBlock(right_jac_tau * dxidottau_dTkp1 + dvarpitau_dxitau * dxitau_dTkp1,
              &(*H)[6]);
  // dvarpitau_dvarpikp1
  assignBlock(
      right_jac_tau * dxidottau_dvarpikp1 + dvarpitau_dxitau * dxitau_dvarpikp1,
      &(*H)[7]);
}

template <typename PoseType>
void Interpolator<PoseType>::computeInterpolationCovariance_(
    const TimestampedPoseVel& tPoseVel_k,
    const TimestampedPoseVel& tPoseVel_kp1, const PoseVel& poseVel_tau,
    double t_tau, OptionalMatrixVecType H,
    const std::shared_ptr<Matrix>& mainSolveMarginalMatrix,
    Matrix* covarianceOut) const {
  if (mainSolveMarginalMatrix && covarianceOut) {
    // Rows are (pose, velocity) at t_tau, columns are (pose_k, vel_k, pose_kp1,
    // vel_kp1), the same order as mainSolveMarginalMatrix.
    Eigen::Matrix<double, 2 * dim, 4 * dim> J;
    J << (*H)[0], (*H)[1], (*H)[2], (*H)[3],  //
        (*H)[4], (*H)[5], (*H)[6], (*H)[7];
    Matrix2N Sigma = computeConditionalCov(
        tPoseVel_k, tPoseVel_kp1, TimestampedPoseVel{poseVel_tau, t_tau});
    *covarianceOut = Sigma + J * *mainSolveMarginalMatrix * J.transpose();
  }
}

template <typename PoseType>
std::map<StateDataInterval, std::shared_ptr<Matrix>>
Interpolator<PoseType>::ComputeJointMarginals(
    const std::map<StateDataInterval, std::vector<StateData>>& queryBuckets,
    const std::unique_ptr<Marginals>& marginals) {
  std::map<StateDataInterval, std::shared_ptr<Matrix>>
      intervalJointMarginals;  // JointMarginal matrices for each interval
  std::unordered_set<Key> allBoundaryKeys;

  // Lambda function for forming the boundary key vector
  auto formBoundaryKeyVector = [](const StateDataInterval& stateDataBorders) {
    KeyVector boundaryKeyVector;
    if (stateDataBorders.first.has_value()) {
      boundaryKeyVector.push_back(stateDataBorders.first->pose);      // p1
      boundaryKeyVector.push_back(stateDataBorders.first->velocity);  // v1
    }
    if (stateDataBorders.second.has_value()) {
      boundaryKeyVector.push_back(stateDataBorders.second->pose);      // p2
      boundaryKeyVector.push_back(stateDataBorders.second->velocity);  // v2
    }
    return boundaryKeyVector;
  };

  for (const auto& [stateDataBorders, stateDataInterpVec] : queryBuckets) {
    KeyVector boundaryKeyVector = formBoundaryKeyVector(stateDataBorders);
    allBoundaryKeys.insert(boundaryKeyVector.begin(), boundaryKeyVector.end());
    // Compute JointMarginal for each interval separately
    // This is fast if there are not too many intervals
    JointMarginal mainSolveMarginal =
        marginals->jointMarginalCovariance(boundaryKeyVector);
    // avoid using JointMarginal.fullMatrix() as it returns covariance
    // in alphabetical order of the keys...
    auto mainSolveMarginalMatrix =
        std::make_shared<Matrix>(ConstructMatrixFromJointMarginal(
            mainSolveMarginal, boundaryKeyVector, dim));
    intervalJointMarginals[stateDataBorders] = mainSolveMarginalMatrix;
  }

  return intervalJointMarginals;
}

template <typename PoseType>
Values Interpolator<PoseType>::interpolatePosesAndVelocities(
    const NonlinearFactorGraph& mainSolveGraph, const Values& mainSolveSolution,
    const StateDataSet& mainSolveStates, const StateDataSet& interpolatedStates,
    std::shared_ptr<InterpCovarianceMap> covarianceMapOut) const {
  // Map from intervals [t1, t2) to query times inside that interval (bucket)
  std::map<StateDataInterval, std::vector<StateData>> queryBuckets;

  // Find all intervals [t_k, t_kp1) that contain at least one query time
  for (const auto& stateDataInterp : interpolatedStates) {
    auto it2 = mainSolveStates.upper_bound(stateDataInterp);
    StateDataInterval interval;
    interval.first = it2 == mainSolveStates.begin()
                         ? std::nullopt
                         : std::optional<StateData>(*std::prev(it2));
    interval.second = it2 == mainSolveStates.end()
                          ? std::nullopt
                          : std::optional<StateData>(*it2);
    queryBuckets[interval].push_back(stateDataInterp);
  }

  Values interpolatedSolution;

  // Only construct a Marginals if requested
  std::unique_ptr<Marginals> fullMarginal;
  // JointMarginal matrices for each interval (every pair of boundary states
  // involved)
  auto intervalJointMarginals =
      std::map<StateDataInterval, std::shared_ptr<Matrix>>();
  if (covarianceMapOut) {
    // Compute all required joint marginals
    fullMarginal =
        std::make_unique<Marginals>(mainSolveGraph, mainSolveSolution);
    intervalJointMarginals = ComputeJointMarginals(queryBuckets, fullMarginal);
  }

  // Perform interpolation for each bucket
  for (const auto& [stateDataBorder, stateDataInterpVec] : queryBuckets) {
    auto makeTimestampedPV = [&](const std::optional<StateData>& s)
        -> std::optional<TimestampedPoseVel> {
      if (!s) return std::nullopt;
      return TimestampedPoseVel(mainSolveSolution.at<PoseType>(s->pose),
                                mainSolveSolution.at<VelocityType>(s->velocity),
                                s->time);
    };

    // Get the poses and velocities at t_k and t_kp1
    std::optional<TimestampedPoseVel> pvk =
        makeTimestampedPV(stateDataBorder.first);
    std::optional<TimestampedPoseVel> pvkp1 =
        makeTimestampedPV(stateDataBorder.second);
    Matrix covarianceOut;  // (2*dim, 2*dim)

    // Interpolate for all query times within this query interval (bucket)
    for (const auto& stateDataInterp : stateDataInterpVec) {
      std::shared_ptr<Matrix> mainSolveMarginalMatrix;  // (4*dim, 4*dim)
      if (covarianceMapOut) {
        mainSolveMarginalMatrix = intervalJointMarginals[stateDataBorder];
      }
      auto pvtau =
          interpolatePoseAndVelocity(pvk, pvkp1, stateDataInterp.time, nullptr,
                                     mainSolveMarginalMatrix, &covarianceOut);
      auto [T_tau, varpi_tau] = pvtau;
      interpolatedSolution.insert(stateDataInterp.pose, T_tau);
      interpolatedSolution.insert(stateDataInterp.velocity, varpi_tau);
      if (covarianceMapOut) {
        // upper left covariance block corresponds to pose, lower right block
        // corresponds to velocity
        (*covarianceMapOut)[stateDataInterp.pose] =
            covarianceOut.topLeftCorner(dim, dim);
        (*covarianceMapOut)[stateDataInterp.velocity] =
            covarianceOut.bottomRightCorner(dim, dim);
      }
    }
  }
  return interpolatedSolution;
}

// Lambda-Psi interpolator equations for WNOA-specific interpolator
template <typename PoseType>
std::pair<Matrix, Matrix> Interpolator<PoseType>::getLambdaPsi(
    double t_k, double t_kp1, double t_tau) const {
  // See Section 11.1 in (Barfoot 2024) for the derivation of these equations
  // for WNOA
  double dt = t_kp1 - t_k;
  double alpha = (t_tau - t_k) / dt;
  double alpha2 = alpha * alpha;
  double alpha3 = alpha2 * alpha;

  Matrix2N Lambda, Psi;

  double Psi_00 = 3 * alpha2 - 2 * alpha3;
  double Psi_01 = dt * (alpha3 - alpha2);
  double Psi_10 = (6 * alpha / dt) - (6 * alpha2 / dt);
  double Psi_11 = 3 * alpha2 - 2 * alpha;

  double Lambda_00 = 1 - Psi_00;
  double Lambda_01 = dt * (alpha - 2 * alpha2 + alpha3);
  double Lambda_10 = -Psi_10;
  double Lambda_11 = 1 - 4 * alpha + 3 * alpha2;

  Lambda << MatrixN::Identity() * Lambda_00, MatrixN::Identity() * Lambda_01,
      MatrixN::Identity() * Lambda_10, MatrixN::Identity() * Lambda_11;

  Psi << MatrixN::Identity() * Psi_00, MatrixN::Identity() * Psi_01,
      MatrixN::Identity() * Psi_10, MatrixN::Identity() * Psi_11;

  return std::make_pair(Lambda, Psi);
}

template <typename PoseType>
std::pair<Matrix, Matrix> Interpolator<PoseType>::getLambdaPsiGeneral(
    double t_k, double t_kp1, double t_tau) const {
  // Build general interpolation equations for Lambda and Psi using the
  // transition function and See (11.41) in (Barfoot 2024) for the derivation of
  // these equations for general linear time-invariant systems
  double dt = t_kp1 - t_k;
  auto Phi_12 = transitionFunction_(dt);
  auto Phi_1tau = transitionFunction_(t_tau - t_k);
  auto Phi_tau2 = transitionFunction_(t_kp1 - t_tau);

  // Construct Q
  auto Q_12_inv = inverseCovarianceFunction_(dt, q_psd_diag_);
  auto Q_1tau = covarianceFunction_(t_tau - t_k, q_psd_diag_);

  // Eq. (11.41) in (Barfoot 2024)
  auto Lambda = Phi_1tau - Q_1tau * Phi_tau2.transpose() * Q_12_inv * Phi_12;
  auto Psi = Q_1tau * Phi_tau2.transpose() * Q_12_inv;

  return std::make_pair(Lambda, Psi);
}

template <typename PoseType>
typename Interpolator<PoseType>::LocalStateVecs
Interpolator<PoseType>::computeLocalStateVecs(
    const TimestampedPoseVel& pvk, const TimestampedPoseVel& pvkp1,
    Interpolator<PoseType>::StateJacobians* jacs, bool exact) const {
  const auto& [poseVel_k, t_k] = pvk;
  const auto& [poseVel_kp1, t_kp1] = pvkp1;
  const auto& [T_k, varpi_k] = poseVel_k;
  const auto& [T_kp1, varpi_kp1] = poseVel_kp1;

  VectorN xi_kp1, xi_dot_kp1;
  MatrixN invJr;

  if (jacs) {
    MatrixN dbetween_Tk;
    MatrixN dbetween_Tkp1;
    xi_kp1 = traits<PoseType>::Logmap(
        traits<PoseType>::Between(T_k, T_kp1, &dbetween_Tk, &dbetween_Tkp1),
        &invJr);
    // Compute derivatives
    jacs->dxi_dTk = invJr * dbetween_Tk;
    jacs->dxi_dTkp1 = invJr * dbetween_Tkp1;
  } else {
    xi_kp1 =
        traits<PoseType>::Logmap(traits<PoseType>::Between(T_k, T_kp1), &invJr);
  }
  xi_dot_kp1 = invJr * varpi_kp1;
  LocalStateVecs local_state;
  local_state.first = xi_kp1;
  local_state.second = xi_dot_kp1;

  if (jacs) {
    // Zero for vector spaces, first-order approximation for Lie groups unless
    // the exact derivative is requested.
    MatrixN dxidot_dxi;
    if constexpr (std::is_same_v<typename traits<PoseType>::structure_category,
                                 vector_space_tag>) {
      dxidot_dxi.setZero();
    } else if (exact || exactJacobians_) {
      // Differentiate Jr(xi_kp1) * xi_dot_kp1 = varpi_kp1 with varpi_kp1 fixed.
      dxidot_dxi = -invJr * RightJacobianProductDerivative(xi_kp1, xi_dot_kp1);
    } else {
      dxidot_dxi = -PoseType::adjointMap(varpi_kp1) / 2.0;
    }
    jacs->dxidot_dTk = dxidot_dxi * jacs->dxi_dTk;
    jacs->dxidot_dTkp1 = dxidot_dxi * jacs->dxi_dTkp1;
    jacs->dxidotkp1_dvarpikp1 = invJr;
  }

  return local_state;
}

template <typename PoseType>
typename Interpolator<PoseType>::Matrix2N
Interpolator<PoseType>::computeConditionalCov(
    const TimestampedPoseVel& tPoseVel_k,
    const TimestampedPoseVel& tPoseVel_kp1,
    const TimestampedPoseVel& tPoseVel_tau, OptionalMatrixType Lambda,
    OptionalMatrixType Psi) const {
  auto [poseVel_k, t_k] = tPoseVel_k;
  auto [poseVel_kp1, t_kp1] = tPoseVel_kp1;
  auto [poseVel_tau, t_tau] = tPoseVel_tau;

  // Todo (Daniel): handle the case when t_tau == t_k or t_tau == t_kp1
  assert(t_tau > t_k && t_tau < t_kp1 &&
         "t_tau must be in the interval (t_k, t_kp1)");

  // see Figure 5.4 in the paper
  Matrix2N Q_tau_prev_inv =
      inverseCovarianceFunction_(t_tau - t_k, q_psd_diag_);
  Matrix2N Q_tau_next_inv =
      inverseCovarianceFunction_(t_kp1 - t_tau, q_psd_diag_);
  Matrix2N E_tau = computeJacobianNext_(poseVel_k.asPair(),
                                        poseVel_tau.asPair(), t_tau - t_k);
  Matrix2N F_k_tau = computeJacobianPrev_(poseVel_tau.asPair(),
                                          poseVel_kp1.asPair(), t_kp1 - t_tau);
  Matrix2N Sigma_inv = E_tau.transpose() * Q_tau_prev_inv * E_tau +
                       F_k_tau.transpose() * Q_tau_next_inv * F_k_tau;
  Matrix2N Sigma = Sigma_inv.inverse();

  // (5.23) in the paper
  if (Lambda) {
    Matrix2N F_tau_km1 = computeJacobianPrev_(
        poseVel_k.asPair(), poseVel_tau.asPair(), t_tau - t_k);
    *Lambda = Sigma * E_tau.transpose() * Q_tau_prev_inv * F_tau_km1;
  }
  if (Psi) {
    Matrix2N E_k = computeJacobianNext_(poseVel_k.asPair(),
                                        poseVel_kp1.asPair(), t_kp1 - t_k);
    *Psi = Sigma * F_k_tau.transpose() * Q_tau_next_inv * E_k;
  }
  return Sigma;
}

template <typename PoseType>
Matrix Interpolator<PoseType>::ConstructMatrixFromJointMarginal(
    const JointMarginal& blockMatrix, const KeyVector& keyVector,
    size_t blockSize) {
  const size_t n = keyVector.size();
  const auto maxIndex =
      static_cast<size_t>(std::numeric_limits<Eigen::Index>::max());
  if (blockSize > maxIndex || (blockSize != 0 && n > maxIndex / blockSize)) {
    throw std::length_error("Joint marginal exceeds Eigen's index range");
  }
  const auto blockDim = static_cast<Eigen::Index>(blockSize);
  const auto matrixDim = static_cast<Eigen::Index>(n * blockSize);
  Matrix M(matrixDim, matrixDim);

  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j <= i;
         ++j) {  // symmetric block matrix: j <= i to avoid repeats
      auto block = blockMatrix(keyVector[i], keyVector[j]);  // query block
      // fill in both (i, j) and (j, i) blocks
      const auto row = static_cast<Eigen::Index>(i * blockSize);
      const auto col = static_cast<Eigen::Index>(j * blockSize);
      M.block(row, col, blockDim, blockDim) = block;
      if (i != j) {
        M.block(col, row, blockDim, blockDim) = block.transpose();
      }
    }
  }
  return M;
}

}  // namespace gtsam

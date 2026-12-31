/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file   FrobeniusFactor.h
 * @date   March 2019
 * @author Frank Dellaert
 * @author Avinash Subramanian
 * @author Frederike Dümbgen
 * @brief  Various factors that minimize some Frobenius norm
 */

#pragma once

#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/constrained/QpCost.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/SOn.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <typeinfo>
#include <vector>

namespace gtsam {

/**
 * @brief Convert a possibly robust noise model to an isotropic model for
 * Frobenius factors.
 *
 * This function is used to convert a noise model, which may be robust, into an
 * isotropic noise model suitable for Frobenius factors. If the input noise
 * model is null, it returns an n-dimensional isotropic noise model with
 * sigma=1.0. If the input noise model is isotropic, it extends it to the
 * desired dimension. If the noise model is robust, the sigmas of the underlying
 * noise model are used. If the noise model is not isotropic and `defaultToUnit`
 * is false, an exception is thrown.
 *
 * @param model The input noise model (possibly robust).
 * @param n The desired dimension for the isotropic model.
 * @param defaultToUnit If true, fallback to unit if conversion is not possible.
 * @throws std::runtime_error if model not isotropic and defaultToUnit =false.
 * @return An isotropic (possibly robust) noise model.
 */
GTSAM_EXPORT SharedNoiseModel ConvertNoiseModel(const SharedNoiseModel& model,
                                                size_t n,
                                                bool defaultToUnit = true);

/**
 * @brief Ensure a noise model has the correct dimension for a given type.
 *
 * If the model is already of dimension Dim, it is returned as-is.
 * Otherwise, ConvertNoiseModel is called to convert it.
 * Throws if the model's dimension does not match T's expected dimension
 * before conversion.
 *
 * @tparam T The type whose dimension is checked.
 * @tparam Dim The required dimension.
 * @param model The input noise model.
 * @return A noise model of dimension Dim.
 */
template <class T, size_t Dim>
inline SharedNoiseModel ConvertModel(const SharedNoiseModel& model) {
  if (!model) {
    return ConvertNoiseModel(noiseModel::Unit::Create(T()), Dim);
  }
  if (model->dim() == Dim) {
    return model;
  }
  if (model->dim() != T::dimension) {
    throw std::runtime_error(
        "Noise model dimension does not match expected dimension for T.");
  }
  return ConvertNoiseModel(model, Dim);
}

template <class T>
using FrobeniusErrorVector = Eigen::Matrix<
    double, T::LieAlgebra::RowsAtCompileTime * T::LieAlgebra::RowsAtCompileTime,
    1>;

/**
 * FrobeniusPrior calculates the Frobenius norm between a given matrix and a
 * fixed-size matrix Lie group element.
 */
template <class T>
class FrobeniusPrior : public NoiseModelFactorN<T>,
                       public RedundantQcqpProvider {
  GTSAM_CONCEPT_ASSERT(IsMatrixLieGroup<T>);
  inline constexpr static auto N = T::LieAlgebra::RowsAtCompileTime;
  inline constexpr static auto Dim = N * N;

 public:
  using MatrixN = Eigen::Matrix<double, N, N>;

 private:
  Eigen::Matrix<double, Dim, 1> vecM_;  ///< vectorized matrix to approximate

 public:
  // Provide access to the Matrix& version of evaluateError:
  using NoiseModelFactor1<T>::evaluateError;

  /**
   * Construct a prior on a matrix Lie group element.
   *
   * M is a dynamic matrix so that its size can be checked: converting one of the
   * wrong size to a fixed-size matrix is undefined behavior in release builds.
   *
   * @param j The key of the group element.
   * @param M The N x N target matrix, which need not be in the group.
   * @param model The noise model, converted to an isotropic one if needed.
   * @throws std::invalid_argument if M is not N x N.
   */
  FrobeniusPrior(Key j, const Matrix& M,
                 const SharedNoiseModel& model = nullptr)
      : NoiseModelFactorN<T>(ConvertModel<T, Dim>(model), j) {
    if (M.rows() != N || M.cols() != N) {
      throw std::invalid_argument("FrobeniusPrior: M must be " +
                                  std::to_string(N) + "x" + std::to_string(N) +
                                  ".");
    }
    vecM_ << Eigen::Map<const Matrix>(M.data(), Dim, 1);
  }

  /// Return the fixed ambient matrix targeted by this prior.
  MatrixN priorMatrix() const {
    return Eigen::Map<const MatrixN>(vecM_.data());
  }

  /// Error is just Frobenius norm between T element and vectorized matrix M.
  Vector evaluateError(const T& g, OptionalMatrixType H) const override {
    return traits<T>::Vec(g, H) -
           vecM_;  // Jacobian is computed only when needed.
  }

  /**
   * Add this Frobenius prior to the QCQP graph.
   *
   * D=1 supports hard constrained Rot2, Rot3, Pose2, and Pose3 priors in their
   * exact vector lifts. Matrix-form priors are not lowered because a
   * fixed lifted target breaks the right-orthogonal gauge required by the
   * Burer--Monteiro formulation.
   */
  void qcqpFactors(NonlinearFactorGraph& costs,
                   NonlinearEqualityConstraints& constraints,
                   QcqpVariableConstraints& variableConstraints,
                   size_t columnDimension = 1) const override {
    if (columnDimension == 0) {
      throw std::invalid_argument(
          "FrobeniusPrior::qcqpFactors: columnDimension must be >= 1");
    }
    if (columnDimension == 1) {
      qcqpFactorsForVec(costs, constraints, variableConstraints);
    } else {
      qcqpFactorsForMatrix(costs, constraints, variableConstraints,
                           columnDimension);
    }
  }

  /** Add redundant D=1 equalities for Rot3 and Pose3; other types add none. */
  void appendRedundantConstraints(
      size_t columnDimension, QcqpVariableConstraints& constraints) const override {
    if constexpr (std::is_same_v<T, Rot3> || std::is_same_v<T, Pose3>) {
      if (columnDimension == 1) {
        constraints.add(this->key(), traits<T>::QcqpRedundantConstraints);
      }
    }
  }

 private:
  /// D=1 constrained-noise prior in lifted vector form.
  /// The stored measurement is vecM_ = vec(M), where M is the matrix passed to
  /// the FrobeniusPrior constructor. Pose lifts retain only the variable top
  /// rows of M; Rot3 retains the full matrix and compact Rot2 retains c,s.
  void qcqpFactorsForVec(NonlinearFactorGraph& costs,
                         NonlinearEqualityConstraints& constraints,
                         QcqpVariableConstraints& variableConstraints) const {
    if constexpr (!internal::HasQcqpVariableTraits<T, 1>::value) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusPrior::qcqpFactors requires QCQP variable traits for this "
          "type and column dimension 1.");
    } else if constexpr (!(std::is_same_v<T, Rot2> || std::is_same_v<T, Rot3> ||
                           std::is_same_v<T, Pose2> ||
                           std::is_same_v<T, Pose3>)) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusPrior::qcqpFactors D=1 is implemented only for Rot2, "
          "Rot3, Pose2, and Pose3.");
    } else {
      (void)costs;
      if (this->noiseModel_->isConstrained()) {
        variableConstraints.add(
            this->key(), traits<T>::template QcqpConstraints<1>);

        constexpr int LiftedDim = traits<T>::QcqpVectorDim;
        Vector target = Vector::Zero(LiftedDim);
        if constexpr (std::is_same_v<T, Rot2>) {
          // vec(R)=[c,s,-s,c], so the compact lift retains its first column.
          target.segment<2>(0) = vecM_.template head<2>();
        } else {
          static_assert(LiftedDim % N == 0);
          constexpr int M = LiftedDim / N;
          // Build the target while omitting fixed pose-matrix rows.
          for (int column = 0; column < N; ++column) {
            target.segment<M>(column * M) =
                vecM_.template segment<M>(column * N);
          }
        }

        constraints.push_back(
            LinearConstraint::Equal(
                JacobianFactor(this->key(),
                               Matrix::Identity(LiftedDim, LiftedDim), target))
                .createEqualityFactor());
      } else {
        throw std::runtime_error(
            "FrobeniusPrior::qcqpFactors D=1 non-constrained noise is not yet "
            "implemented.");
      }
    }
  }

  /**
   * Reject matrix-form priors until a BM-compatible anchor-block lowering is
   * available. A future lowering can represent a prior as a gauge-invariant
   * between cost ||X-M'X_anchor||_F^2.
   */
  void qcqpFactorsForMatrix(NonlinearFactorGraph& costs,
                            NonlinearEqualityConstraints& constraints,
                            QcqpVariableConstraints& variableConstraints,
                            size_t columnDimension) const {
    (void)costs;
    (void)constraints;
    (void)columnDimension;
    throw std::runtime_error(
        "FrobeniusPrior::qcqpFactors does not support matrix-form priors; "
        "a Burer--Monteiro-compatible prior requires an anchor block.");
  }
};

/**
 * FrobeniusFactor calculates the Frobenius norm between matrix Lie group
 * elements.
 */
template <class T>
class FrobeniusFactor
    : public NoiseModelFactorT<FrobeniusErrorVector<T>, T, T> {
  GTSAM_CONCEPT_ASSERT(IsMatrixLieGroup<T>);
  inline constexpr static auto N = T::LieAlgebra::RowsAtCompileTime;
  inline constexpr static auto Dim = N * N;
  using Base = NoiseModelFactorT<FrobeniusErrorVector<T>, T, T>;
  using VectorD = FrobeniusErrorVector<T>;

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /// Constructor
  FrobeniusFactor(Key j1, Key j2, const SharedNoiseModel& model = nullptr)
      : Base(ConvertModel<T, Dim>(model), j1, j2) {}

  /// Error is the vectorized matrix difference between the two group elements.
  VectorD evaluateError(const T& T1, const T& T2,
                        typename Base::template Jacobian<1> H1,
                        typename Base::template Jacobian<2> H2) const override {
    VectorD error = traits<T>::Vec(T2, H2) - traits<T>::Vec(T1, H1);
    if (H1) *H1 = -*H1;
    return error;
  }
};

/**
 * FrobeniusBetweenFactorNL is a BetweenFactor that evaluates the Frobenius
 * norm of the matrix error between measured and predicted (rather than the
 * Logmap of the error). This factor is only defined for fixed-dimension
 * matrix Lie groups.
 *
 * This version is called NL, because it minimizes |inv(T2)*T1*T12_ - I|_F
 * as opposed to the (historically older) FrobeniusBetweenFactor, that
 * minimizes
 * ||T2 - T1*T12_||_F. This only holds for certain groups, e.g., not Sim(3).
 */
template <class T>
class FrobeniusBetweenFactorNL
    : public NoiseModelFactorT<FrobeniusErrorVector<T>, T, T> {
  GTSAM_CONCEPT_ASSERT(IsMatrixLieGroup<T>);
  inline constexpr static auto N = T::LieAlgebra::RowsAtCompileTime;
  inline constexpr static auto Dim = N * N;
  static_assert(N > 0, "The Lie algebra dimension N must be greater than 0.");

 protected:
  T T12_;  ///< measured transformation between T1 and T2

  using MatrixN = Eigen::Matrix<double, N, N>;
  using VectorD = Eigen::Matrix<double, Dim, 1>;
  using Base = NoiseModelFactorT<VectorD, T, T>;

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /// @name Constructor
  /// @{

  /// Construct from two keys and a measured transformation.
  FrobeniusBetweenFactorNL(Key j1, Key j2, const T& T12,
                           const SharedNoiseModel& model = nullptr)
      : Base(ConvertModel<T, Dim>(model), j1, j2), T12_(T12) {}

  /// Return the measured transformation from the first key to the second.
  const T& measured() const { return T12_; }

  /// @}
  /// @name Testable
  /// @{

  /// print with optional string
  void print(const std::string& s, const KeyFormatter& keyFormatter =
                                       DefaultKeyFormatter) const override {
    std::cout << s << "FrobeniusBetweenFactorNL<" << demangle(typeid(T).name())
              << ">(" << keyFormatter(this->key1()) << ","
              << keyFormatter(this->key2()) << ")\n";
    traits<T>::Print(T12_, "  T12: ");
    this->noiseModel_->print("  noise model: ");
  }

  /// assert equality up to a tolerance
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* e = dynamic_cast<const FrobeniusBetweenFactorNL*>(&expected);
    return e != nullptr && Base::equals(*e, tol) &&
           traits<T>::Equals(this->T12_, e->T12_, tol);
  }

  /// @}
  /// @name NoiseModelFactorN methods
  /// @{

  /// Error is |inv(T2)*T1*T12_ - I|_F.
  VectorD evaluateError(const T& T1, const T& T2,
                        typename Base::template Jacobian<1> H1,
                        typename Base::template Jacobian<2> H2) const override {
    const bool computeJacobians = H1 || H2;

    // Compute the predicted inverse-relative transform inv(T2) * T1.
    typename T::Jacobian H_T21_T2;
    const T hatT21 =
        traits<T>::Between(T2, T1, computeJacobians ? &H_T21_T2 : nullptr);

    // Compose with the measurement; the result should be identity.
    typename T::Jacobian H_pred_hat = T::Jacobian::Zero();
    const T pred = traits<T>::Compose(hatT21, T12_,
                                      computeJacobians ? &H_pred_hat : nullptr);

    // Cache the fixed-size vectorization of the identity matrix.
    static const VectorD vecI = [] {
      const MatrixN I = MatrixN::Identity();
      return VectorD(Eigen::Map<const VectorD>(I.data()));
    }();

    // Vectorize the residual and retain its derivative for the chain rule.
    Eigen::Matrix<double, Dim, T::dimension> H_vec_pred;
    VectorD error =
        traits<T>::Vec(pred, computeJacobians ? &H_vec_pred : nullptr) - vecI;

    // Propagate derivatives through Between and Compose.
    if (computeJacobians) {
      const auto H_error_hat21 = H_vec_pred * H_pred_hat;
      if (H1) *H1 = H_error_hat21;  // H_pred_T1 is identity
      if (H2) *H2 = H_error_hat21 * H_T21_T2;
    }
    return error;
  }
  /// @}
};

/**
 * FrobeniusBetweenFactor uses ||T2 - T1*T12_||_F, which only works if the
 * Frobenius error is invariant to multiplying with an arbitrary element T.
 */
template <class T>
class FrobeniusBetweenFactor : public FrobeniusBetweenFactorNL<T>,
                               public RedundantQcqpProvider,
                               public RankIndependentQcqpProvider {
  inline constexpr static auto N = T::LieAlgebra::RowsAtCompileTime;
  inline constexpr static auto Dim = N * N;
  using Base = FrobeniusBetweenFactorNL<T>;
  using MatrixN = typename Base::MatrixN;
  using VectorD = FrobeniusErrorVector<T>;

  typename T::Jacobian T2hat_H_T1_;  ///< fixed derivative of T2hat wrpt T1

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /// Construct from two keys and a measured transformation.
  FrobeniusBetweenFactor(Key j1, Key j2, const T& T12,
                         const SharedNoiseModel& model = nullptr)
      : FrobeniusBetweenFactorNL<T>(j1, j2, T12, model),
        T2hat_H_T1_(traits<T>::AdjointMap(traits<T>::Inverse(T12))) {}

  /// Error is Frobenius norm between T1*T12 and T2.
  VectorD evaluateError(const T& T1, const T& T2,
                        typename Base::template Jacobian<1> H1,
                        typename Base::template Jacobian<2> H2) const override {
    const T T2hat = traits<T>::Compose(T1, this->T12_);
    Eigen::Matrix<double, Dim, T::dimension> vec_H_T2hat;
    VectorD error = traits<T>::Vec(T2, H2) -
                    traits<T>::Vec(T2hat, H1 ? &vec_H_T2hat : nullptr);
    if (H1) *H1 = -vec_H_T2hat * T2hat_H_T1_;
    return error;
  }

  /// Derived factors may have their own rank-dependent lowering.
  bool isRankIndependent() const override {
    return typeid(*this) == typeid(FrobeniusBetweenFactor);
  }

  /**
   * Add this Frobenius between factor as a QCQP cost when traits exist.
   *
   * D=1 takes the exact vector Rot2, Rot3, Pose2, or Pose3 form. For Rot2
   * and Rot3, D>=N takes the N-by-D row-Stiefel form, where N is the intrinsic
   * rotation-matrix dimension.
   */
  void qcqpFactors(NonlinearFactorGraph& costs,
                   NonlinearEqualityConstraints& constraints,
                   QcqpVariableConstraints& variableConstraints,
                   size_t columnDimension = 1) const override {
    if (columnDimension == 0) {
      throw std::invalid_argument(
          "FrobeniusBetweenFactor::qcqpFactors: columnDimension must be >= 1");
    }
    if (columnDimension == 1) {
      qcqpFactorsForVec(costs, constraints, variableConstraints);
    } else {
      qcqpFactorsForMatrix(costs, constraints, variableConstraints,
                           columnDimension);
    }
  }

  /** Add redundant D=1 equalities for Rot3 and Pose3; other types add none. */
  void appendRedundantConstraints(
      size_t columnDimension, QcqpVariableConstraints& constraints) const override {
    if constexpr (std::is_same_v<T, Rot3> || std::is_same_v<T, Pose3>) {
      if (columnDimension == 1) {
        constraints.add(this->key1(), traits<T>::QcqpRedundantConstraints);
        constraints.add(this->key2(), traits<T>::QcqpRedundantConstraints);
      }
    }
  }

 private:
  /// Compute a Kronecker product without depending on unsupported Eigen
  /// modules.
  static Matrix internalKroneckerProduct(const Matrix& left,
                                         const Matrix& right) {
    const DenseIndex resultRows = left.rows() * right.rows();
    const DenseIndex resultColumns = left.cols() * right.cols();
    Matrix result = Matrix::Zero(resultRows, resultColumns);

    for (DenseIndex row = 0; row < left.rows(); ++row) {
      for (DenseIndex column = 0; column < left.cols(); ++column) {
        result.block(row * right.rows(), column * right.cols(), right.rows(),
                     right.cols()) = left(row, column) * right;
      }
    }
    return result;
  }

  /// D=1 retained-row vector form: build the full Frobenius residual for
  /// whitening, then embed its quadratic matrix in the lifted coordinates.
  void qcqpFactorsForVec(NonlinearFactorGraph& costs,
                         NonlinearEqualityConstraints& constraints,
                         QcqpVariableConstraints& variableConstraints) const {
    if constexpr (!internal::HasQcqpVariableTraits<T, 1>::value) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusBetweenFactor::qcqpFactors requires QCQP variable traits "
          "for this type and column dimension 1.");
    } else if constexpr (!(std::is_same_v<T, Rot2> || std::is_same_v<T, Rot3> ||
                           std::is_same_v<T, Pose2> ||
                           std::is_same_v<T, Pose3>)) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusBetweenFactor::qcqpFactors D=1 is implemented only for "
          "Rot2, Rot3, Pose2, and Pose3.");
    } else {
      if (std::dynamic_pointer_cast<noiseModel::Robust>(this->noiseModel_) ||
          this->noiseModel_->isConstrained()) {
        throw std::runtime_error(
            "FrobeniusBetweenFactor::qcqpFactors requires a "
            "non-robust/non-hard quadratic noise model");
      }

      constexpr int LiftedDim = traits<T>::QcqpVectorDim;
      Matrix Q_trunc;
      if constexpr (std::is_same_v<T, Rot2>) {
        // vec(R)=L[c,s]' exactly. Since SO(2) is abelian,
        // vec(R2-R1*M)=L(q2-M*q1).
        Matrix L(4, 2);
        L << 1.0, 0.0, 0.0, 1.0, 0.0, -1.0, 1.0, 0.0;
        Matrix fullB = Matrix::Zero(4, 2 * Eigen::Index{LiftedDim});
        fullB.block<4, 2>(0, 0) = -L * this->T12_.matrix();
        fullB.block<4, 2>(0, LiftedDim) = L;
        const Matrix whitenedB = this->noiseModel_->Whiten(fullB);
        Q_trunc = whitenedB.transpose() * whitenedB;
      } else {
        constexpr int MN = LiftedDim;
        static_assert(MN % N == 0);
        constexpr int M = MN / N;
        using MatrixM = Eigen::Matrix<double, M, M>;

        const MatrixN measurement = this->T12_.matrix();
        const MatrixM I_M = MatrixM::Identity();
        // Column-major vec(XM) = (M.transpose() kron I) vec(X).
        const Matrix A = internalKroneckerProduct(measurement.transpose(), I_M);

        Matrix B = Matrix::Zero(MN, 2 * Eigen::Index{MN});
        B.block<MN, MN>(0, 0) = -A;
        B.block<MN, MN>(0, MN).setIdentity();

        Matrix fullB = Matrix::Zero(Dim, 2 * MN);
        for (int column = 0; column < N; ++column) {
          fullB.block<M, 2 * MN>(column * N, 0) =
              B.block<M, 2 * MN>(column * M, 0);
        }

        const Matrix whitenedB = this->noiseModel_->Whiten(fullB);
        Q_trunc = whitenedB.transpose() * whitenedB;
      }

      variableConstraints.add(
          this->key1(), traits<T>::template QcqpConstraints<1>);
      variableConstraints.add(
          this->key2(), traits<T>::template QcqpConstraints<1>);

      const SymmetricBlockMatrix blockQ(
          std::vector<DenseIndex>{LiftedDim, LiftedDim}, Q_trunc);
      costs.push_back(std::make_shared<QpCost>(
          KeyVector{this->key1(), this->key2()}, blockQ));
    }
  }

  /// Matrix form (D>=N): N-by-D row-Stiefel variables and isotropic noise.
  void qcqpFactorsForMatrix(NonlinearFactorGraph& costs,
                            NonlinearEqualityConstraints& constraints,
                            QcqpVariableConstraints& variableConstraints,
                            size_t columnDimension) const {
    if constexpr (!internal::HasQcqpVariableTraits<T, N>::value) {
      (void)costs;
      (void)constraints;
      (void)columnDimension;
      throw std::runtime_error(
          "FrobeniusBetweenFactor::qcqpFactors requires QCQP variable traits "
          "for this type and matrix-form column dimensions (>= 2).");
    } else {
      if (columnDimension < static_cast<size_t>(N)) {
        throw std::invalid_argument(
            "FrobeniusBetweenFactor::qcqpFactors: columnDimension must be "
            ">= the variable's intrinsic row dimension (e.g. >= 3 for Rot3).");
      }
      if (std::dynamic_pointer_cast<noiseModel::Robust>(this->noiseModel_) ||
          this->noiseModel_->isConstrained()) {
        throw std::runtime_error(
            "FrobeniusBetweenFactor::qcqpFactors requires a "
            "non-robust quadratic noise model");
      }
      const auto isotropic =
          std::dynamic_pointer_cast<noiseModel::Isotropic>(this->noiseModel_);
      if (!isotropic) {
        throw std::runtime_error(
            "FrobeniusBetweenFactor::qcqpFactors with column dimension > 1 "
            "requires an isotropic noise model");
      }

      variableConstraints.add(
          this->key1(), traits<T>::template QcqpConstraints<N>);
      variableConstraints.add(
          this->key2(), traits<T>::template QcqpConstraints<N>);

      const MatrixN measurement = this->T12_.matrix();
      const MatrixN I = MatrixN::Identity();
      const double weight = 1.0 / (isotropic->sigma() * isotropic->sigma());

      // Build B = [-M' I] and its isotropically weighted Hessian.
      Matrix B = Matrix::Zero(N, 2 * N);
      B.block<N, N>(0, 0) = -measurement.transpose();
      B.block<N, N>(0, N) = I;

      const Matrix Q = weight * B.transpose() * B;
      const SymmetricBlockMatrix blockQ(std::vector<DenseIndex>{N, N}, Q);
      costs.push_back(std::make_shared<QpCost>(
          KeyVector{this->key1(), this->key2()}, blockQ, columnDimension));
    }
  }
};

/**
 * FrobeniusLeftBetweenFactor uses ||iTw - iTj*jTw||_F, where measured iTj
 * maps frame j into frame i.
 *
 * See `gtsam/slam/doc/FrobeniusFactor.ipynb` for the factor family and its use
 * with inverse-state certifiable localization.
 */
template <class T>
class FrobeniusLeftBetweenFactor : public FrobeniusBetweenFactorNL<T>,
                                   public RedundantQcqpProvider {
  inline constexpr static auto N = T::LieAlgebra::RowsAtCompileTime;
  inline constexpr static auto Dim = N * N;
  using Base = FrobeniusBetweenFactorNL<T>;
  using This = FrobeniusLeftBetweenFactor<T>;
  using MatrixN = typename Base::MatrixN;
  using VectorD = FrobeniusErrorVector<T>;

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /**
   * Construct from two keys and a measured left-composed transformation.
   * @param iTj Measured transform from frame j to frame i.
   */
  FrobeniusLeftBetweenFactor(Key j1, Key j2, const T& iTj,
                             const SharedNoiseModel& model = nullptr)
      : Base(j1, j2, iTj, ConvertLeftModel(model)) {}

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// Print the factor and its measured transformation.
  void print(const std::string& s, const KeyFormatter& keyFormatter =
                                       DefaultKeyFormatter) const override {
    std::cout << s << "FrobeniusLeftBetweenFactor<"
              << demangle(typeid(T).name()) << ">("
              << keyFormatter(this->key1()) << "," << keyFormatter(this->key2())
              << ")\n";
    traits<T>::Print(this->T12_, "  measured iTj: ");
    this->noiseModel_->print("  noise model: ");
  }

  /// Check equality with another left-composed factor.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override {
    const auto* e = dynamic_cast<const FrobeniusLeftBetweenFactor*>(&expected);
    return e != nullptr && Base::equals(*e, tol);
  }

  /**
   * Evaluate iTw - iTj*jTw.
   * @param iTw Transform from the world frame to frame i.
   * @param jTw Transform from the world frame to frame j.
   */
  VectorD evaluateError(const T& iTw, const T& jTw,
                        typename Base::template Jacobian<1> H1,
                        typename Base::template Jacobian<2> H2) const override {
    typename T::Jacobian predicted_H_jTw;
    const T predicted_iTw = traits<T>::Compose(this->T12_, jTw, {},
                                               H2 ? &predicted_H_jTw : nullptr);

    Eigen::Matrix<double, Dim, T::dimension> vec_H_predicted;
    VectorD error =
        traits<T>::Vec(iTw, H1) -
        traits<T>::Vec(predicted_iTw, H2 ? &vec_H_predicted : nullptr);
    if (H2) *H2 = -vec_H_predicted * predicted_H_jTw;
    return error;
  }

  /**
   * Add the exact D=1 left-composed between cost to a QCQP.
   */
  void qcqpFactors(NonlinearFactorGraph& costs,
                   NonlinearEqualityConstraints& constraints,
                   QcqpVariableConstraints& variableConstraints,
                   size_t columnDimension = 1) const override {
    if (columnDimension != 1) {
      throw std::invalid_argument(
          "FrobeniusLeftBetweenFactor::qcqpFactors only supports column "
          "dimension 1");
    }
    qcqpFactorsForVec(costs, constraints, variableConstraints);
  }

  /** Add redundant D=1 equalities for Rot3 and Pose3; other types add none. */
  void appendRedundantConstraints(
      size_t columnDimension, QcqpVariableConstraints& constraints) const override {
    if constexpr (std::is_same_v<T, Rot3> || std::is_same_v<T, Pose3>) {
      if (columnDimension == 1) {
        constraints.add(this->key1(), traits<T>::QcqpRedundantConstraints);
        constraints.add(this->key2(), traits<T>::QcqpRedundantConstraints);
      }
    }
  }

 private:
  static SharedNoiseModel ConvertLeftModel(const SharedNoiseModel& model) {
    if (!model || model->dim() != T::dimension) return model;

    try {
      return ConvertNoiseModel(model, Dim, false);
    } catch (const std::runtime_error&) {
      throw std::invalid_argument(
          "FrobeniusLeftBetweenFactor cannot convert an anisotropic "
          "manifold-dimensional noise model to the ambient residual");
    }
  }

  /// Compute a Kronecker product without unsupported Eigen modules.
  static Matrix internalKroneckerProduct(const Matrix& left,
                                         const Matrix& right) {
    const DenseIndex resultRows = left.rows() * right.rows();
    const DenseIndex resultColumns = left.cols() * right.cols();
    Matrix result = Matrix::Zero(resultRows, resultColumns);

    for (DenseIndex row = 0; row < left.rows(); ++row) {
      for (DenseIndex column = 0; column < left.cols(); ++column) {
        result.block(row * right.rows(), column * right.cols(), right.rows(),
                     right.cols()) = left(row, column) * right;
      }
    }
    return result;
  }

  /// Build the exact retained-row D=1 QCQP cost.
  void qcqpFactorsForVec(NonlinearFactorGraph& costs,
                         NonlinearEqualityConstraints& constraints,
                         QcqpVariableConstraints& variableConstraints) const {
    if constexpr (!internal::HasQcqpVariableTraits<T, 1>::value) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusLeftBetweenFactor::qcqpFactors requires QCQP variable "
          "traits for this type and column dimension 1.");
    } else if constexpr (!(std::is_same_v<T, Rot2> || std::is_same_v<T, Rot3> ||
                           std::is_same_v<T, Pose2> ||
                           std::is_same_v<T, Pose3>)) {
      (void)costs;
      (void)constraints;
      throw std::runtime_error(
          "FrobeniusLeftBetweenFactor::qcqpFactors D=1 is implemented only "
          "for Rot2, Rot3, Pose2, and Pose3.");
    } else {
      if (std::dynamic_pointer_cast<noiseModel::Robust>(this->noiseModel_) ||
          this->noiseModel_->isConstrained()) {
        throw std::runtime_error(
            "FrobeniusLeftBetweenFactor::qcqpFactors requires a "
            "non-robust/non-hard quadratic noise model");
      }

      constexpr int LiftedDim = traits<T>::QcqpVectorDim;
      // The residual is B [x1; x2] - c. The final column of B holds c, so Q is
      // the augmented information [G g; g' f] of 0.5 ||B [x1; x2] - c||^2.
      constexpr int AugmentedDim = 2 * LiftedDim + 1;
      Matrix Q;
      if constexpr (std::is_same_v<T, Rot2>) {
        Matrix L(4, 2);
        L << 1.0, 0.0, 0.0, 1.0, 0.0, -1.0, 1.0, 0.0;
        Matrix fullB = Matrix::Zero(4, AugmentedDim);
        fullB.block<4, 2>(0, 0) = L;
        fullB.block<4, 2>(0, LiftedDim) = -L * this->T12_.matrix();
        const Matrix whitenedB = this->noiseModel_->Whiten(fullB);
        Q = whitenedB.transpose() * whitenedB;
      } else {
        constexpr int MN = LiftedDim;
        static_assert(MN % N == 0);
        constexpr int M = MN / N;
        using MatrixM = Eigen::Matrix<double, M, M>;

        const MatrixN iTj = this->T12_.matrix();
        const MatrixM linearPart = iTj.template topLeftCorner<M, M>();
        const Matrix leftAction =
            internalKroneckerProduct(MatrixN::Identity(), linearPart);

        Vector offset = Vector::Zero(MN);
        if constexpr (M < N) {
          offset.segment((N - 1) * M, M) = iTj.block(0, N - 1, M, 1);
        }

        Matrix retainedB = Matrix::Zero(MN, AugmentedDim);
        retainedB.block(0, 0, MN, MN).setIdentity();
        retainedB.block(0, LiftedDim, MN, MN) = -leftAction;
        retainedB.col(2 * Eigen::Index{LiftedDim}) = offset;

        Matrix fullB = Matrix::Zero(Dim, AugmentedDim);
        for (int column = 0; column < N; ++column) {
          fullB.block(column * N, 0, M, AugmentedDim) =
              retainedB.block(static_cast<Eigen::Index>(column) * M, 0, M, AugmentedDim);
        }

        const Matrix whitenedB = this->noiseModel_->Whiten(fullB);
        Q = whitenedB.transpose() * whitenedB;
      }

      variableConstraints.add(
          this->key1(), traits<T>::template QcqpConstraints<1>);
      variableConstraints.add(
          this->key2(), traits<T>::template QcqpConstraints<1>);

      const SymmetricBlockMatrix blockQ(
          std::vector<DenseIndex>{LiftedDim, LiftedDim, 1}, Q);
      costs.push_back(std::make_shared<QpCost>(
          HessianFactor(KeyVector{this->key1(), this->key2()}, blockQ)));
    }
  }
};

}  // namespace gtsam

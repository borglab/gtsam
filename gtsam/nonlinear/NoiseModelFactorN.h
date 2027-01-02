/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    NoiseModelFactorN.h
 * @brief   Base class for noise model factors with N variables
 * @author  Frank Dellaert
 * @author  Richard Roberts
 * @author  Gerry Chen
 * @author  Fan Jiang
 */

#pragma once
// \callgraph

#include <gtsam/base/OptionalJacobian.h>
#include <gtsam/linear/FixedJacobianFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <array>
#include <cassert>
#include <type_traits>
#include <utility>
#include <vector>

namespace gtsam {

/* ************************************************************************* */
namespace detail {
/** Convenience base class to add aliases `X1`, `X2`, ..., `X6` -> ValueType<N>.
 * Usage example:
 * ```
 * class MyFactor : public NoiseModelFactorT<Vector, Pose3, Point3>,
 *                  public NoiseModelFactorAliases<Pose3, Point3> {
 *  // class implementation ...
 * };
 *
 * // MyFactor::X1 == Pose3
 * // MyFactor::X2 == Point3
 * ```
 */
template <typename, typename...>
struct NoiseModelFactorAliases {};
template <typename T1>
struct NoiseModelFactorAliases<T1> {
  using X = T1;
  using X1 = T1;
};
template <typename T1, typename T2>
struct NoiseModelFactorAliases<T1, T2> {
  using X1 = T1;
  using X2 = T2;
};
template <typename T1, typename T2, typename T3>
struct NoiseModelFactorAliases<T1, T2, T3> {
  using X1 = T1;
  using X2 = T2;
  using X3 = T3;
};
template <typename T1, typename T2, typename T3, typename T4>
struct NoiseModelFactorAliases<T1, T2, T3, T4> {
  using X1 = T1;
  using X2 = T2;
  using X3 = T3;
  using X4 = T4;
};
template <typename T1, typename T2, typename T3, typename T4, typename T5>
struct NoiseModelFactorAliases<T1, T2, T3, T4, T5> {
  using X1 = T1;
  using X2 = T2;
  using X3 = T3;
  using X4 = T4;
  using X5 = T5;
};
template <typename T1, typename T2, typename T3, typename T4, typename T5,
          typename T6, typename... TExtra>
struct NoiseModelFactorAliases<T1, T2, T3, T4, T5, T6, TExtra...> {
  using X1 = T1;
  using X2 = T2;
  using X3 = T3;
  using X4 = T4;
  using X5 = T5;
  using X6 = T6;
};

// Both paths evaluate the same typed residual. Only the generic linearizer
// dispatches through unwhitenedError, so only it can honor an override.
template <typename Derived, bool Fixed>
struct ResidualDispatch : NoiseModelFactor {
  using NoiseModelFactor::NoiseModelFactor;
  using NoiseModelFactor::unwhitenedError;

  Vector unwhitenedError(const Values& x,
                         OptionalMatrixVecType H = nullptr) const override {
    return static_cast<const Derived&>(*this).unwhitenedErrorImpl(x, H);
  }
};

template <typename Derived>
struct ResidualDispatch<Derived, true> : ResidualDispatch<Derived, false> {
  using Parent = ResidualDispatch<Derived, false>;
  using Parent::Parent;
  using Parent::unwhitenedError;

  Vector unwhitenedError(const Values& x,
                         OptionalMatrixVecType H = nullptr) const final {
    return Parent::unwhitenedError(x, H);
  }
};

}  // namespace detail

/* ************************************************************************* */
/**
 * A convenient base class for creating your own NoiseModelFactor
 * with n variables.  To derive from this class, implement evaluateError().
 *
 * For example, a 2-way factor that computes the difference in x-translation
 * between a Pose3 and Point3 could be implemented like so:
 *
 * ~~~~~~~~~~~~~~~~~~~~{.cpp}
 * class MyFactor : public NoiseModelFactorT<Vector1, Pose3, Point3> {
 *  public:
 *   using Base = NoiseModelFactorT<Vector1, Pose3, Point3>;
 *   using Base::evaluateError;
 *
 *   MyFactor(Key poseKey, Key pointKey, const SharedNoiseModel& noiseModel)
 *       : Base(noiseModel, poseKey, pointKey) {}
 *
 *   Vector1 evaluateError(const Pose3& pose, const Point3& point,
 *                         OptionalJacobian<1, 6> Hpose,
 *                         OptionalJacobian<1, 3> Hpoint) const override {
 *     // Only compute t_H_T if the caller requests the pose Jacobian.
 *     Matrix36 t_H_T;  // Derivative of translation in pose tangent coordinates.
 *     const Point3 t = pose.translation(Hpose ? &t_H_T : nullptr);
 *
 *     // The derivative of t.x() is [1, 0, 0], selecting the first row
 *     // of t_H_T. The point contributes -point.x() to the residual.
 *     if (Hpose) *Hpose = t_H_T.row(0);
 *     if (Hpoint) *Hpoint = Matrix13{{-1., 0., 0.}};
 *     return Vector1(t.x() - point.x());
 *   }
 * };
 *
 * // Test the residual and both optional Jacobians with CppUnitLite.
 * TEST(NonlinearFactor, MyFactor) {
 *   MyFactor f(1, 2, noiseModel::Unit::Create(1));
 *   const Pose3 pose(Rot3::RzRyRx(0.1, 0.2, 0.3), Point3(1, 2, 3));
 *   const Point3 point(9, 7, 6);
 *   EXPECT_DOUBLES_EQUAL(-8., f.evaluateError(pose, point)(0), 1e-9);
 *
 *   // Request just the pose block, or skip it and request the point block.
 *   Matrix16 Hpose;
 *   Matrix13 Hpoint;
 *   f.evaluateError(pose, point, Hpose);
 *   f.evaluateError(pose, point, nullptr, &Hpoint);
 *
 *   // unwhitenedError fills one matrix per key in the factor's key order.
 *   Values values;
 *   values.insert(1, pose);
 *   values.insert(2, point);
 *   std::vector<Matrix> Hs(2);
 *   const Vector error = f.unwhitenedError(values, Hs);
 *   EXPECT_DOUBLES_EQUAL(-8., error(0), 1e-9);
 *   EXPECT(Hs[0].isApprox(Hpose));
 *   EXPECT(Hs[1].isApprox(Hpoint));
 *   EXPECT_CORRECT_FACTOR_JACOBIANS(f, values, 1e-5, 1e-5);
 * }
 * ~~~~~~~~~~~~~~~~~~~~
 *
 * These factors are templated on a values structure type. The values structures
 * are typically more general than just vectors, e.g., Rot3 or Pose3, which are
 * objects in non-linear manifolds (Lie groups).
 *
 * @tparam OutputVec The error-vector type. A fixed-size vector enables
 * direct linearization when all inputs have fixed tangent dimensions.
 * Use OptionalJacobian<M, D> outputs or the Jacobian<I> aliases in that
 * case. Dynamic dimensions, including NoiseModelFactorN, retain Matrix*.
 * Fully fixed factors must customize evaluateError, since direct linearization
 * calls it without going through unwhitenedError. The latter is final for
 * these factors. Move any residual or derivative adjustments into
 * evaluateError. Write each requested block in full and never retain a view
 * after the call.
 * @tparam ValueTypes The types of the variables connected to this factor, e.g.,
 * Pose3, Point3.
 */
template <class OutputVec, class... ValueTypes>
class NoiseModelFactorT
    : public detail::ResidualDispatch<
          NoiseModelFactorT<OutputVec, ValueTypes...>,
          internal::FixedSizeDimensions<OutputVec, ValueTypes...>::allFixed>,
      public detail::NoiseModelFactorAliases<ValueTypes...> {
 public:
  /// N is the number of variables (N-way factor)
  inline constexpr static auto N = sizeof...(ValueTypes);

 protected:
  using Base = NoiseModelFactor;
  using This = NoiseModelFactorT<OutputVec, ValueTypes...>;
  using Dimensions = internal::FixedSizeDimensions<OutputVec, ValueTypes...>;

 private:
  using Dispatch = detail::ResidualDispatch<This, Dimensions::allFixed>;
  friend struct detail::ResidualDispatch<This, false>;

 protected:
  /// All blocks must have fixed dimensions to write directly into the system.
  template <typename T>
  using JacobianFor =
      std::conditional_t<Dimensions::allFixed,
                         typename MakeOptionalJacobian<OutputVec, T>::type,
                         OptionalMatrixType>;

  /// @name SFINAE aliases
  /// @{

  template <typename From, typename To>
  using IsConvertible =
      typename std::enable_if<std::is_convertible<From, To>::value, void>::type;

  template <int I>
  using IndexIsValid = typename std::enable_if<(I >= 1) && (I <= N),
                                               void>::type;  // 1-indexed!

  template <typename Container>
  using ContainerElementType =
      typename std::decay<decltype(*std::declval<Container>().begin())>::type;
  template <typename Container>
  using IsContainerOfKeys = IsConvertible<ContainerElementType<Container>, Key>;

  /** A helper alias to check if a list of args
   * are all references to a matrix or not. It will be used
   * to choose the right overload of evaluateError.
   */
  template <typename Ret, typename... Args>
  using AreAllMatrixRefs =
      std::enable_if_t<(... && std::is_convertible<Args, Matrix&>::value), Ret>;

  template <typename Arg>
  using IsMatrixPointer = std::is_same<typename std::decay_t<Arg>, Matrix*>;

  template <typename Arg>
  using IsNullpointer =
      std::is_same<typename std::decay_t<Arg>, std::nullptr_t>;

  /** A helper alias to check if a list of args
   * are all pointers to a matrix or not. It will be used
   * to choose the right overload of evaluateError.
   */
  template <typename Ret, typename... Args>
  using AreAllMatrixPtrs =
      std::enable_if_t<(... && (IsMatrixPointer<Args>::value ||
                                IsNullpointer<Args>::value)),
                       Ret>;

  /// @}

  /* Like std::void_t, except produces `OptionalMatrixType` instead of
   * `void`. Used to expand fixed-type parameter-packs with same length as
   * ValueTypes. */
  template <typename T = void>
  using OptionalMatrixTypeT = Matrix*;

  /* Like std::void_t, except produces `Key` instead of `void`. Used to expand
   * fixed-type parameter-packs with same length as ValueTypes. */
  template <typename T>
  using KeyType = Key;

  /* Like std::void_t, except produces `Matrix` instead of
   * `void`. Used to expand fixed-type parameter-packs with same length as
   * ValueTypes. This helps in creating an evaluateError overload that accepts
   * Matrices instead of pointers to matrices */
  template <typename T = void>
  using MatrixTypeT = Matrix;

 public:
  /**
   * The type of the I'th template param can be obtained as ValueType<I>.
   * I is 1-indexed for backwards compatibility/consistency!  So for example,
   * ```
   * using Factor = NoiseModelFactorT<Vector, Pose3, Point3>;
   * Factor::ValueType<1>  // Pose3
   * Factor::ValueType<2>  // Point3
   * // Factor::ValueType<0> // ERROR!  Will not compile.
   * // Factor::ValueType<3> // ERROR!  Will not compile.
   * ```
   *
   * You can also use the shortcuts `X1`, ..., `X6` which are the same as
   * `ValueType<1>`, ..., `ValueType<6>` respectively (see
   * detail::NoiseModelFactorAliases).
   *
   * Note that, if your class is templated AND you want to use `ValueType<1>`
   * inside your class, due to dependent types you need the `template` keyword:
   * `typename MyFactor<T>::template ValueType<1>`.
   */
  template <int I, typename = IndexIsValid<I>>
  using ValueType =
      typename std::tuple_element<I - 1, std::tuple<ValueTypes...>>::type;

  /**
   * Jacobian argument for the I-th variable (one-based, like ValueType).
   * This is OptionalJacobian<M, D> when the residual and every input have
   * fixed dimensions, and Matrix* otherwise. Use this alias in templated
   * factors whose dimensions depend on their template arguments.
   */
  template <int I>
  using Jacobian = JacobianFor<ValueType<I>>;

 public:
  /// @name Constructors
  /// @{

  /// Default Constructor for I/O
  NoiseModelFactorT() {}

  /**
   * Constructor.
   * Example usage: NoiseModelFactorT(noise, key1, key2, ..., keyN)
   * @param noiseModel Shared pointer to noise model.
   * @param keys Keys for the variables in this factor, passed in as separate
   * arguments.
   */
  NoiseModelFactorT(const SharedNoiseModel& noiseModel,
                    KeyType<ValueTypes>... keys)
      : Dispatch(noiseModel, std::array<Key, N>{keys...}) {}

  /**
   * Constructor.
   * Example usage: `NoiseModelFactorT(noise, {key1, key2, ..., keyN})`
   * Example usage: `NoiseModelFactorT(noise, keys)` where keys is a
   * vector<Key>
   * @param noiseModel Shared pointer to noise model.
   * @param keys A container of keys for the variables in this factor.
   */
  template <typename CONTAINER = std::initializer_list<Key>,
            typename = IsContainerOfKeys<CONTAINER>>
  NoiseModelFactorT(const SharedNoiseModel& noiseModel, CONTAINER keys)
      : Dispatch(noiseModel, keys) {
    if (keys.size() != N) {
      throw std::invalid_argument(
          "NoiseModelFactorT: wrong number of keys given");
    }
  }

  /// @}

  ~NoiseModelFactorT() override {}

  /**
   * Return the I-th key in constructor order, using one-based indexing.
   * ```
   * MyFactor factor(10, 20, noiseModel::Unit::Create(1));
   * factor.key<1>();  // 10
   * factor.key<2>();  // 20
   * ```
   * In a derived class with a dependent base, use `this->template key<1>()`.
   */
  template <int I = 1>
  inline Key key() const {
    static_assert(I <= N, "Index out of bounds");
    return this->keys_[I - 1];
  }

  /// @name NoiseModelFactor methods
  /// @{

  /**
   * Linearize factors whose error and argument dimensions are all fixed to an
   * arbitrary-arity FixedJacobianFactor. Dynamic dimensions retain the generic
   * implementation.
   */
  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override {
    if constexpr (Dimensions::allFixed) {
      return linearizeFixed(values, std::index_sequence_for<ValueTypes...>{});
    } else {
      return NoiseModelFactor::linearize(values);
    }
  }

 private:
  // Evaluate directly into the column blocks of the augmented Jacobian.
  template <size_t... I>
  std::shared_ptr<GaussianFactor> linearizeFixed(
      const Values& values, std::index_sequence<I...>) const {
    if (!this->active(values)) return {};
    constexpr int M = Dimensions::M;
    const auto& model = this->noiseModel();
    if (model && model->dim() != M) {
      throw std::invalid_argument(
          "NoiseModelFactor: NoiseModel has dimension " +
          std::to_string(model->dim()) + " instead of " + std::to_string(M) +
          ".");
    }

    SharedDiagonal constrained;
    if (model && model->isConstrained()) {
      constrained =
          std::static_pointer_cast<noiseModel::Constrained>(model)->unit();
    }

    using Linear = FixedJacobianFactor<M, traits<ValueTypes>::dimension...>;
    auto factor = std::make_shared<Linear>(this->keys_, constrained);
    auto& system = factor->matrixObject();
    const OutputVec b = -evaluateError(
        values.at<ValueTypes>(this->keys_[I])...,
        JacobianFor<ValueTypes>(Eigen::Ref<Matrix>(system(I)))...);
    system(N).col(0) = b;
    assert(system.full().allFinite() &&
           "evaluateError left a non-finite residual or Jacobian entry");
    if (model && !model->isUnit()) model->WhitenSystem(system.full());
    return factor;
  }

 public:
  /**
   * Look up the variables in `Values` and call `evaluateError` for an active
   * factor. To request all Jacobians, pass a vector of N matrices by reference
   * or pointer, as in the MyFactor example above. Omit the vector to request
   * only the unwhitened residual.
   */
  using Dispatch::unwhitenedError;

  /// @}
  /// @name Virtual methods
  /// @{

  /**
   * Override `evaluateError` to finish implementing an n-way factor.
   *
   * Both the `x` and `H` arguments are written here as parameter packs, but
   * when overriding this method, you probably want to explicitly write them
   * out. For example, a NoiseModelFactorN<Pose3, Point3> implements
   * ```
   * Vector evaluateError(
   *     const Pose3& x1, const Point3& x2,
   *     OptionalMatrixType H1 = OptionalNone,
   *     OptionalMatrixType H2 = OptionalNone) const override { ... }
   * ```
   *
   * For fixed dimensions, override with OptionalJacobian arguments instead.
   * Expose the other overloads with using Base::evaluateError and omit default
   * arguments on the override. Existing callers can still pass Matrix pointers
   * or references. During fixed-size linearization, the views refer to the
   * final system. Write every requested coefficient, including structural
   * zeros, on every return path. For example, call `H->setZero()` before
   * filling only a few entries of a requested block. Debug builds check that
   * the residual and all Jacobians are finite before whitening.
   *
   * If any of the optional Matrix reference arguments are specified, it should
   * compute both the function evaluation and its derivative(s) in the requested
   * variables.
   *
   * @param x The values of the variables to evaluate the error for.  Passed in
   * as separate arguments.
   * @param[out] H The Jacobian with respect to each variable (optional).
   */
  virtual OutputVec evaluateError(const ValueTypes&... x,
                                  JacobianFor<ValueTypes>... H) const = 0;

  /** If all the optional arguments are matrices then redirect the call to
   * the one which takes pointers.
   * To get access to this version of the function from derived classes
   * one will need to use the "using" keyword and specify that like this:
   * public:
   *   using NoiseModelFactorT<list the value types here>::evaluateError;
   */
  Vector evaluateError(const ValueTypes&... x,
                       MatrixTypeT<ValueTypes>&... H) const {
    return evaluateError(x..., (&H)...);
  }

  /// @}
  /// @name Convenience method overloads
  /// @{

  /** No-Jacobians requested function overload.
   * This specializes the version below to avoid recursive calls since this is
   * commonly used.
   *
   * e.g. `const Vector error = factor.evaluateError(pose, point);`
   */
  inline Vector evaluateError(const ValueTypes&... x) const {
    return evaluateError(x..., JacobianFor<ValueTypes>()...);
  }

 private:
  // Check each supplied output against its own block, including rectangular
  // blocks. Leave full calls to the virtual and Matrix& overloads.
  template <typename... Args, size_t... I>
  static constexpr bool acceptsPartial(std::index_sequence<I...>) {
    if constexpr (sizeof...(Args) == 0 || sizeof...(Args) >= N) {
      return false;
    } else if constexpr (Dimensions::allFixed) {
      return (std::is_convertible_v<Args, Jacobian<I + 1>> && ...);
    } else {
      return (std::is_convertible_v<Args, Matrix&> && ...) ||
             (std::is_convertible_v<Args, Matrix*> && ...);
    }
  }

 public:
  /**
   * Request just the leading Jacobians. For example, both
   * `factor.evaluateError(pose, point, Hpose)` and
   * `factor.evaluateError(pose, point, &Hpose)` request only the pose block.
   * Fixed factors accept fixed or dynamic matrices, pointers and nulls.
   * Dynamic factors accept either matrix references or matrix pointers.
   */
  template <
      typename... Args,
      std::enable_if_t<
          acceptsPartial<Args...>(std::index_sequence_for<Args...>{}), int> = 0>
  Vector evaluateError(const ValueTypes&... x, Args&&... H) const {
    if constexpr (!Dimensions::allFixed &&
                  (std::is_convertible_v<Args, Matrix&> && ...)) {
      return evaluateError(x..., (&H)...);
    } else {
      return evaluateError(x..., std::forward<Args>(H)...,
                           Jacobian<sizeof...(Args) + 1>{});
    }
  }

  /// @}

 private:
  Vector unwhitenedErrorImpl(const Values& x, OptionalMatrixVecType H) const {
    return evaluateResidual(gtsam::index_sequence_for<ValueTypes...>{}, x, H);
  }

  /** Pack expansion with index_sequence template pattern, used to index into
   * `keys_` and `H`.
   *
   * Example: For `NoiseModelFactorT<Vector, Pose3, Point3>`, the call would
   * look like: `const Vector error = evaluateResidual(indices, values, H);`
   */
  template <std::size_t... Indices>
  inline Vector evaluateResidual(gtsam::index_sequence<Indices...>,  //
                                 const Values& x,
                                 OptionalMatrixVecType H = nullptr) const {
    if (this->active(x)) {
      if (H) {
        return evaluateError(x.at<ValueTypes>(this->keys_[Indices])...,
                             (*H)[Indices]...);
      } else {
        return evaluateError(x.at<ValueTypes>(this->keys_[Indices])...);
      }
    } else {
      return Vector::Zero(this->dim());
    }
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& boost::serialization::make_nvp(
        "NoiseModelFactor", boost::serialization::base_object<Base>(*this));
  }
#endif

 public:
  /// @name Shortcut functions `key1()` -> `key<1>()`
  /// @{

  inline Key key1() const { return key<1>(); }
  template <int I = 2>
  inline Key key2() const {
    static_assert(I <= N, "Index out of bounds");
    return key<2>();
  }
  template <int I = 3>
  inline Key key3() const {
    static_assert(I <= N, "Index out of bounds");
    return key<3>();
  }
  template <int I = 4>
  inline Key key4() const {
    static_assert(I <= N, "Index out of bounds");
    return key<4>();
  }
  template <int I = 5>
  inline Key key5() const {
    static_assert(I <= N, "Index out of bounds");
    return key<5>();
  }
  template <int I = 6>
  inline Key key6() const {
    static_assert(I <= N, "Index out of bounds");
    return key<6>();
  }

  /// @}

};  // \class NoiseModelFactorT

/**
 * @brief Noise model factor with N value types and dynamic-sized error vector
 *
 * @tparam ValueTypes
 */
template <class... ValueTypes>
using NoiseModelFactorN = NoiseModelFactorT<Vector, ValueTypes...>;

#define NoiseModelFactor1 NoiseModelFactorN
#define NoiseModelFactor2 NoiseModelFactorN
#define NoiseModelFactor3 NoiseModelFactorN
#define NoiseModelFactor4 NoiseModelFactorN
#define NoiseModelFactor5 NoiseModelFactorN
#define NoiseModelFactor6 NoiseModelFactorN
}  // namespace gtsam

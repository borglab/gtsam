/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    CustomFactor.h
 * @brief   Class to enable arbitrary factors with runtime swappable error function.
 * @author  Fan Jiang
 */

#pragma once

#include <gtsam/nonlinear/NonlinearFactor.h>

#include <functional>
#include <optional>

namespace gtsam {

using JacobianVector = std::vector<Matrix>;

class CustomFactor;

/// Jacobians handed to the Python callback, absent when only the error is wanted.
using OptionalJacobianVector = std::optional<std::reference_wrapper<JacobianVector>>;

/*
 * NOTE
 * ==========
 * pybind11 will invoke a copy if this is `JacobianVector &`, and modifications in Python will not be reflected.
 *
 * A `std::optional<std::reference_wrapper<JacobianVector>>` keeps reference semantics -- `JacobianVector` is
 * opaque (see `optional_jacobian_pybind.h`), so Python accesses the original vector and its writes
 * are visible in C++ -- while also telling pybind11 that the argument is nullable. A bare pointer does not:
 * pybind11 renders pointer arguments without `Optional`, so the generated stub claims the callback always
 * receives a `JacobianVector`, and a correct `if H is not None` guard gets reported as unreachable.
 */
using CustomErrorFunction = std::function<Vector(const CustomFactor &, const Values &, OptionalJacobianVector)>;

/**
 * Optional parameter VJP callback, with the contract of
 * NoiseModelFactor::parameterVjp. A missing callback or std::nullopt result
 * means the factor does not depend on the requested parameter tag. The tag is
 * passed by value so callbacks can retain it safely across language boundaries.
 */
using CustomParameterVjpFunction = std::function<std::optional<Vector>(
    const CustomFactor&, const Values&, ParameterTag, const Vector&)>;

/**
 * @brief Custom factor that takes a std::function as the error
 * @addtogroup nonlinear
 * \nosubgrouping
 *
 * This factor is mainly for creating custom factors in Python and MATLAB.
 * Both wrappers expose borrowed Values to the error callback without
 * enforcing C++ constness or extending the object's lifetime. The same rule
 * applies to the optional Python parameter VJP. Do not modify or retain the
 * borrowed Values; copy the data during the call if it is needed later.
 * This restriction does not prevent filling the supplied Jacobians.
 */
class GTSAM_EXPORT CustomFactor: public NoiseModelFactor {
protected:
  CustomErrorFunction error_function_;
  CustomParameterVjpFunction parameter_vjp_function_;

protected:

  using Base = NoiseModelFactor;
  using This = CustomFactor;

public:

  /**
   * Default Constructor for I/O
   */
  CustomFactor() = default;

  /**
   * Constructor
   * @param noiseModel shared pointer to noise model
   * @param keys keys of the variables
   * @param errorFunction the error functional
   * @param parameterVjpFunction optional unwhitened factor residual parameter VJP
   */
  CustomFactor(const SharedNoiseModel& noiseModel, const KeyVector& keys,
               const CustomErrorFunction& errorFunction,
               const CustomParameterVjpFunction& parameterVjpFunction = {})
      : Base(noiseModel, keys),
        error_function_(errorFunction),
        parameter_vjp_function_(parameterVjpFunction) {}

  /**
   * Invoke the error callback. If H is provided, fill its Jacobian blocks in
   * factor key order; otherwise compute only the residual.
   */
  Vector unwhitenedError(const Values &x, OptionalMatrixVecType H = nullptr) const override;

  /** Invoke the optional callback, or return std::nullopt when none is set. */
  std::optional<Vector> parameterVjp(
      const Values& values, const ParameterTag& parameter,
      const Vector& factorResidualCotangent) const override;

  /** print */
  void print(const std::string &s,
             const KeyFormatter &keyFormatter = DefaultKeyFormatter) const override;

  /**
   * Mark not sendable
   */
  bool sendable() const override {
    return false;
  }

private:

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template<class ARCHIVE>
  void serialize(ARCHIVE &ar, const unsigned int /*version*/) {
    ar & boost::serialization::make_nvp("CustomFactor",
                                        boost::serialization::base_object<Base>(*this));
  }
#endif
};

}

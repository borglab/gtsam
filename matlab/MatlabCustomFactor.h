/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file  MatlabCustomFactor.h
 * @brief Custom MATLAB type for GTSAM CustomFactor
 * @author Frank Dellaert
 */

#pragma once

#include <gtsam/nonlinear/CustomFactor.h>

#include <stdexcept>

#ifdef GTSAM_USE_TBB
#include <tbb/global_control.h>
#endif

// On Apple LP64, size_t and uint64_t are distinct C++ types. The develop
// MATLAB support omits unwrap<size_t> under __LP64__ on the assumption that
// they are aliases, leaving size_t arguments without a caster on macOS.
#if defined(__APPLE__) && defined(__LP64__)
template <>
mxArray* wrap<size_t>(const size_t& value) {
  mxArray* result = scalar(mxUINT32OR64_CLASS);
  *reinterpret_cast<size_t*>(mxGetData(result)) = value;
  return result;
}

template <>
size_t unwrap<size_t>(const mxArray* array) {
  checkScalar(array, "unwrap<size_t>");
  return myGetScalar<size_t>(array);
}
#endif

namespace gtsam {

/**
 * MATLAB-only adapter for gtsam::CustomFactor.
 *
 * The core GTSAM CustomFactor stores a C++ callback. For MATLAB we cannot
 * store a raw mxArray* or function handle directly inside the factor because
 * the factor can outlive temporary MATLAB objects and can be copied by the
 * optimizer. Instead, the MATLAB layer registers the callback in a MATLAB-side
 * registry, passes only a numeric callback ID into C++, and this class calls
 * back into MATLAB through that registry when error() or linearize() requests
 * factor evaluation.
 */
class MatlabCustomFactor : public CustomFactor {
 private:
  /// Stable registry key owned by the MATLAB toolbox.
  size_t callback_id_;

#ifdef GTSAM_USE_TBB
  // MATLAB callback execution is not a good place to discover hidden
  // parallelism bugs. Serializing CustomFactor callback execution keeps the
  // MATLAB path predictable while debugging wrapper issues.
  std::shared_ptr<tbb::global_control> tbb_serial_guard_;
#endif

  static std::string registryFunctionName() {
    return "gtsam.customFactorRegistry";
  }

  static void destroyCallbackArgs(mxArray** args, size_t count) {
    for (size_t i = 0; i < count; ++i) {
      if (args[i]) {
        mxDestroyArray(args[i]);
      }
    }
  }

  Vector invokeCallback(const Values& values, JacobianVector* jacobians) const {
    // Call back into MATLAB through a single registry entry point:
    //   gtsam.customFactorRegistry('invoke', callbackId, values)
    // The registry owns the original MATLAB function handle and the MATLAB
    // CustomFactor proxy object, so C++ never needs to manufacture a MATLAB
    // object for `this`.
    //
    // GTSAM calls this bridge to score a CustomFactor (one MATLAB output:
    // residual) or to linearize it (two outputs: residual and Jacobians).
    // In both cases, the callback gets a gtsam.Values proxy for the exact
    // Values supplied by GTSAM, rather than a copy of the full state.
    //
    // This is simpler than the Python version (python/gtsam/preamble/custom.h).
    // That version needs a custom pybind11 type caster to intercept the Values
    // argument. Here we build the MATLAB arguments directly. wrap_shared_ptr
    // already knows how to make a gtsam.Values proxy from a shared_ptr, so we
    // pass it the original address with a deleter that does nothing. Releasing
    // the proxy won't delete GTSAM's Values, and keeping the proxy won't keep
    // those Values alive.
    //
    // The MATLAB proxy exposes mutable methods, so the const_cast does not
    // enforce read-only access. The callback must neither modify the Values
    // nor save the proxy for use after it returns. Copy the state explicitly
    // with gtsam.Values(values) during the call if a snapshot is needed.
    mxArray* args[4] = {
        mxCreateString(registryFunctionName().c_str()),
        mxCreateString("invoke"),
        wrap<size_t>(callback_id_),
        wrap_shared_ptr(std::shared_ptr<Values>(const_cast<Values*>(&values),
                                               [](Values*) {}),
                        "gtsam.Values", false),
    };

    mxArray* outputs[2] = {nullptr, nullptr};
    mxArray* callbackException = mexCallMATLABWithTrap(
        jacobians ? 2 : 1, outputs, 4, args, "feval");
    destroyCallbackArgs(args, 4);

    if (callbackException || !outputs[0] || (jacobians && !outputs[1])) {
      const bool callbackFailed = callbackException != nullptr;
      if (callbackException) {
        mxDestroyArray(callbackException);
      }
      destroyCallbackArgs(outputs, 2);
      throw std::runtime_error(
          callbackFailed
              ? "MATLAB CustomFactor callback invocation failed."
              : "MATLAB CustomFactor callback returned missing outputs.");
    }

    // The registry returns the residual as the first output in both calling
    // modes. Validate the dimension here so MATLAB callback bugs fail close to
    // the wrapper boundary rather than later in the optimizer.
    Vector error = unwrap<Vector>(outputs[0]);
    if (error.size() != static_cast<Eigen::Index>(this->dim())) {
      mxDestroyArray(outputs[0]);
      if (outputs[1]) {
        mxDestroyArray(outputs[1]);
      }
      mexErrMsgIdAndTxt(
          "gtsam:CustomFactor:invalidResidual",
          "CustomFactor callback returned a residual with the wrong dimension.");
    }

    if (jacobians) {
      // MATLAB must return one Jacobian block per key, in factor key order.
      // Using a cell array keeps the MATLAB side simple and matches existing
      // wrapper conventions for heterogeneous matrix outputs.
      if (!mxIsCell(outputs[1])) {
        mxDestroyArray(outputs[0]);
        mxDestroyArray(outputs[1]);
        mexErrMsgIdAndTxt(
            "gtsam:CustomFactor:invalidJacobians",
            "CustomFactor callback must return Jacobians as a cell array.");
      }

      const size_t expected = this->keys().size();
      if (mxGetNumberOfElements(outputs[1]) != expected) {
        mxDestroyArray(outputs[0]);
        mxDestroyArray(outputs[1]);
        mexErrMsgIdAndTxt(
            "gtsam:CustomFactor:invalidJacobianCount",
            "CustomFactor callback returned the wrong number of Jacobian blocks.");
      }

      jacobians->resize(expected);
      for (size_t i = 0; i < expected; ++i) {
        const mxArray* cell = mxGetCell(outputs[1], i);
        if (!cell) {
          mxDestroyArray(outputs[0]);
          mxDestroyArray(outputs[1]);
          mexErrMsgIdAndTxt(
              "gtsam:CustomFactor:emptyJacobian",
              "CustomFactor callback returned an empty Jacobian block.");
        }
        (*jacobians)[i] = unwrap<Matrix>(cell);
      }
    }

    mxDestroyArray(outputs[0]);
    if (outputs[1]) {
      mxDestroyArray(outputs[1]);
    }

    return error;
  }

 public:
  /**
   * Construct a MATLAB-backed CustomFactor.
   *
   * @param noiseModel Shared noise model used by the factor.
   * @param keys Factor keys in callback Jacobian order.
   * @param callbackId Registry ID previously allocated in MATLAB.
   */
  MatlabCustomFactor(const noiseModel::Base::shared_ptr& noiseModel,
                     const KeyVector& keys, size_t callbackId)
      : CustomFactor(
            noiseModel, keys,
            [callbackId](const CustomFactor& factor, const Values& values,
                         OptionalJacobianVector jacobians) {
              const auto& matlabFactor =
                  static_cast<const MatlabCustomFactor&>(factor);
              return matlabFactor.invokeCallback(
                  values, jacobians ? &jacobians->get() : nullptr);
            }),
        callback_id_(callbackId)
#ifdef GTSAM_USE_TBB
        ,
        tbb_serial_guard_(std::make_shared<tbb::global_control>(
            tbb::global_control::max_allowed_parallelism, 1))
#endif
  {
    // Keep the mex module loaded for the rest of the MATLAB session once a
    // MATLAB CustomFactor exists. Without this, MATLAB can unload the wrapper
    // while callback-backed factors are still reachable through optimizer-owned
    // C++ objects, which caused unload-time crashes during debugging.
    mexLock();
  }

  ~MatlabCustomFactor() override = default;
};

}  // namespace gtsam

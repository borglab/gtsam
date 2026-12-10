/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file  custom.h
 * @brief Custom pybind11 type casters for GTSAM types
 * @author Frank Dellaert
 */

namespace pybind11::detail {

/**
 * Let a Python CustomFactor read the same Values that GTSAM uses.
 *
 * When Python runs CustomFactor(noise, keys, f), pybind11 needs to turn
 * the Python function f into the std::function that CustomFactor stores.
 * The type caster below tells pybind11 how to make that conversion.
 * pybind11 calls load() during that constructor call, but does not call f.
 * load() stores a C++ lambda that will call f when GTSAM needs the residual.
 *
 * GTSAM calls that lambda from CustomFactor::unwhitenedError():
 * - graph.error(values) asks each active factor for its residual to score
 *   the current values. Python gets f(factor, values, None).
 * - graph.linearize(values) asks each active factor for its residual and
 *   Jacobians to build the linear system. Python gets f(factor, values, H)
 *   and fills the Jacobian blocks in H.
 *
 * For example, one Gauss-Newton iteration linearizes at the current Values,
 * solves for a step, then scores the updated Values. That calls f with H
 * first and with None afterward. The optional parameter VJP callback uses
 * this same adapter when CustomFactor::parameterVjp() is called, with a
 * parameter tag and residual cotangent in place of H.
 *
 * Each time the lambda calls Python, the standard pybind11 adapter would
 * otherwise have to convert the C++ const Values& and could copy the whole
 * object if it has no Python wrapper yet. Instead, our lambda passes a
 * Python gtsam.Values that borrows the address. The standard adapter sees
 * a Python object already and only converts the other arguments and result.
 * The borrowed wrapper neither extends the C++ object's lifetime nor
 * enforces const. Do not save it for later or write through it. To keep an
 * independent snapshot, call gtsam.Values(values) before returning.
 */
template <typename Return, typename... Args>
struct type_caster<std::function<Return(const gtsam::CustomFactor&,
                                        const gtsam::Values&, Args...)>> {
  using ErrorCallback = std::function<Return(const gtsam::CustomFactor&,
                                             const gtsam::Values&, Args...)>;
  // Same callable shape, but its second argument needs no C++-to-Python
  // conversion: the lambda below provides the Python object directly.
  using BorrowedCallback =
      std::function<Return(const gtsam::CustomFactor&, object, Args...)>;
  // This alias only tells pybind11 what type names to show in the Python
  // signature. It does not control how callback arguments are passed.
  using Signature = std::function<Return(
      const gtsam::CustomFactor&, std::reference_wrapper<const gtsam::Values>,
      Args...)>;

  // source is f from CustomFactor(noise, keys, f).
  bool load(handle source, bool convert) {
    make_caster<BorrowedCallback> caster;
    if (!caster.load(source, convert)) return false;
    // load() reports success and stores its result in the standard caster's
    // own protected value member. cast_op uses that caster's conversion
    // operator so we can move the result into callback. Below we wrap it in
    // a lambda and store that lambda in this caster's separate value member.
    auto callback = cast_op<BorrowedCallback&&>(std::move(caster));
    if (callback) {
      // PYBIND11_TYPE_CASTER below declares this member as ErrorCallback value.
      // After load() succeeds, pybind11 reads it through the conversion
      // operator supplied by that same macro and passes it to CustomFactor.
      value = [callback = std::move(callback)](
                  const gtsam::CustomFactor& factor,
                  const gtsam::Values& values, Args... args) -> Return {
        // GTSAM has requested a residual (possibly with Jacobians) or a
        // parameter VJP. Take the interpreter lock before wrapping Values.
        gil_scoped_acquire lock;
        return callback(factor,
                        pybind11::cast(&values, return_value_policy::reference),
                        std::forward<Args>(args)...);
      };
    }
    return true;
  }

  // This cast() goes the other way: it exposes a whole C++ callback as a
  // Python callable. The current bindings only take callbacks as constructor
  // arguments, so they use load() and do not call this method.
  template <typename Function>
  static handle cast(Function&& callback, return_value_policy policy, handle) {
    if (!callback) return none().release();
    return cpp_function(std::forward<Function>(callback), policy).release();
  }

  // The macro declares value and tells pybind11 how to extract that C++
  // callback for the constructor. It also sets the displayed signature.
  PYBIND11_TYPE_CASTER(ErrorCallback, make_caster<Signature>::name);
};

}  // namespace pybind11::detail

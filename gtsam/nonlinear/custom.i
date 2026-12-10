//*************************************************************************
// Custom Factor wrapping
//*************************************************************************

namespace gtsam {

#include <gtsam/nonlinear/CustomFactor.h>
virtual class CustomFactor : gtsam::NoiseModelFactor {
  /*
   * This binding is for Python. MATLAB exposes CustomFactor through its
   * separate MatlabCustomFactor bridge and MATLAB callback registry.
   */
  CustomFactor();
  /*
   * In both the error and optional parameter VJP callbacks, v borrows the
   * C++ Values without copying. Read it only during the callback. Mutating it
   * alters solver state; retaining it can lead to invalid memory access.
   * To keep an independent copy, use gtsam.Values(v) inside the callback.
   *
   * Example:
   * ```
   * def error_func(this: CustomFactor, v: gtsam.Values, H: List[np.ndarray]):
   *    <calculated error>
   *    if not H is None:
   *        <calculate the Jacobian>
   *        H[0] = J1 # 2-d numpy array for a Jacobian block
   *        H[1] = J2
   *        ...
   *    return error # 1-d numpy array
   *
   * cf = CustomFactor(noise_model, keys, error_func)
   * ```
   */
  CustomFactor(const gtsam::SharedNoiseModel& noiseModel,
               const gtsam::KeyVector& keys,
               const gtsam::CustomErrorFunction& errorFunction);
  CustomFactor(const gtsam::SharedNoiseModel& noiseModel,
               const gtsam::KeyVector& keys,
               const gtsam::CustomErrorFunction& errorFunction,
               const gtsam::CustomParameterVjpFunction& parameterVjpFunction);

  void print(string s = "",
             gtsam::KeyFormatter keyFormatter = gtsam::DefaultKeyFormatter);
};

}

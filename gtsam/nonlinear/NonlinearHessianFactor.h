/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file NonlinearHessianFactor.h
 * @brief Nonlinear least squares with directly accumulated normal equations.
 * @author GTSAM contributors
 */
#pragma once

#include <gtsam/base/SymmetricBlockMatrix.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

namespace gtsam {

/**
 * A factor that accumulates normal equations without storing a tall Jacobian.
 * Inspired by Kenji Koide's integrated scan matching factors in gtsam_points.
 * Derived classes implement dim() and evaluateHessian().
 */
class GTSAM_EXPORT NonlinearHessianFactor : public NonlinearFactor {
 private:
  double informationScale_;

 protected:
  /**
   * Construct a factor with a common weight for all its observations.
   * @param keys Distinct variable keys in tangent block order.
   * @param informationScale Positive finite multiplier of the squared error.
   * @throws std::invalid_argument if the scale is nonpositive or nonfinite.
   */
  explicit NonlinearHessianFactor(const KeyVector& keys,
                                  double informationScale = 1.0);

  /**
   * Set the information multiplier before adding this factor to a solver.
   * This does not invalidate cached linearizations.
   * @param informationScale Positive finite multiplier of the squared error.
   * @throws std::invalid_argument for nonpositive or nonfinite weights.
   */
  void setInformationScale(double informationScale);

  /**
   * Return the sum of squared whitened residuals, before scaling or halving.
   * @param values Linearization point.
   * @param system When non-null, accumulate J'J in the upper triangle and
   * J'r in the last column for residuals r(x retract d) approximated by r(x) + Jd.
   * The zero-initialized blocks follow keys() and their tangent dimensions.
   * Leave the last diagonal entry to the base class. For error-only calls
   * this pointer is null and no derivatives are needed.
   */
  virtual double evaluateHessian(const Values& values,
                                 SymmetricBlockMatrix* system) const = 0;

 public:
  /// Return the multiplier applied to the entire quadratic model.
  double informationScale() const { return informationScale_; }

  /// Compare keys and information scales, leaving observation checks to subclasses.
  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override;

  /// Return half the scaled squared residual norm, or zero when inactive.
  double error(const Values& values) const final;

  /// Return the scaled HessianFactor with linear term -J'r, or null when inactive.
  std::shared_ptr<GaussianFactor> linearize(const Values& values) const final;
};

}  // namespace gtsam

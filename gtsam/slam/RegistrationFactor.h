/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file RegistrationFactor.h
 * @brief Batch registration of fixed 3D point correspondences.
 * @author inuex35
 */
#pragma once

#include <gtsam/base/Testable.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <gtsam/base/MatrixSerialization.h>
#include <boost/serialization/vector.hpp>
#endif

#include <vector>

namespace gtsam {

/**
 * Registers a source frame to a variable or fixed target frame.
 * Both poses map local points into world coordinates. Each match contributes
 * 0.5 * r' W r with r = target_T_source * source - target. The caller supplies
 * matches and target-frame information matrices, which stay fixed.
 * An optional kernel replaces each quadratic cost with loss(sqrt(r' W r)).
 * Each linearization recomputes one scalar weight per correspondence, shared
 * by all three coordinates regardless of the kernel's reweight scheme.
 * No correspondence search or covariance update takes place in this factor.
 * Small negative eigenvalues within the numerical tolerance are projected to
 * zero; indefinite information outside that tolerance is rejected.
 */
class GTSAM_EXPORT RegistrationFactor : public NonlinearFactor {
 public:
  /// Target and source points in key order, with a positive semidefinite
  /// weight.
  struct Correspondence {
    Point3 target;                              ///< Point in the target frame.
    Point3 source;                              ///< Point in the source frame.
    Matrix3 information = Matrix3::Identity();  ///< Weight in the target frame.

#if GTSAM_ENABLE_BOOST_SERIALIZATION
   private:
    friend class boost::serialization::access;
    template <class Archive>
    void serialize(Archive& ar, const unsigned int /*version*/) {
      ar & BOOST_SERIALIZATION_NVP(target);
      ar & BOOST_SERIALIZATION_NVP(source);
      ar & BOOST_SERIALIZATION_NVP(information);
    }
#endif
  };

  /// Ordered batch of matches.
  using Correspondences = std::vector<Correspondence>;

  /// Shared loss function applied independently to each match.
  using Kernel = std::shared_ptr<const noiseModel::mEstimator::Base>;

  /**
   * Register two variable poses.
   * @param targetKey Key of world_T_target.
   * @param sourceKey Key of world_T_source.
   * @param correspondences Nonempty batch of finite matches.
   * @param kernel Optional loss on each Mahalanobis distance. A null pointer
   * selects ordinary weighted least squares.
   * @throws std::invalid_argument for equal keys, empty or nonfinite data,
   * or information matrices that are not symmetric positive semidefinite.
   */
  RegistrationFactor(Key targetKey, Key sourceKey,
                     Correspondences correspondences, Kernel kernel = nullptr);

  /**
   * Register a variable source pose to a known target pose.
   * @param fixedTargetPose Constant world_T_target.
   * @param sourceKey Key of world_T_source.
   * @param correspondences Nonempty batch of finite matches.
   * @param kernel Optional loss on each Mahalanobis distance. A null pointer
   * selects ordinary weighted least squares.
   * @throws std::invalid_argument for empty or nonfinite matches or information
   * matrices that are not symmetric positive semidefinite.
   */
  RegistrationFactor(const Pose3& fixedTargetPose, Key sourceKey,
                     Correspondences correspondences, Kernel kernel = nullptr);

  /// Return the number of residual coordinates before weighting.
  size_t dim() const override { return 3 * correspondences_.size(); }

  /// Sum the individual correspondence costs.
  double error(const Values& values) const override;

  /// Accumulate the Gauss-Newton system directly into a HessianFactor.
  std::shared_ptr<GaussianFactor> linearize(
      const Values& values) const override;

  /// Copy this factor and its measurements.
  NonlinearFactor::shared_ptr clone() const override;

  /// Compare keys, target pose, kernel and ordered measurements.
  bool equals(const NonlinearFactor& other, double tol = 1e-9) const override;

  /// Print keys, match count and the fixed target pose when applicable.
  void print(const std::string& s = "", const KeyFormatter& formatter =
                                            DefaultKeyFormatter) const override;

 private:
  Pose3 fixedTargetPose_;
  Correspondences correspondences_;
  Kernel kernel_;

  Pose3 relativePose(const Values& values,
                     OptionalJacobian<6, 6> Htarget = {}) const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  // Only Boost may construct an empty factor while loading an archive.
  RegistrationFactor() = default;

  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/) {
    ar & boost::serialization::make_nvp(
             "NonlinearFactor",
             boost::serialization::base_object<NonlinearFactor>(*this));
    ar & BOOST_SERIALIZATION_NVP(fixedTargetPose_);
    ar & BOOST_SERIALIZATION_NVP(correspondences_);
    ar & BOOST_SERIALIZATION_NVP(kernel_);
  }
#endif
};

template <>
struct traits<RegistrationFactor> : public Testable<RegistrationFactor> {};

}  // namespace gtsam

/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file  BetweenFactorUnit3.h
 *  @brief Factor for Unit3 between-constraint
 **/
#pragma once

#include <gtsam/geometry/Unit3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/base/Vector.h>

namespace gtsam {

/**
 * A factor for constraining the "between" relationship of two Unit3 variables.
 *
 * For Unit3, the "between" concept is: the 2D tangent vector at p1 pointing toward p2,
 * which is Unit3::errorVector(p1, p2).
 *
 * The measured_ Unit3 represents the expected direction of p2 (as seen from the origin).
 * The error is: errorVector(p1, p2) - errorVector(p1, measured_)
 *
 * When p2 = measured_, the error is zero.
 * When measured_ = Unit3([1,0,0]) (identity), this acts as a random walk constraint
 * encouraging p2 ≈ p1.
 *
 * @ingroup slam
 */
class BetweenFactorUnit3 : public NoiseModelFactorT<Vector2, Unit3, Unit3> {
 private:
  typedef BetweenFactorUnit3 This;
  typedef NoiseModelFactorT<Vector2, Unit3, Unit3> Base;

  Unit3 measured_;  ///< The expected direction of p2

 public:
  // Provide access to the Matrix& version of evaluateError:
  using Base::evaluateError;

  /// @name Standard Constructors
  /// @{

  /** Default constructor - only use for serialization */
  BetweenFactorUnit3() {}

  /**
   * Constructor
   * @param key1 Key of the first Unit3 variable
   * @param key2 Key of the second Unit3 variable
   * @param measured The expected direction of p2 (as Unit3)
   * @param model Noise model (2D)
   */
  BetweenFactorUnit3(Key key1, Key key2, const Unit3& measured,
                     const SharedNoiseModel& model)
      : Base(model, key1, key2), measured_(measured) {}

  /// @}
  ~BetweenFactorUnit3() override {}

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return gtsam::NonlinearFactor::shared_ptr(new This(*this));
  }

  /// @name Testable
  /// @{

  /// print with optional string
  void print(const std::string& s = "",
             const KeyFormatter& keyFormatter = DefaultKeyFormatter) const override {
    std::cout << s << "BetweenFactorUnit3(" << keyFormatter(this->key1()) << ","
              << keyFormatter(this->key2()) << ")\n";
    measured_.print("  measured: ");
    this->noiseModel_->print("  noise model: ");
  }

  /// assert equality up to a tolerance
  bool equals(const NonlinearFactor& expected, double tol = 1e-9) const override {
    const This* e = dynamic_cast<const This*>(&expected);
    return e != nullptr && Base::equals(*e, tol) &&
           measured_.equals(e->measured_, tol);
  }

  /// @}
  /// @name NoiseModelFactorN methods
  /// @{

  /**
   * Evaluate error.
   *
   * error = errorVector(p1, p2) - errorVector(identity, measured_)
   *
   * For measured_ = Unit3(1,0,0) (the identity direction) the second term is
   * zero, so this reduces to the random-walk residual errorVector(p1, p2),
   * which is zero when p2 == p1.
   */
  Vector2 evaluateError(const Unit3& p1, const Unit3& p2,
                        OptionalMatrixType H1, OptionalMatrixType H2) const override {
    Matrix22 H1_f, H2_f;
    const Vector2 f =
        p1.errorVector(p2, H1 ? &H1_f : nullptr, H2 ? &H2_f : nullptr);

    // Expected change, expressed in the canonical tangent basis at identity.
    static const Unit3 identity(Point3(1, 0, 0));
    const Vector2 z = identity.errorVector(measured_);

    if (H1) *H1 = H1_f;
    if (H2) *H2 = H2_f;

    return f - z;
  }

  /// @}
  /// @name Standard interface
  /// @{

  /// return the measurement
  const Unit3& measured() const { return measured_; }

  /// @}

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /** Serialization function */
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measured_);
  }
#endif
};  // \class BetweenFactorUnit3

}  // namespace gtsam

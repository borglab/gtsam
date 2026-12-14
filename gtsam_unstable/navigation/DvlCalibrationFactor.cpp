/// @file DvlCalibrationFactor.cpp
#include <gtsam_unstable/navigation/DvlCalibrationFactor.h>

namespace gtsam {

DvlCalibrationFactor::DvlCalibrationFactor(Key key, const Vector3& velocity,
                                           const Vector3& omega,
                                           const Vector3& measured,
                                           const SharedNoiseModel& model)
    : Base(model, key),
      velocity_(velocity),
      omega_(omega),
      measured_(measured) {}

Vector3 DvlCalibrationFactor::evaluateError(const Pose3& mount,
                                            OptionalMatrixType H) const {
  const auto& rotation = mount.rotation();
  const Vector3 predicted =
      rotation.unrotate(velocity_ + omega_.cross(mount.translation()));
  if (H) {
    // Pose3 right perturbations express both blocks in sensor axes.
    H->resize(3, 6);
    H->leftCols<3>() = skewSymmetric(predicted);
    H->rightCols<3>() = skewSymmetric(rotation.unrotate(omega_));
  }
  return predicted - measured_;
}

}  // namespace gtsam

/// @file DvlCalibrationFactor.cpp
#include <gtsam/navigation/BodyVelocityFactor.h>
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
  // The velocity is already in body axes, so the body pose is the identity.
  return BodyVelocityFactor::SensorVelocity(Pose3(), velocity_, omega_, mount,
                                            {}, {}, H) -
         measured_;
}

}  // namespace gtsam

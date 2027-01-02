/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   BarometricFactor.cpp
 *  @author Peter Milani
 *  @brief  Implementation file for Barometric factor
 *  @date   December 16, 2021
 **/

#include "BarometricFactor.h"

using namespace std;

namespace gtsam {

//***************************************************************************
void BarometricFactor::print(const string& s,
                             const KeyFormatter& keyFormatter) const {
    cout << (s.empty() ? "" : s + " ") << "Barometric Factor on "
         << keyFormatter(key<1>()) << "Barometric Bias on "
         << keyFormatter(key<2>()) << "\n";

    cout << "  Baro measurement: " << nT_ << "\n";
    noiseModel_->print("  noise model: ");
}

//***************************************************************************
bool BarometricFactor::equals(const NonlinearFactor& expected,
                              double tol) const {
    const This* e = dynamic_cast<const This*>(&expected);
    return e != nullptr && Base::equals(*e, tol) &&
           traits<double>::Equals(nT_, e->nT_, tol);
}

//***************************************************************************
Vector1 BarometricFactor::evaluateError(const Pose3& p, const double& bias,
                                        OptionalJacobian<1, 6> H,
                                        OptionalJacobian<1, 1> H2) const {
  double altitude;
  if (H) {
    Matrix36 Dtranslation;
    altitude = p.translation(Dtranslation).z();
    *H = Dtranslation.row(2);
  } else {
    altitude = p.z();
  }
  if (H2) H2->setIdentity();
  return Vector1(altitude + bias - nT_);
}

}  // namespace gtsam

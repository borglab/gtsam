/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file Cal3Fisheye.cpp
 * @date Apr 8, 2020
 * @author ghaggin
 * @author Varun Agrawal
 */

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/RadialInverse-inl.h>

#include <algorithm>
#include <cmath>

namespace gtsam {

/* ************************************************************************* */
Vector9 Cal3Fisheye::vector() const {
  return Vector9{fx_, fy_, s_, u0_, v0_, k1_, k2_, k3_, k4_};
}

/* ************************************************************************* */
double Cal3Fisheye::Scaling(double r) {
  static constexpr double threshold = 1e-8;
  if (r > threshold || r < -threshold) {
    return atan(r) / r;
  } else {
    // Taylor expansion close to 0
    double r2 = r * r, r4 = r2 * r2;
    return 1.0 - r2 / 3 + r4 / 5;
  }
}

/* ************************************************************************* */
Point2 Cal3Fisheye::uncalibrate(const Point2& p, OptionalJacobian<2, 9> H1,
                                OptionalJacobian<2, 2> H2) const {
  const double xi = p.x(), yi = p.y(), zi = 1;
  const double r2 = xi * xi + yi * yi, r = sqrt(r2);
  const double t = atan2(r, zi);
  const double t2 = t * t, t4 = t2 * t2, t6 = t2 * t4, t8 = t4 * t4;
  Vector5 K{1, k1_, k2_, k3_, k4_}, T{1, t2, t4, t6, t8};
  const double scaling = Scaling(r);
  const double s = scaling * K.dot(T);
  const double xd = s * xi, yd = s * yi;
  Point2 uv(fx_ * xd + s_ * yd + u0_, fy_ * yd + v0_);

  Matrix2 DK;
  if (H1 || H2) DK = Matrix2{{fx_, s_}, {0.0, fy_}};

  // Derivative for calibration parameters (2 by 9)
  if (H1) {
    // order: fx, fy, s, u0, v0
    Matrix25 DR1{{xd, 0.0, yd, 1.0, 0.0}, {0.0, yd, 0.0, 0.0, 1.0}};

    // order: k1, k2, k3, k4
    Matrix24 DR2;
    auto T4 = T.tail<4>().transpose();
    DR2 << xi * T4, yi * T4;
    *H1 << DR1, DK * scaling * DR2;
  }

  // Derivative for points in intrinsic coords (2 by 2)
  if (H2) {
    if (r2==0) {
      *H2 = DK;
    } else {
      const double dtd_dt =
          1 + 3 * k1_ * t2 + 5 * k2_ * t4 + 7 * k3_ * t6 + 9 * k4_ * t8;
      const double R2 = r2 + zi*zi;
      const double dt_dr = zi / R2;
      const double rinv = 1 / r;
      const double dr_dxi = xi * rinv;
      const double dr_dyi = yi * rinv;
      const double dtd_dr = dtd_dt * dt_dr;
  
      const double c2 = dr_dxi * dr_dxi;
      const double s2 = dr_dyi * dr_dyi;
      const double cs = dr_dxi * dr_dyi;

      const double dxd_dxi = dtd_dr * c2 + s * (1 - c2);
      const double dxd_dyi = (dtd_dr - s) * cs;
      const double dyd_dxi = dxd_dyi;
      const double dyd_dyi = dtd_dr * s2 + s * (1 - s2);

      Matrix2 DR{{dxd_dxi, dxd_dyi}, {dyd_dxi, dyd_dyi}};

      *H2 = DK * DR;
    }
  }

  return uv;
}

/* ************************************************************************* */
Point2 Cal3Fisheye::calibrate(const Point2& uv, OptionalJacobian<2, 9> Dcal,
                              OptionalJacobian<2, 2> Dp) const {
  const double yd = (uv.y() - v0_) / fy_;
  const double xd = (uv.x() - s_ * yd - u0_) / fx_;
  const double d = std::hypot(xd, yd);
  double theta = d;
  if (k1_ != 0 || k2_ != 0 || k3_ != 0 || k4_ != 0) {
    // Near the horizon tan(theta) amplifies small angular errors.
    const double scale = std::max(std::abs(fx_) + std::abs(s_), std::abs(fy_));
    theta = internal::invertRadial<4>(
        d, {k1_, k2_, k3_, k4_}, std::min(0.25 * tol_ / scale, 1e-13 * d),
        M_PI_2);
  }
  if (!(theta < M_PI_2))
    throw std::runtime_error("Cal3Fisheye::calibrate outside front hemisphere");

  const Point2 pi = Point2(xd, yd) * (d > 0 ? std::tan(theta) / d : 1.0);
  if (!((uncalibrate(pi) - uv).norm() < tol_))
    throw std::runtime_error("Cal3Fisheye::calibrate exceeds pixel tolerance");

  calibrateJacobians<Cal3Fisheye, dimension>(*this, pi, Dcal, Dp);

  return pi;
}

/* ************************************************************************* */
std::ostream& operator<<(std::ostream& os, const Cal3Fisheye& cal) {
  os << (Cal3&)cal;
  os << ", k1: " << cal.k1() << ", k2: " << cal.k2() << ", k3: " << cal.k3()
     << ", k4: " << cal.k4();
  return os;
}

/* ************************************************************************* */
void Cal3Fisheye::print(const std::string& s) const {
  gtsam::print((Matrix)K(), s + ".K");
  gtsam::print(Vector(k()), s + ".k");
}

/* ************************************************************************* */
bool Cal3Fisheye::equals(const Cal3Fisheye& K, double tol) const {
  const Cal3* base = dynamic_cast<const Cal3*>(&K);
  return Cal3::equals(*base, tol) && std::fabs(k1_ - K.k1_) < tol &&
         std::fabs(k2_ - K.k2_) < tol && std::fabs(k3_ - K.k3_) < tol &&
         std::fabs(k4_ - K.k4_) < tol;
}

/* ************************************************************************* */

}  // \ namespace gtsam

//*************************************************************************
// cameras
//*************************************************************************

namespace gtsam {

#include <gtsam/geometry/Cal3.h>
virtual class Cal3 {
  // Standard Constructors
  Cal3();
  Cal3(double fx, double fy, double s, double u0, double v0);
  Cal3(const gtsam::Vector5& v);

  // Testable
  void print(string s = "Cal3") const;
  bool equals(const gtsam::Cal3& K, double tol) const;

  // Standard Interface
  double fx() const;
  double fy() const;
  double aspectRatio() const;
  double skew() const;
  double px() const;
  double py() const;
  gtsam::Point2 principalPoint() const;
  gtsam::Vector5 vector() const;
  gtsam::Matrix3 K() const;
  gtsam::Matrix3 inverse() const;
};

#include <gtsam/geometry/Cal3_S2.h>
virtual class Cal3_S2 : gtsam::Cal3 {
  // Standard Constructors
  Cal3_S2();
  Cal3_S2(double fx, double fy, double s, double u0, double v0);
  Cal3_S2(const gtsam::Vector5& v);
  Cal3_S2(double fov, int w, int h);

  // Testable
  bool equals(const gtsam::Cal3_S2& K, double tol) const;

  // Manifold
  static size_t Dim();
  size_t dim() const;
  gtsam::Cal3_S2 retract(const gtsam::Vector& d) const;
  gtsam::Vector5 localCoordinates(const gtsam::Cal3_S2& T2) const;

  // Action on Point2
  gtsam::Point2 calibrate(const gtsam::Point2& p,
                          gtsam::OptionalJacobian<2, 5> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 5> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // Action on Homogeneous Coordinates
  gtsam::Vector3 calibrate(const gtsam::Vector3& p) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/Cal3DS2_Base.h>
virtual class Cal3DS2_Base : gtsam::Cal3 {
  // Standard Constructors
  Cal3DS2_Base();

  // Standard Interface
  double k1() const;
  double k2() const;
  double p1() const;
  double p2() const;
  gtsam::Vector4 k() const;
  gtsam::Vector9 vector() const;

  // Action on Point2
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 9> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 calibrate(const gtsam::Point2& p,
                          gtsam::OptionalJacobian<2, 9> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/Cal3DS2.h>
virtual class Cal3DS2 : gtsam::Cal3DS2_Base {
  // Standard Constructors
  Cal3DS2();
  Cal3DS2(double fx, double fy, double s, double u0, double v0, double k1,
          double k2);
  Cal3DS2(double fx, double fy, double s, double u0, double v0, double k1,
          double k2, double p1, double p2);
  Cal3DS2(const gtsam::Vector9& v);

  // Testable
  bool equals(const gtsam::Cal3DS2& K, double tol) const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3DS2 retract(const gtsam::Vector& d) const;
  gtsam::Vector localCoordinates(const gtsam::Cal3DS2& T2) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/Cal3Unified.h>
virtual class Cal3Unified : gtsam::Cal3DS2_Base {
  // Standard Constructors
  Cal3Unified();
  Cal3Unified(double fx, double fy, double s, double u0, double v0, double k1,
              double k2);
  Cal3Unified(double fx, double fy, double s, double u0, double v0, double k1,
              double k2, double p1, double p2, double xi);
  Cal3Unified(const gtsam::Vector10& v);

  // Testable
  bool equals(const gtsam::Cal3Unified& K, double tol) const;

  // Standard Interface
  gtsam::Vector10 vector() const;
  double xi() const;
  gtsam::Point2 spaceToNPlane(const gtsam::Point2& p) const;
  gtsam::Point2 nPlaneToSpace(const gtsam::Point2& p) const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3Unified retract(const gtsam::Vector& d) const;
  gtsam::Vector localCoordinates(const gtsam::Cal3Unified& T2) const;

  // Action on Point2
  // Note: the signature of this functions differ from the functions
  // with equal name in the base class.
  gtsam::Point2 calibrate(const gtsam::Point2& p,
                          gtsam::OptionalJacobian<2, 10> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 10> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/Cal3Fisheye.h>
virtual class Cal3Fisheye : gtsam::Cal3 {
  // Standard Constructors
  Cal3Fisheye();
  Cal3Fisheye(double fx, double fy, double s, double u0, double v0, double k1,
              double k2, double k3, double k4, double tol = 1e-5);
  Cal3Fisheye(const gtsam::Vector9& v);

  // Testable
  bool equals(const gtsam::Cal3Fisheye& K, double tol) const;

  // Standard Interface
  gtsam::Vector9 vector() const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3Fisheye retract(const gtsam::Vector& d) const;
  gtsam::Vector localCoordinates(const gtsam::Cal3Fisheye& T2) const;

  // Action on Point2
  gtsam::Point2 calibrate(const gtsam::Point2& p,
                          gtsam::OptionalJacobian<2, 9> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 9> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // Standard Interface
  double k1() const;
  double k2() const;
  double k3() const;
  double k4() const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/Cal3_S2Stereo.h>
virtual class Cal3_S2Stereo : gtsam::Cal3_S2{
  // Standard Constructors
  Cal3_S2Stereo();
  Cal3_S2Stereo(double fx, double fy, double s, double u0, double v0, double b);
  Cal3_S2Stereo(const gtsam::Vector6& v);
  Cal3_S2Stereo(double fov, int w, int h, double b);

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3_S2Stereo retract(const gtsam::Vector& d) const;
  gtsam::Vector6 localCoordinates(
      const gtsam::Cal3_S2Stereo& T2) const;

  // Testable
  bool equals(const gtsam::Cal3_S2Stereo& other, double tol) const;

  // Standard Interface
  double baseline() const;
  gtsam::Vector6 vector() const;

  // Action on Point2
  gtsam::Point2 calibrate(const gtsam::Point2& p,
                          gtsam::OptionalJacobian<2, 6> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 6> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
};

#include <gtsam/geometry/Cal3Bundler.h>
virtual class Cal3f : gtsam::Cal3 {
  // Standard Constructors
  Cal3f();
  Cal3f(double fx, double u0, double v0);

  // Testable
  bool equals(const gtsam::Cal3f& K, double tol) const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3f retract(const gtsam::Vector& d) const;
  gtsam::Vector1 localCoordinates(const gtsam::Cal3f& T2) const;

  // Action on Point2
  gtsam::Point2 calibrate(const gtsam::Point2& pi,
                          gtsam::OptionalJacobian<2, 1> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 1> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // Standard Interface
  gtsam::Vector1 vector() const;
  double f() const;

  // enabling serialization functionality
  void serialize() const;
};


#include <gtsam/geometry/Cal3Bundler.h>
virtual class Cal3Bundler : gtsam::Cal3f {
  // Standard Constructors
  Cal3Bundler();
  Cal3Bundler(double fx, double k1, double k2, double u0, double v0);
  Cal3Bundler(double fx, double k1, double k2, double u0, double v0,
              double tol);

  // Testable
  bool equals(const gtsam::Cal3Bundler& K, double tol) const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  gtsam::Cal3Bundler retract(const gtsam::Vector& d) const;
  gtsam::Vector3 localCoordinates(const gtsam::Cal3Bundler& T2) const;

  // Action on Point2
  gtsam::Point2 calibrate(const gtsam::Point2& pi,
                          gtsam::OptionalJacobian<2, 3> Dcal = nullptr,
                          gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;
  gtsam::Point2 uncalibrate(const gtsam::Point2& p,
                            gtsam::OptionalJacobian<2, 3> Dcal = nullptr,
                            gtsam::OptionalJacobian<2, 2> Dp = nullptr) const;

  // Standard Interface
  gtsam::Vector3 vector() const;
  double k1() const;
  double k2() const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/FundamentalMatrix.h>

// FundamentalMatrix class
class FundamentalMatrix {
  // Constructors
  FundamentalMatrix();
  FundamentalMatrix(const gtsam::Matrix3& U, double s, const gtsam::Matrix3& V);
  FundamentalMatrix(const gtsam::Matrix3& F);

  // Overloaded constructors for specific calibration types
  FundamentalMatrix(const gtsam::Matrix3& Ka, const gtsam::EssentialMatrix& E,
                    const gtsam::Matrix3& Kb);
  FundamentalMatrix(const gtsam::Matrix3& Ka, const gtsam::Pose3& aPb,
                    const gtsam::Matrix3& Kb);

  // Methods
  gtsam::Matrix3 matrix() const;

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::FundamentalMatrix& other, double tol = 1e-9) const;

  // Manifold
  static size_t Dim();
  size_t dim() const;
  gtsam::Vector localCoordinates(const gtsam::FundamentalMatrix& F) const;
  gtsam::FundamentalMatrix retract(const gtsam::Vector& delta) const;
};

// SimpleFundamentalMatrix class
class SimpleFundamentalMatrix {
  // Constructors
  SimpleFundamentalMatrix();
  SimpleFundamentalMatrix(const gtsam::EssentialMatrix& E, double fa, double fb,
                          const gtsam::Point2& ca, const gtsam::Point2& cb);

  // Methods
  gtsam::Matrix3 matrix() const;

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::SimpleFundamentalMatrix& other, double tol = 1e-9) const;

  // Manifold
  static size_t Dim();
  size_t dim() const;
  gtsam::Vector localCoordinates(const gtsam::SimpleFundamentalMatrix& F) const;
  gtsam::SimpleFundamentalMatrix retract(const gtsam::Vector& delta) const;
};

gtsam::Point2 EpipolarTransfer(const gtsam::Matrix3& Fca, const gtsam::Point2& pa,
                               const gtsam::Matrix3& Fcb, const gtsam::Point2& pb);

#include <gtsam/geometry/CalibratedCamera.h>
class CalibratedCamera {
  // Standard Constructors and Named Constructors
  CalibratedCamera();
  CalibratedCamera(const gtsam::Pose3& pose);
  CalibratedCamera(const gtsam::Vector6& v);
  static gtsam::CalibratedCamera Level(const gtsam::Pose2& pose2,
                                       double height);

  // Testable
  void print(string s = "CalibratedCamera") const;
  bool equals(const gtsam::CalibratedCamera& camera, double tol) const;

  // Manifold
  static size_t Dim();
  size_t dim() const;
  gtsam::CalibratedCamera retract(const gtsam::Vector& d) const;
  gtsam::Vector localCoordinates(const gtsam::CalibratedCamera& T2) const;

  // Action on Point3
  gtsam::Point2 project(const gtsam::Point3& point,
                        gtsam::OptionalJacobian<2, 6> Dcamera = nullptr,
                        gtsam::OptionalJacobian<2, 3> Dpoint = nullptr) const;
  gtsam::Point3 backproject(const gtsam::Point2& pn, double depth,
      gtsam::OptionalJacobian<3, 6> Dresult_dpose = nullptr,
      gtsam::OptionalJacobian<3, 2> Dresult_dp = nullptr,
      gtsam::OptionalJacobian<3, 1> Dresult_ddepth = nullptr) const;

  static gtsam::Point2 Project(
      const gtsam::Point3& pc,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr);

  // Standard Interface
  const gtsam::Pose3& pose() const;
  double range(const gtsam::Point3& point,
               gtsam::OptionalJacobian<1, 6> Dcamera = nullptr,
               gtsam::OptionalJacobian<1, 3> Dpoint = nullptr) const;
  double range(const gtsam::Pose3& pose,
               gtsam::OptionalJacobian<1, 6> Dcamera = nullptr,
               gtsam::OptionalJacobian<1, 6> Dpose = nullptr) const;
  double range(const gtsam::CalibratedCamera& camera,
               gtsam::OptionalJacobian<1, 6> H1 = nullptr,
               gtsam::OptionalJacobian<1, 6> H2 = nullptr) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/PinholeCamera.h>
template <CALIBRATION>
class PinholeCamera {
  // Standard Constructors and Named Constructors
  PinholeCamera();
  PinholeCamera(const This other);
  PinholeCamera(const gtsam::Pose3& pose);
  PinholeCamera(const gtsam::Pose3& pose, const CALIBRATION& K);
  static This Level(const CALIBRATION& K, const gtsam::Pose2& pose2,
                    double height);
  static This Level(const gtsam::Pose2& pose2, double height);
  static This Lookat(const gtsam::Point3& eye, const gtsam::Point3& target,
                     const gtsam::Point3& upVector, const CALIBRATION& K);

  // Testable
  void print(string s = "PinholeCamera") const;
  bool equals(const This& camera, double tol) const;

  // Standard Interface
  const gtsam::Pose3& pose() const;
  const CALIBRATION& calibration() const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  This retract(const gtsam::Vector& d) const;
  gtsam::This::VectorK6 localCoordinates(const This& T2) const;

  // Transformations and measurement functions
  static gtsam::Point2 Project(
      const gtsam::Point3& pc,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr);
  pair<gtsam::Point2, bool> projectSafe(const gtsam::Point3& pw) const;
  gtsam::Point2 project(const gtsam::Point3& point,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr,
      gtsam::OptionalJacobian<2, This::calibration_dimension> Dcal = nullptr) const;
  gtsam::Point3 backproject(const gtsam::Point2& p, double depth,
      gtsam::OptionalJacobian<3, 6> Dresult_dpose = nullptr,
      gtsam::OptionalJacobian<3, 2> Dresult_dp = nullptr,
      gtsam::OptionalJacobian<3, 1> Dresult_ddepth = nullptr,
      gtsam::OptionalJacobian<3, This::calibration_dimension> Dresult_dcal = nullptr) const;

  gtsam::Point2 reprojectionError(
      const gtsam::Point3& pw, const gtsam::Point2& measured,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr,
      gtsam::OptionalJacobian<2, This::calibration_dimension> Dcal = nullptr) const;

  double range(
      const gtsam::Point3& point,
      gtsam::OptionalJacobian<1, This::dimension> Dcamera = nullptr,
      gtsam::OptionalJacobian<1, 3> Dpoint = nullptr) const;
  double range(
      const gtsam::Pose3& pose,
      gtsam::OptionalJacobian<1, This::dimension> Dcamera = nullptr,
      gtsam::OptionalJacobian<1, 6> Dpose = nullptr) const;

  // enabling serialization functionality
  void serialize() const;
};

// Forward declaration of PinholeCameraCalX is defined here.
#include <gtsam/geometry/SimpleCamera.h>
// Some typedefs for common camera types
// PinholeCameraCal3_S2 is the same as SimpleCamera above
typedef gtsam::PinholeCamera<gtsam::Cal3_S2> PinholeCameraCal3_S2;
typedef gtsam::PinholeCamera<gtsam::Cal3DS2> PinholeCameraCal3DS2;
typedef gtsam::PinholeCamera<gtsam::Cal3Unified> PinholeCameraCal3Unified;
typedef gtsam::PinholeCamera<gtsam::Cal3Bundler> PinholeCameraCal3Bundler;
typedef gtsam::PinholeCamera<gtsam::Cal3f> PinholeCameraCal3f;
typedef gtsam::PinholeCamera<gtsam::Cal3Fisheye> PinholeCameraCal3Fisheye;

#include <gtsam/geometry/PinholePose.h>
template <CALIBRATION>
class PinholePose {
  // Standard Constructors and Named Constructors
  PinholePose();
  PinholePose(const This other);
  PinholePose(const gtsam::Pose3& pose);
  PinholePose(const gtsam::Pose3& pose, const CALIBRATION* K);
  static This Level(const gtsam::Pose2& pose, double height);
  static This Lookat(const gtsam::Point3& eye, const gtsam::Point3& target,
                     const gtsam::Point3& upVector,
                     const std::shared_ptr<CALIBRATION>& K);

  // Testable
  void print(string s = "PinholePose") const;
  bool equals(const This& camera, double tol) const;

  // Standard Interface
  const gtsam::Pose3& pose() const;
  const CALIBRATION& calibration() const;

  // Manifold
  size_t dim() const;
  static size_t Dim();
  This retract(const gtsam::Vector6& d) const;
  gtsam::Vector6 localCoordinates(const This& p) const;

  // Transformations and measurement functions
  static gtsam::Point2 Project(
      const gtsam::Point3& pc,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr);
  pair<gtsam::Point2, bool> projectSafe(const gtsam::Point3& pw) const;
  gtsam::Point2 project(const gtsam::Point3& point,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr,
      gtsam::OptionalJacobian<2, This::calibration_dimension> Dcal = nullptr) const;
  gtsam::Point3 backproject(const gtsam::Point2& p, double depth,
      gtsam::OptionalJacobian<3, 6> Dresult_dpose = nullptr,
      gtsam::OptionalJacobian<3, 2> Dresult_dp = nullptr,
      gtsam::OptionalJacobian<3, 1> Dresult_ddepth = nullptr,
      gtsam::OptionalJacobian<3, This::calibration_dimension> Dresult_dcal = nullptr) const;
  double range(
      const gtsam::Point3& point,
      gtsam::OptionalJacobian<1, 6> Dcamera = nullptr,
      gtsam::OptionalJacobian<1, 3> Dpoint = nullptr) const;
  double range(
      const gtsam::Pose3& pose,
      gtsam::OptionalJacobian<1, 6> Dcamera = nullptr,
      gtsam::OptionalJacobian<1, 6> Dpose = nullptr) const;

  // enabling serialization functionality
  void serialize() const;
};

typedef gtsam::PinholePose<gtsam::Cal3_S2> PinholePoseCal3_S2;
typedef gtsam::PinholePose<gtsam::Cal3DS2> PinholePoseCal3DS2;
typedef gtsam::PinholePose<gtsam::Cal3Unified> PinholePoseCal3Unified;
typedef gtsam::PinholePose<gtsam::Cal3Bundler> PinholePoseCal3Bundler;
typedef gtsam::PinholePose<gtsam::Cal3f> PinholePoseCal3f;
typedef gtsam::PinholePose<gtsam::Cal3Fisheye> PinholePoseCal3Fisheye;

#include <gtsam/geometry/SphericalCamera.h>
class EmptyCal {
  EmptyCal();
};

class SphericalCamera {
  // Standard Constructors
  SphericalCamera();
  SphericalCamera(const gtsam::Pose3& pose);
  SphericalCamera(const gtsam::Pose3& pose,
                  const gtsam::EmptyCal::shared_ptr& cal);
  SphericalCamera(const gtsam::Vector6& v);

  // Testable
  bool equals(const gtsam::SphericalCamera& camera, double tol = 1e-9) const;
  void print(const std::string& s = "SphericalCamera") const;

  // Standard Interface
  const gtsam::Pose3& pose() const;
  const gtsam::Rot3& rotation() const;
  const gtsam::Point3& translation() const;

  // Transformations and measurement functions
  pair<gtsam::Unit3, bool> projectSafe(const gtsam::Point3& pw) const;
  gtsam::Unit3 project(
      const gtsam::Point3& point,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr) const;
  gtsam::Unit3 project2(
      const gtsam::Point3& pw,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 3> Dpoint = nullptr) const;
  gtsam::Unit3 project2(
      const gtsam::Unit3& pwu,
      gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
      gtsam::OptionalJacobian<2, 2> Dpoint = nullptr) const;
  gtsam::Point3 backproject(const gtsam::Unit3& p, double depth) const;
  gtsam::Unit3 backprojectPointAtInfinity(const gtsam::Unit3& p) const;
  gtsam::Vector2 reprojectionError(const gtsam::Point3& point,
                                   const gtsam::Unit3& measured,
                                   gtsam::OptionalJacobian<2, 6> Dpose = nullptr,
                                   gtsam::OptionalJacobian<2, 3> Dpoint = nullptr)
      const;

  // Manifold
  gtsam::SphericalCamera retract(const gtsam::Vector6& d) const;
  gtsam::Vector6 localCoordinates(const gtsam::SphericalCamera& p) const;
  static gtsam::SphericalCamera Identity();

  // enabling serialization functionality
  void serialize() const;
};

template <T = {gtsam::PinholePoseCal3_S2, gtsam::PinholePoseCal3DS2,
               gtsam::PinholePoseCal3Unified,
               gtsam::PinholePoseCal3Bundler,
               gtsam::PinholePoseCal3Fisheye, gtsam::StereoCamera}>
class CameraSet {
  CameraSet();

  // structure specific methods
  const T& at(size_t i) const;
  void push_back(const T& cam);
};

#include <gtsam/geometry/StereoCamera.h>
class StereoCamera {
  // Standard Constructors and Named Constructors
  StereoCamera();
  StereoCamera(const gtsam::Pose3& pose, const gtsam::Cal3_S2Stereo* K);

  // Testable
  void print(string s = "") const;
  bool equals(const gtsam::StereoCamera& camera, double tol) const;

  // Standard Interface
  const gtsam::Pose3& pose() const;
  double baseline() const;
  const gtsam::Cal3_S2Stereo& calibration() const;

  // Manifold
  static size_t Dim();
  size_t dim() const;
  gtsam::StereoCamera retract(const gtsam::Vector& v) const;
  gtsam::Vector6 localCoordinates(const gtsam::StereoCamera& t2) const;

  // Transformations and measurement functions
  gtsam::StereoPoint2 project(const gtsam::Point3& point) const;
  gtsam::Point3 backproject(const gtsam::StereoPoint2& z) const;

  // project with Jacobian
  gtsam::StereoPoint2 project2(const gtsam::Point3& point,
      gtsam::OptionalJacobian<3, 6> H1 = nullptr,
      gtsam::OptionalJacobian<3, 3> H2 = nullptr) const;

  gtsam::Point3 backproject2(const gtsam::StereoPoint2& p,
      gtsam::OptionalJacobian<3, 6> H1 = nullptr,
      gtsam::OptionalJacobian<3, 3> H2 = nullptr) const;

  // back-project with the point covariance propagated from the pixel noise
  pair<gtsam::Point3, gtsam::Matrix3> backprojectWithCovariance(
      const gtsam::StereoPoint2& z,
      const gtsam::Matrix3& measurementCovariance) const;
  pair<gtsam::Point3, gtsam::Matrix3> backprojectWithCovariance(
      const gtsam::StereoPoint2& z, double pixelSigma) const;

  // enabling serialization functionality
  void serialize() const;
};

#include <gtsam/geometry/triangulation.h>
class TriangulationResult {
  enum Status { VALID, DEGENERATE, BEHIND_CAMERA, OUTLIER, FAR_POINT };
  gtsam::TriangulationResult::Status status;
  TriangulationResult(const gtsam::Point3& p);
  const gtsam::Point3& get() const;
  static gtsam::TriangulationResult Degenerate();
  static gtsam::TriangulationResult Outlier();
  static gtsam::TriangulationResult FarPoint();
  static gtsam::TriangulationResult BehindCamera();
  bool valid() const;
  bool degenerate() const;
  bool outlier() const;
  bool farPoint() const;
  bool behindCamera() const;
};

class TriangulationParameters {
  double rankTolerance;
  bool enableEPI;
  double landmarkDistanceThreshold;
  double dynamicOutlierRejectionThreshold;
  bool useLOST;
  gtsam::SharedNoiseModel noiseModel;
  TriangulationParameters(const double rankTolerance = 1.0,
                          const bool enableEPI = false,
                          double landmarkDistanceThreshold = -1,
                          double dynamicOutlierRejectionThreshold = -1,
                          const bool useLOST = false,
                          const gtsam::SharedNoiseModel& noiseModel = nullptr);
};

// Can be templated but overloaded for convenience.
// We can now call `triangulatePoint3` with any template type.

// Cal3_S2 versions
gtsam::Point3 triangulatePoint3(const gtsam::Pose3Vector& poses,
                                gtsam::Cal3_S2* sharedCal,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol = 1e-9,
                                bool optimize = false,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulatePoint3(const gtsam::CameraSetCal3_S2& cameras,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol, bool optimize,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(const gtsam::Pose3Vector& poses,
                                   gtsam::Cal3_S2* sharedCal,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::Point3 triangulateNonlinear(const gtsam::CameraSetCal3_S2& cameras,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSetCal3_S2& cameras,
    const gtsam::Point2Vector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSetCal3_S2& cameras,
    const std::vector<std::map<size_t, gtsam::Point2>>& tracks,
    const gtsam::TriangulationParameters& params);

// Cal3DS2 versions
gtsam::Point3 triangulatePoint3(const gtsam::Pose3Vector& poses,
                                gtsam::Cal3DS2* sharedCal,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol = 1e-9,
                                bool optimize = false,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulatePoint3(const gtsam::CameraSetCal3DS2& cameras,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol, bool optimize,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(const gtsam::Pose3Vector& poses,
                                   gtsam::Cal3DS2* sharedCal,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::Point3 triangulateNonlinear(const gtsam::CameraSetCal3DS2& cameras,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSetCal3DS2& cameras,
    const gtsam::Point2Vector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSetCal3DS2& cameras,
    const std::vector<std::map<size_t, gtsam::Point2>>& tracks,
    const gtsam::TriangulationParameters& params);

// Cal3Bundler versions
gtsam::Point3 triangulatePoint3(const gtsam::Pose3Vector& poses,
                                gtsam::Cal3Bundler* sharedCal,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol = 1e-9,
                                bool optimize = false,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulatePoint3(const gtsam::CameraSetCal3Bundler& cameras,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol, bool optimize,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(const gtsam::Pose3Vector& poses,
                                   gtsam::Cal3Bundler* sharedCal,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::Point3 triangulateNonlinear(const gtsam::CameraSetCal3Bundler& cameras,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSetCal3Bundler& cameras,
    const gtsam::Point2Vector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSetCal3Bundler& cameras,
    const std::vector<std::map<size_t, gtsam::Point2>>& tracks,
    const gtsam::TriangulationParameters& params);

// Cal3Fisheye versions
gtsam::Point3 triangulatePoint3(const gtsam::Pose3Vector& poses,
                                gtsam::Cal3Fisheye* sharedCal,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol = 1e-9,
                                bool optimize = false,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulatePoint3(const gtsam::CameraSetCal3Fisheye& cameras,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol, bool optimize,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(const gtsam::Pose3Vector& poses,
                                   gtsam::Cal3Fisheye* sharedCal,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::Point3 triangulateNonlinear(const gtsam::CameraSetCal3Fisheye& cameras,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSetCal3Fisheye& cameras,
    const gtsam::Point2Vector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSetCal3Fisheye& cameras,
    const std::vector<std::map<size_t, gtsam::Point2>>& tracks,
    const gtsam::TriangulationParameters& params);

// Cal3Unified versions
gtsam::Point3 triangulatePoint3(const gtsam::Pose3Vector& poses,
                                gtsam::Cal3Unified* sharedCal,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol = 1e-9,
                                bool optimize = false,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulatePoint3(const gtsam::CameraSetCal3Unified& cameras,
                                const gtsam::Point2Vector& measurements,
                                double rank_tol, bool optimize,
                                const gtsam::SharedNoiseModel& model = nullptr,
                                const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(const gtsam::Pose3Vector& poses,
                                   gtsam::Cal3Unified* sharedCal,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::Point3 triangulateNonlinear(const gtsam::CameraSetCal3Unified& cameras,
                                   const gtsam::Point2Vector& measurements,
                                   const gtsam::Point3& initialEstimate,
                                   const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSetCal3Unified& cameras,
    const gtsam::Point2Vector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSetCal3Unified& cameras,
    const std::vector<std::map<size_t, gtsam::Point2>>& tracks,
    const gtsam::TriangulationParameters& params);

// Spherical versions
gtsam::Point3 triangulatePoint3(
    const gtsam::CameraSet<gtsam::SphericalCamera>& cameras,
    const gtsam::SphericalCamera::MeasurementVector& measurements,
    double rank_tol, bool optimize,
    const gtsam::SharedNoiseModel& model = nullptr,
    const bool useLOST = false);
gtsam::Point3 triangulateNonlinear(
    const gtsam::CameraSet<gtsam::SphericalCamera>& cameras,
    const gtsam::SphericalCamera::MeasurementVector& measurements,
    const gtsam::Point3& initialEstimate,
    const gtsam::SharedNoiseModel& model = nullptr);
gtsam::TriangulationResult triangulateSafe(
    const gtsam::CameraSet<gtsam::SphericalCamera>& cameras,
    const gtsam::SphericalCamera::MeasurementVector& measurements,
    const gtsam::TriangulationParameters& params);
std::vector<gtsam::TriangulationResult> triangulateSafe(
    const gtsam::CameraSet<gtsam::SphericalCamera>& cameras,
    const std::vector<std::map<size_t, gtsam::Unit3>>& tracks,
    const gtsam::TriangulationParameters& params);

// Lets Python and MATLAB archive Values with these types, see base.i.
#include <gtsam/base/GenericValue.h>
template <T = {gtsam::Cal3_S2, gtsam::Cal3DS2, gtsam::Cal3Bundler,
               gtsam::Cal3Fisheye, gtsam::Cal3Unified, gtsam::Cal3f,
               gtsam::CalibratedCamera, gtsam::SphericalCamera,
               gtsam::PinholeCamera<gtsam::Cal3_S2>,
               gtsam::PinholeCamera<gtsam::Cal3DS2>,
               gtsam::PinholeCamera<gtsam::Cal3Bundler>,
               gtsam::PinholeCamera<gtsam::Cal3Fisheye>,
               gtsam::PinholeCamera<gtsam::Cal3Unified>,
               gtsam::PinholeCamera<gtsam::Cal3f>,
               gtsam::PinholePose<gtsam::Cal3_S2>,
               gtsam::PinholePose<gtsam::Cal3DS2>,
               gtsam::PinholePose<gtsam::Cal3Bundler>,
               gtsam::PinholePose<gtsam::Cal3Fisheye>,
               gtsam::PinholePose<gtsam::Cal3Unified>,
               gtsam::PinholePose<gtsam::Cal3f>}>
virtual class GenericValue : gtsam::Value {
  void serializable() const;
};

}  // namespace gtsam

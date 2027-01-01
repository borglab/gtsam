/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file dataset.cpp
 * @date Jan 22, 2010
 * @author Kai Ni
 * @author Luca Carlone
 * @author Frank Dellaert
 * @author Varun Agrawal
 * @brief utility functions for loading datasets
 */

#include <gtsam/base/GenericValue.h>
#include <gtsam/base/Lie.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixConstants.h>
#include <gtsam/base/Value.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/inference/FactorGraph.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/Sampler.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values-inl.h>
#include <gtsam/sam/BearingRangeFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/dataset.h>

#include <Eigen/Cholesky>
#include <algorithm>
#include <charconv>
#include <clocale>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <locale>
#include <optional>
#include <stdexcept>
#include <string>

#if defined(__GNUC__) && (__GNUC__ == 7)
#include <experimental/filesystem>
namespace fs = std::experimental::filesystem;
#else
#include <filesystem>
namespace fs = std::filesystem;
#endif

using gtsam::symbol_shorthand::L;

using std::cout;
using std::endl;

namespace gtsam {

/* ************************************************************************* */
std::string findExampleDataFile(const std::string &name) {
  // Search source tree and installed location
  std::vector<std::string> rootsToSearch;

  // Constants below are defined by CMake, see gtsam/gtsam/CMakeLists.txt
  rootsToSearch.push_back(GTSAM_SOURCE_TREE_DATASET_DIR);
  rootsToSearch.push_back(GTSAM_INSTALLED_DATASET_DIR);

  // Search for filename as given, and with .graph and .txt extensions
  std::vector<std::string> namesToSearch;
  namesToSearch.push_back(name);
  namesToSearch.push_back(name + ".graph");
  namesToSearch.push_back(name + ".txt");
  namesToSearch.push_back(name + ".out");
  namesToSearch.push_back(name + ".xml");
  namesToSearch.push_back(name + ".g2o");

  // Find first name that exists
  for (const fs::path root : rootsToSearch) {
    for (const fs::path name : namesToSearch) {
      if (fs::is_regular_file(root / name))
        return (root / name).string();
    }
  }

  // If we did not return already, then we did not find the file
  throw std::invalid_argument(
      "gtsam::findExampleDataFile could not find a matching "
      "file in\n" GTSAM_SOURCE_TREE_DATASET_DIR
      " or\n" GTSAM_INSTALLED_DATASET_DIR " named\n" +
      name + ", " + name + ".g2o, " + ", " + name + ".graph, or " + name +
      ".txt");
}

/* ************************************************************************* */
std::string createRewrittenFileName(const std::string &name) {
  // Search source tree and installed location
  if (!exists(fs::path(name))) {
    throw std::invalid_argument(
        "gtsam::createRewrittenFileName could not find a matching file in\n" +
        name);
  }

  fs::path p(name);
  fs::path newpath = fs::path(p.parent_path().string()) /
                     fs::path(p.stem().string() + "-rewritten.txt");

  return newpath.string();
}

/* ************************************************************************* */
// Type for parser functions used in parseLines below.
template <typename T>
using Parser =
    std::function<std::optional<T>(std::istream &is, const std::string &tag)>;

// Parse a file by calling the parse(is, tag) function for every line.
// The result of calling the function is ignored, so typically parse function
// works via a side effect, like adding a factor into a graph etc.
template <typename T>
static void parseLines(const std::string &filename, Parser<T> parse) {
  std::ifstream is(filename.c_str());
  if (!is)
    throw std::invalid_argument("parse: can not find file " + filename);
  is.imbue(std::locale::classic());
  std::string tag;
  while (is >> tag) {
    parse(is, tag); // ignore return value
    // Skip the rest of the line, however long it is.
    is.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
  }
}

/* ************************************************************************* */
// Parse types T into a size_t-indexed map
template <typename T>
std::map<size_t, T> parseToMap(const std::string &filename, Parser<std::pair<size_t, T>> parse,
                          size_t maxIndex) {
  std::map<size_t, T> result;
  Parser<std::pair<size_t, T>> emplace = [&](std::istream &is, const std::string &tag) {
    if (auto t = parse(is, tag)) {
      if (!maxIndex || t->first <= maxIndex)
        result.emplace(*t);
    }
    return std::nullopt;
  };
  parseLines(filename, emplace);
  return result;
}

/* ************************************************************************* */
// Parse a file and push results on a vector
template <typename T>
static std::vector<T> parseToVector(const std::string &filename, Parser<T> parse) {
  std::vector<T> result;
  Parser<T> add = [&result, &parse](std::istream &is, const std::string &tag) {
    if (auto t = parse(is, tag))
      result.push_back(*t);
    return std::nullopt;
  };
  parseLines(filename, add);
  return result;
}

/* ************************************************************************* */
std::optional<IndexedPose> parseVertexPose(std::istream &is, const std::string &tag) {
  if ((tag == "VERTEX2") || (tag == "VERTEX_SE2") || (tag == "VERTEX")) {
    size_t id;
    double x, y, yaw;
    if (!(is >> id >> x >> y >> yaw)) {
      throw std::runtime_error("parseVertexPose encountered malformed line");
    }
    return IndexedPose(id, Pose2(x, y, yaw));
  } else {
    return std::nullopt;
  }
}

template <>
GTSAM_EXPORT std::map<size_t, Pose2> parseVariables<Pose2>(
    const std::string &filename, size_t maxIndex) {
  return parseToMap<Pose2>(filename, parseVertexPose, maxIndex);
}

/* ************************************************************************* */
std::optional<IndexedLandmark> parseVertexLandmark(std::istream &is,
                                                     const std::string &tag) {
  if (tag == "VERTEX_XY") {
    size_t id;
    double x, y;
    if (!(is >> id >> x >> y)) {
      throw std::runtime_error(
          "parseVertexLandmark encountered malformed line");
    }
    return IndexedLandmark(id, Point2(x, y));
  } else {
    return std::nullopt;
  }
}

template <>
GTSAM_EXPORT std::map<size_t, Point2> parseVariables<Point2>(
    const std::string &filename, size_t maxIndex) {
  return parseToMap<Point2>(filename, parseVertexLandmark, maxIndex);
}

/* ************************************************************************* */
static SharedNoiseModel wrapNoiseModel(const SharedNoiseModel &model,
                                       KernelFunctionType kernelFunctionType,
                                       const char *loader);

/* ************************************************************************* */
// Interpret noise parameters according to flags
static SharedNoiseModel createNoiseModel(
    const Vector6 &v, bool smart, NoiseFormat noiseFormat,
    KernelFunctionType kernelFunctionType) {
  if (noiseFormat == NoiseFormatAUTO) {
    // Try to guess covariance matrix layout
    if (v(0) != 0.0 && v(1) == 0.0 && v(2) != 0.0 &&  //
        v(3) != 0.0 && v(4) == 0.0 && v(5) == 0.0) {
      noiseFormat = NoiseFormatGRAPH;
    } else if (v(0) != 0.0 && v(1) == 0.0 && v(2) == 0.0 &&  //
               v(3) != 0.0 && v(4) == 0.0 && v(5) != 0.0) {
      noiseFormat = NoiseFormatCOV;
    } else {
      throw std::invalid_argument(
          "load2D: unrecognized covariance matrix format in dataset file. "
          "Please specify the noise format.");
    }
  }

  // Read matrix and check that diagonal entries are non-zero
  Matrix3 M;
  switch (noiseFormat) {
  case NoiseFormatG2O:
  case NoiseFormatCOV:
    // i.e., [v(0)  v(1)  v(2);
    //        v(1)' v(3)  v(4);
    //        v(2)' v(4)' v(5) ]
    if (v(0) == 0.0 || v(3) == 0.0 || v(5) == 0.0)
      throw std::runtime_error(
          "load2D::readNoiseModel looks like this is not G2O matrix order");
    M << v(0), v(1), v(2), v(1), v(3), v(4), v(2), v(4), v(5);
    break;
  case NoiseFormatTORO:
  case NoiseFormatGRAPH:
    // http://www.openslam.org/toro.html
    // inf_ff inf_fs inf_ss inf_rr inf_fr inf_sr
    // i.e., [v(0)  v(1)  v(4);
    //        v(1)' v(2)  v(5);
    //        v(4)' v(5)' v(3) ]
    if (v(0) == 0.0 || v(2) == 0.0 || v(3) == 0.0)
      throw std::invalid_argument(
          "load2D::readNoiseModel looks like this is not TORO matrix order");
    M << v(0), v(1), v(4), v(1), v(2), v(5), v(4), v(5), v(3);
    break;
  default:
    throw std::runtime_error("load2D: invalid noise format");
  }

  // Now, create a Gaussian noise model
  // The smart flag will try to detect a simpler model, e.g., unit
  SharedNoiseModel model;
  switch (noiseFormat) {
  case NoiseFormatG2O:
  case NoiseFormatTORO:
    // In both cases, what is stored in file is the information matrix
    model = noiseModel::Gaussian::Information(M, smart);
    break;
  case NoiseFormatGRAPH:
  case NoiseFormatCOV:
    // These cases expect covariance matrix
    model = noiseModel::Gaussian::Covariance(M, smart);
    break;
  default:
    throw std::invalid_argument("load2D: invalid noise format");
  }

  return wrapNoiseModel(model, kernelFunctionType, "load2D");
}

static SharedNoiseModel wrapNoiseModel(const SharedNoiseModel &model,
                                       KernelFunctionType kernelFunctionType,
                                       const char *loader) {
  switch (kernelFunctionType) {
  case KernelFunctionTypeNONE:
    return model;
  case KernelFunctionTypeHUBER:
    return noiseModel::Robust::Create(
        noiseModel::mEstimator::Huber::Create(1.345), model);
  case KernelFunctionTypeTUKEY:
    return noiseModel::Robust::Create(
        noiseModel::mEstimator::Tukey::Create(4.6851), model);
  default:
    throw std::invalid_argument(std::string(loader) +
                                ": invalid kernel function type");
  }
}

/* ************************************************************************* */
std::optional<IndexedEdge> parseEdge(std::istream &is, const std::string &tag) {
  if ((tag == "EDGE2") || (tag == "EDGE") || (tag == "EDGE_SE2") ||
      (tag == "ODOMETRY")) {

    size_t id1, id2;
    double x, y, yaw;
    if (!(is >> id1 >> id2 >> x >> y >> yaw)) {
      throw std::runtime_error("parseEdge encountered malformed line");
    }
    return IndexedEdge({id1, id2}, Pose2(x, y, yaw));
  } else {
    return std::nullopt;
  }
}

/* ************************************************************************* */
// Measurement parsers are implemented as a functor, as they have several
// options to filter and create the measurement model.
template <typename T> struct ParseMeasurement;

/* ************************************************************************* */
// Converting from Measurement to BetweenFactor is generic
template <typename T> struct ParseFactor : ParseMeasurement<T> {
  ParseFactor(const ParseMeasurement<T> &parent)
      : ParseMeasurement<T>(parent) {}

  // We parse a measurement then convert
  typename std::optional<typename BetweenFactor<T>::shared_ptr>
  operator()(std::istream &is, const std::string &tag) {
    if (auto m = ParseMeasurement<T>::operator()(is, tag))
      return std::make_shared<BetweenFactor<T>>(
          m->key1(), m->key2(), m->measured(), m->noiseModel());
    else
      return std::nullopt;
  }
};

/* ************************************************************************* */
// Pose2 measurement parser
template <> struct ParseMeasurement<Pose2> {
  // The arguments
  std::shared_ptr<Sampler> sampler;
  size_t maxIndex;

  // For noise model creation
  bool smart;
  NoiseFormat noiseFormat;
  KernelFunctionType kernelFunctionType;

  // If this is not null, will use instead of parsed model:
  SharedNoiseModel model;

  // The actual parser
  std::optional<BinaryMeasurement<Pose2>> operator()(std::istream &is,
                                                       const std::string &tag) {
    auto edge = parseEdge(is, tag);
    if (!edge)
      return std::nullopt;

    // parse noise model
    Vector6 v;
    is >> v(0) >> v(1) >> v(2) >> v(3) >> v(4) >> v(5);

    // optional filter
    size_t id1, id2;
    std::tie(id1, id2) = edge->first;
    if (maxIndex && (id1 > maxIndex || id2 > maxIndex))
      return std::nullopt;

    // Get pose and optionally add noise
    Pose2 &pose = edge->second;
    if (sampler)
      pose = sampler->perturb(pose);

    // emplace measurement
    auto modelFromFile =
        createNoiseModel(v, smart, noiseFormat, kernelFunctionType);
    return BinaryMeasurement<Pose2>(id1, id2, pose,
                                    model ? model : modelFromFile);
  }
};

/* ************************************************************************* */
// Create a sampler to corrupt a measurement
std::shared_ptr<Sampler> createSampler(const SharedNoiseModel &model) {
  auto noise = std::dynamic_pointer_cast<noiseModel::Diagonal>(model);
  if (!noise)
    throw std::invalid_argument("gtsam::load: invalid noise model for adding noise"
                           "(current version assumes diagonal noise model)!");
  return std::shared_ptr<Sampler>(new Sampler(noise));
}

/* ************************************************************************* */
// Implementation of parseMeasurements for Pose2
template <>
GTSAM_EXPORT
std::vector<BinaryMeasurement<Pose2>>
parseMeasurements(const std::string &filename,
                  const noiseModel::Diagonal::shared_ptr &model,
                  size_t maxIndex) {
  ParseMeasurement<Pose2> parse{model ? createSampler(model) : nullptr,
                                maxIndex, true, NoiseFormatAUTO,
                                KernelFunctionTypeNONE, nullptr};
  return parseToVector<BinaryMeasurement<Pose2>>(filename, parse);
}

/* ************************************************************************* */
// Cartesian LANDMARK2 observations carry information in the pose frame.
template <>
GTSAM_EXPORT std::vector<BinaryMeasurement<Point2>> parseMeasurements(
    const std::string &filename, const noiseModel::Diagonal::shared_ptr &model,
    size_t maxIndex) {
  if (model && model->dim() != 2) {
    throw std::invalid_argument("LANDMARK2 requires a 2D noise model");
  }
  const auto sampler = model ? createSampler(model) : nullptr;
  auto parse = [&](std::istream &is, const std::string &tag)
      -> std::optional<BinaryMeasurement<Point2>> {
    if (tag != "LANDMARK2") return std::nullopt;

    size_t poseId, landmarkId;
    Point2 point;
    double i11, i12, i22;
    if (!(is >> poseId >> landmarkId >> point.x() >> point.y() >> i11 >> i12 >>
          i22)) {
      throw std::invalid_argument("LANDMARK2 record is malformed");
    }
    if (maxIndex && poseId > maxIndex) return std::nullopt;

    const Matrix2 information{{i11, i12}, {i12, i22}};
    const Eigen::LLT<Matrix2> cholesky(information);
    if (!information.allFinite() || cholesky.info() != Eigen::Success) {
      throw std::invalid_argument(
          "LANDMARK2 information matrix must be finite and positive definite");
    }
    if (sampler) point = sampler->perturb(point);
    return BinaryMeasurement<Point2>(
        poseId, L(landmarkId), point,
        noiseModel::Gaussian::SqrtInformation(cholesky.matrixU(), false));
  };
  return parseToVector<BinaryMeasurement<Point2>>(filename, parse);
}

/* ************************************************************************* */
// Implementation of parseMeasurements for Rot2, which converts from Pose2

// Extract Rot2 measurement from Pose2 measurement
static BinaryMeasurement<Rot2> convert(const BinaryMeasurement<Pose2> &p) {
  auto gaussian =
      std::dynamic_pointer_cast<noiseModel::Gaussian>(p.noiseModel());
  if (!gaussian)
    throw std::invalid_argument(
        "parseMeasurements<Rot2> can only convert Pose2 measurements "
        "with Gaussian noise models.");
  const Matrix3 M = gaussian->covariance();
  return BinaryMeasurement<Rot2>(p.key1(), p.key2(), p.measured().rotation(),
                                 noiseModel::Isotropic::Variance(1, M(2, 2)));
}

template <>
GTSAM_EXPORT
std::vector<BinaryMeasurement<Rot2>>
parseMeasurements(const std::string &filename,
                  const noiseModel::Diagonal::shared_ptr &model,
                  size_t maxIndex) {
  auto poses = parseMeasurements<Pose2>(filename, model, maxIndex);
  std::vector<BinaryMeasurement<Rot2>> result;
  result.reserve(poses.size());
  for (const auto &p : poses)
    result.push_back(convert(p));
  return result;
}

/* ************************************************************************* */
// Implementation of parseFactors for Pose2
template <>
GTSAM_EXPORT
std::vector<BetweenFactor<Pose2>::shared_ptr>
parseFactors<Pose2>(const std::string &filename,
                    const noiseModel::Diagonal::shared_ptr &model,
                    size_t maxIndex) {
  ParseFactor<Pose2> parse({model ? createSampler(model) : nullptr, maxIndex,
                            true, NoiseFormatAUTO, KernelFunctionTypeNONE,
                            nullptr});
  return parseToVector<BetweenFactor<Pose2>::shared_ptr>(filename, parse);
}

/* ************************************************************************* */
using BearingRange2D = BearingRange<Pose2, Point2>;

template <> struct ParseMeasurement<BearingRange2D> {
  // arguments
  size_t maxIndex;

  // The actual parser
  std::optional<BinaryMeasurement<BearingRange2D>>
  operator()(std::istream &is, const std::string &tag) {
    // Check the tag first: reading ids from any other line can fail the stream.
    if (tag != "BR" && tag != "LANDMARK")
      return std::nullopt;

    size_t id1, id2;
    is >> id1 >> id2;
    double bearing, range, bearing_std, range_std;

    if (tag == "BR") {
      is >> bearing >> range >> bearing_std >> range_std;
    } else {
      // A landmark measurement, converted to bearing-range
      double lmx, lmy;
      double v1, v2, v3;

      is >> lmx >> lmy >> v1 >> v2 >> v3;

      // Convert x,y to bearing,range
      bearing = atan2(lmy, lmx);
      range = sqrt(lmx * lmx + lmy * lmy);

      // In our experience, the x-y covariance on landmark sightings is not
      // very good, so assume it describes the uncertainty at a range of 10m,
      // and convert that to bearing/range uncertainty.
      if (std::abs(v1 - v3) < 1e-4) {
        bearing_std = sqrt(v1 / 10.0);
        range_std = sqrt(v1);
      } else {
        // TODO(frank): we are ignoring the non-uniform covariance
        bearing_std = 1;
        range_std = 1;
      }
    }

    // optional filter
    if (maxIndex && id1 > maxIndex)
      return std::nullopt;

    // Create noise model
    auto measurementNoise =
        noiseModel::Diagonal::Sigmas(Vector{{bearing_std, range_std}});

    return BinaryMeasurement<BearingRange2D>(
        id1, L(id2), BearingRange2D(bearing, range), measurementNoise);
  }
};

/* ************************************************************************* */
GraphAndValues load2D(const std::string &filename, SharedNoiseModel model,
                      size_t maxIndex, bool addNoise, bool smart,
                      NoiseFormat noiseFormat,
                      KernelFunctionType kernelFunctionType) {

  // Single pass for poses and landmarks.
  auto initial = std::make_shared<Values>();
  Parser<int> insert = [maxIndex, &initial](std::istream &is, const std::string &tag) {
    if (auto indexedPose = parseVertexPose(is, tag)) {
      if (!maxIndex || indexedPose->first <= maxIndex)
        initial->insert(indexedPose->first, indexedPose->second);
    } else if (auto indexedLandmark = parseVertexLandmark(is, tag)) {
      if (!maxIndex || indexedLandmark->first <= maxIndex)
        initial->insert(L(indexedLandmark->first), indexedLandmark->second);
    }
    return 0;
  };
  parseLines(filename, insert);

  // Single pass for Pose2 and bearing-range factors.
  auto graph = std::make_shared<NonlinearFactorGraph>();

  // Instantiate factor parser
  ParseFactor<Pose2> parseBetweenFactor(
      {addNoise ? createSampler(model) : nullptr, maxIndex, smart, noiseFormat,
       kernelFunctionType, model});

  // Instantiate bearing-range parser
  ParseMeasurement<BearingRange2D> parseBearingRange{maxIndex};

  // Combine in a single parser that adds factors to `graph`, but also inserts
  // new variables into `initial` when needed.
  Parser<int> parse = [&](std::istream &is, const std::string &tag) {
    if (auto f = parseBetweenFactor(is, tag)) {
      graph->push_back(*f);

      // Insert vertices if pure odometry file
      Key key1 = (*f)->key<1>(), key2 = (*f)->key<2>();
      if (!initial->exists(key1))
        initial->insert(key1, Pose2());
      if (!initial->exists(key2))
        initial->insert(key2, initial->at<Pose2>(key1) * (*f)->measured());
    } else if (auto m = parseBearingRange(is, tag)) {
      Key key1 = m->key1(), key2 = m->key2();
      BearingRange2D br = m->measured();
      graph->emplace_shared<BearingRangeFactor<Pose2, Point2>>(key1, key2, br,
                                                               m->noiseModel());

      // Insert poses or points if they do not exist yet
      if (!initial->exists(key1))
        initial->insert(key1, Pose2());
      if (!initial->exists(key2)) {
        Pose2 pose = initial->at<Pose2>(key1);
        Point2 local = br.bearing() * Point2(br.range(), 0);
        Point2 global = pose.transformFrom(local);
        initial->insert(key2, global);
      }
    }
    return 0;
  };

  parseLines(filename, parse);

  return {graph, initial};
}

/* ************************************************************************* */
GraphAndValues load2D(std::pair<std::string, SharedNoiseModel> dataset,
                      size_t maxIndex, bool addNoise, bool smart,
                      NoiseFormat noiseFormat,
                      KernelFunctionType kernelFunctionType) {
  return load2D(dataset.first, dataset.second, maxIndex, addNoise, smart,
                noiseFormat, kernelFunctionType);
}

/* ************************************************************************* */
GraphAndValues load2D_robust(const std::string &filename,
                             const noiseModel::Base::shared_ptr &model,
                             size_t maxIndex) {
  return load2D(filename, model, maxIndex);
}

/* ************************************************************************* */
using BearingRange3D = BearingRange<Pose3, Point3>;

// Jacobian of kP = range * bearing with respect to Unit3 tangent coordinates
// followed by range.
static Matrix3 bearingRangeToPointJacobian(const Unit3 &bearing,
                                           double range) {
  Matrix32 DkP_dbearing;
  Matrix31 DkP_drange;
  bearing.scaled(range, DkP_dbearing, DkP_drange);

  Matrix3 J;
  J.leftCols<2>() = DkP_dbearing;
  J.rightCols<1>() = DkP_drange;
  return J;
}

/* ************************************************************************* */
static void validatePoint3Information(const Matrix3 &information) {
  if (!information.allFinite()) {
    throw std::invalid_argument(
        "EDGE_SE3_TRACKXYZ information matrix contains non-finite values");
  }
  if (Eigen::LLT<Matrix3>(information).info() != Eigen::Success) {
    throw std::invalid_argument(
        "EDGE_SE3_TRACKXYZ information matrix must be positive definite");
  }
}

/* ************************************************************************* */
namespace internal {
std::string shortestRoundTripFallback(double value) {
  char buffer[64];
  int length = 0;
  for (int digits = 1; digits <= std::numeric_limits<double>::max_digits10;
       ++digits) {
    length = std::snprintf(buffer, sizeof(buffer), "%.*g", digits, value);
    if (!std::isfinite(value) || std::strtod(buffer, nullptr) == value) {
      break;
    }
  }
  std::string text(buffer, length);
  // snprintf and strtod follow the C locale, which may use a decimal comma;
  // the g2o reader expects a decimal point.
  const std::string point = std::localeconv()->decimal_point;
  if (point != ".") {
    const size_t position = text.find(point);
    if (position != std::string::npos) text.replace(position, point.size(), ".");
  }
  return text;
}
}  // namespace internal

/* ************************************************************************* */
namespace {
// Writes doubles with a fixed policy. `defaultDigits` is what the Default
// policy means at the call site.
class DoubleWriter {
 public:
  DoubleWriter(std::ostream &stream, DatasetPrecision precision,
               int defaultDigits)
      : stream_(stream), precision_(precision), defaultDigits_(defaultDigits) {}

  void operator()(double value) const {
    if (precision_ == DatasetPrecision::ShortestRoundTrip) {
      writeShortest(value);
      return;
    }
    const int digits = precision_ == DatasetPrecision::MaxDigits10
                           ? std::numeric_limits<double>::max_digits10
                           : defaultDigits_;
    const std::streamsize previous = stream_.precision(digits);
    stream_ << value;
    stream_.precision(previous);
  }

 private:
  void writeShortest(double value) const {
#ifdef GTSAM_HAVE_FLOAT_TO_CHARS
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    stream_.write(buffer, result.ptr - buffer);
#else
    stream_ << internal::shortestRoundTripFallback(value);
#endif
  }

  std::ostream &stream_;
  DatasetPrecision precision_;
  int defaultDigits_;
};

noiseModel::Gaussian::shared_ptr poseEdgeGaussian(SharedNoiseModel model) {
  if (auto robust = std::dynamic_pointer_cast<noiseModel::Robust>(model)) {
    model = robust->noise();
  }

  auto gaussian = std::dynamic_pointer_cast<noiseModel::Gaussian>(model);
  if (!gaussian) {
    model->print("model\n");
    throw std::invalid_argument("writeG2o: invalid noise model!");
  }
  return gaussian;
}

// Landmarks of the given point type, including those stored as dynamic vectors
// of the same dimension, as Python's Values.insert does.
template <typename Point>
std::map<Key, Point> extractLandmarks(const Values &values) {
  auto landmarks = values.extract<Point>();
  for (const auto &[key, vector] : values.extract<Vector>()) {
    if (vector.size() == Point::RowsAtCompileTime) {
      landmarks.try_emplace(key, vector);
    }
  }
  return landmarks;
}

}  // namespace

/* ************************************************************************* */
void save2D(const NonlinearFactorGraph &graph, const Values &config,
            const noiseModel::Diagonal::shared_ptr model,
            const std::string &filename, const DatasetWriteOptions &options) {

  std::fstream stream(filename.c_str(), std::fstream::out);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  const int defaultDigits = static_cast<int>(stream.precision());
  const DoubleWriter writeVertex(stream, options.vertexPrecision,
                                 defaultDigits);
  const DoubleWriter writeMeasurement(stream, options.measurementPrecision,
                                      defaultDigits);

  // save poses
  for (const auto &key_pose : config.extract<Pose2>()) {
    const Pose2 &pose = key_pose.second;
    stream << "VERTEX2 " << key_pose.first;
    for (const double value : {pose.x(), pose.y(), pose.theta()}) {
      stream << " ";
      writeVertex(value);
    }
    stream << endl;
  }

  // save edges
  // TODO(frank): why don't we use model in factor?
  Matrix3 R = model->R();
  Matrix3 RR = R.transpose() * R;
  for (auto f : graph) {
    auto factor = std::dynamic_pointer_cast<BetweenFactor<Pose2>>(f);
    if (!factor)
      continue;

    const Pose2 pose = factor->measured().inverse();
    stream << "EDGE2 " << factor->key<2>() << " " << factor->key<1>();
    for (const double value :
         {pose.x(), pose.y(), pose.theta(), RR(0, 0), RR(0, 1), RR(1, 1),
          RR(2, 2), RR(0, 2), RR(1, 2)}) {
      stream << " ";
      writeMeasurement(value);
    }
    stream << endl;
  }

  stream.close();
}

/* ************************************************************************* */
static GraphAndValues load3DWithKernel(const std::string &filename,
                                       KernelFunctionType kernelFunctionType);

GraphAndValues readG2o(const std::string &g2oFile, const bool is3D,
                       KernelFunctionType kernelFunctionType) {
  if (is3D) {
    return load3DWithKernel(g2oFile, kernelFunctionType);
  } else {
    // just call load2D
    size_t maxIndex = 0;
    bool addNoise = false;
    bool smart = true;
    return load2D(g2oFile, SharedNoiseModel(), maxIndex, addNoise, smart,
                  NoiseFormatG2O, kernelFunctionType);
  }
}

/* ************************************************************************* */
void save2D(const NonlinearFactorGraph &graph, const Values &config,
            const noiseModel::Diagonal::shared_ptr model,
            const std::string &filename) {
  save2D(graph, config, model, filename, DatasetWriteOptions());
}

/* ************************************************************************* */
void writeG2o(const NonlinearFactorGraph &graph, const Values &estimate,
              const std::string &filename) {
  writeG2o(graph, estimate, filename, DatasetWriteOptions());
}

/* ************************************************************************* */
void writeG2o(const NonlinearFactorGraph &graph, const Values &estimate,
              const std::string &filename, const DatasetWriteOptions &options) {
  std::fstream stream(filename.c_str(), std::fstream::out);
  stream.exceptions(std::ios::failbit | std::ios::badbit);
  const int defaultDigits = static_cast<int>(stream.precision());
  const DoubleWriter writeVertex(stream, options.vertexPrecision,
                                 defaultDigits);
  const DoubleWriter writeMeasurement(stream, options.measurementPrecision,
                                      defaultDigits);
  // Tracked-landmark edges have always been written with twelve digits.
  const DoubleWriter writeTrackMeasurement(stream, options.measurementPrecision,
                                           12);
  // Writes " v0 v1 ..." with the given writer.
  auto writeValues = [&stream](const DoubleWriter &write,
                               std::initializer_list<double> values) {
    for (const double value : values) {
      stream << " ";
      write(value);
    }
  };

  // Use a lambda here to more easily modify behavior in future.
  auto index = [](gtsam::Key key) { return Symbol(key).index(); };

  // save 2D poses
  for (const auto &pair : estimate.extract<Pose2>()) {
    const Pose2 &pose = pair.second;
    stream << "VERTEX_SE2 " << index(pair.first);
    writeValues(writeVertex, {pose.x(), pose.y(), pose.theta()});
    stream << endl;
  }

  // save 3D poses
  for (const auto &pair : estimate.extract<Pose3>()) {
    const Pose3 &pose = pair.second;
    const Point3 t = pose.translation();
    const auto q = pose.rotation().toQuaternion();
    stream << "VERTEX_SE3:QUAT " << index(pair.first);
    writeValues(writeVertex, {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()});
    stream << endl;
  }

  // save 2D landmarks
  for (const auto &pair : extractLandmarks<Point2>(estimate)) {
    const Point2 &point = pair.second;
    stream << "VERTEX_XY " << index(pair.first);
    writeValues(writeVertex, {point.x(), point.y()});
    stream << endl;
  }

  // save 3D landmarks
  for (const auto &pair : extractLandmarks<Point3>(estimate)) {
    const Point3 &point = pair.second;
    stream << "VERTEX_TRACKXYZ " << index(pair.first);
    writeValues(writeVertex, {point.x(), point.y(), point.z()});
    stream << endl;
  }

  const bool hasTrackMeasurement = std::any_of(
      graph.begin(), graph.end(), [](const NonlinearFactor::shared_ptr &factor) {
        return static_cast<bool>(
            std::dynamic_pointer_cast<BearingRangeFactor<Pose3, Point3>>(
                factor));
      });
  if (hasTrackMeasurement) {
    // g2o requires an SE3 sensor offset parameter. BearingRangeFactor has no
    // offset, so serialize its measurements with an identity offset.
    stream << "PARAMS_SE3OFFSET 0 0 0 0 0 0 0 1" << endl;
  }

  // save edges (2D or 3D)
  for (const auto &factor_ : graph) {
    auto factor = std::dynamic_pointer_cast<BetweenFactor<Pose2>>(factor_);
    if (factor) {
      auto gaussianModel = poseEdgeGaussian(factor->noiseModel());
      Matrix3 Info = gaussianModel->R().transpose() * gaussianModel->R();
      Pose2 pose = factor->measured(); //.inverse();
      stream << "EDGE_SE2 " << index(factor->key<1>()) << " "
             << index(factor->key<2>());
      writeValues(writeMeasurement, {pose.x(), pose.y(), pose.theta()});
      for (size_t i = 0; i < 3; i++) {
        for (size_t j = i; j < 3; j++) {
          writeValues(writeMeasurement, {Info(i, j)});
        }
      }
      stream << endl;
    }

    auto factor3D = std::dynamic_pointer_cast<BetweenFactor<Pose3>>(factor_);

    if (factor3D) {
      auto gaussianModel = poseEdgeGaussian(factor3D->noiseModel());
      Matrix6 Info = gaussianModel->R().transpose() * gaussianModel->R();
      const Pose3 pose3D = factor3D->measured();
      const Point3 p = pose3D.translation();
      const auto q = pose3D.rotation().toQuaternion();
      stream << "EDGE_SE3:QUAT " << index(factor3D->key<1>()) << " "
             << index(factor3D->key<2>());
      writeValues(writeMeasurement,
                  {p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w()});

      // g2o's EDGE_SE3:QUAT stores information/precision of Pose3 in t,R order, unlike GTSAM:
      Matrix6 InfoG2o = I_6x6;
      InfoG2o.block<3, 3>(0, 0) = Info.block<3, 3>(3, 3); // cov translation
      InfoG2o.block<3, 3>(3, 3) = Info.block<3, 3>(0, 0); // cov rotation
      InfoG2o.block<3, 3>(0, 3) = Info.block<3, 3>(3, 0); // off diagonal R,t -> t,R
      InfoG2o.block<3, 3>(3, 0) = Info.block<3, 3>(0, 3); // off diagonal t,R -> R,t

      for (size_t i = 0; i < 6; i++) {
        for (size_t j = i; j < 6; j++) {
          writeValues(writeMeasurement, {InfoG2o(i, j)});
        }
      }
      stream << endl;
    }

    auto trackMeasurement =
        std::dynamic_pointer_cast<BearingRangeFactor<Pose3, Point3>>(factor_);
    if (trackMeasurement) {
      const Key poseKey = trackMeasurement->key<1>();
      const Key landmarkKey = trackMeasurement->key<2>();
      if (!estimate.exists(poseKey) || !estimate.exists(landmarkKey)) {
        throw std::invalid_argument(
            "writeG2o: EDGE_SE3_TRACKXYZ references a missing vertex");
      }
      try {
        estimate.at<Pose3>(poseKey);
        estimate.at<Point3>(landmarkKey);
      } catch (const ValuesIncorrectType &) {
        throw std::invalid_argument(
            "writeG2o: EDGE_SE3_TRACKXYZ requires Pose3 and Point3 vertices");
      }

      auto gaussianModel = std::dynamic_pointer_cast<noiseModel::Gaussian>(
          trackMeasurement->noiseModel());
      if (!gaussianModel) {
        throw std::invalid_argument(
            "writeG2o: EDGE_SE3_TRACKXYZ requires a Gaussian noise model");
      }

      const auto &measured = trackMeasurement->measured();
      const Unit3 &bearing = measured.bearing();
      const double range = measured.range();
      if (!std::isfinite(range) || range <= 0.0) {
        throw std::invalid_argument(
            "writeG2o: EDGE_SE3_TRACKXYZ must have positive finite range");
      }

      const Point3 kP = bearing.scaled(range);
      const Matrix3 J = bearingRangeToPointJacobian(bearing, range);
      const Matrix3 Jinv = J.inverse();
      const Matrix3 pointInformation =
          Jinv.transpose() * gaussianModel->information() * Jinv;
      validatePoint3Information(pointInformation);

      // By default twelve significant digits retain ample round-trip precision
      // while suppressing platform-dependent last-bit differences from Eigen.
      stream << "EDGE_SE3_TRACKXYZ " << index(poseKey) << " "
             << index(landmarkKey) << " 0";
      writeValues(writeTrackMeasurement, {kP.x(), kP.y(), kP.z()});
      for (size_t i = 0; i < 3; ++i) {
        for (size_t j = i; j < 3; ++j) {
          writeValues(writeTrackMeasurement, {pointInformation(i, j)});
        }
      }
      stream << endl;
    }
  }

  // Let load2D initialize missing poses from odometry before it reads BR.
  for (const auto &factor_ : graph) {
    auto bearingRange =
        std::dynamic_pointer_cast<BearingRangeFactor<Pose2, Point2>>(factor_);
    if (bearingRange) {
      // BR stores two standard deviations, so it only fits diagonal noise.
      auto diagonalModel = std::dynamic_pointer_cast<noiseModel::Diagonal>(
          bearingRange->noiseModel());
      if (diagonalModel && diagonalModel->dim() == 2) {
        const auto &measured = bearingRange->measured();
        const Vector2 sigmas = diagonalModel->sigmas();
        const Vector4 record{measured.bearing().theta(), measured.range(),
                             sigmas(0), sigmas(1)};
        // The reader cannot parse "nan" or "inf".
        if (record.allFinite()) {
          stream << "BR " << index(bearingRange->key<1>()) << " "
                 << index(bearingRange->key<2>());
          writeValues(writeMeasurement,
                      {record(0), record(1), record(2), record(3)});
          stream << endl;
        }
      }
    }
  }
  stream.close();
}

/* ************************************************************************* */
// parse quaternion in x,y,z,w order, and normalize to unit length
std::istream &operator>>(std::istream &is, Quaternion &q) {
  double x, y, z, w;
  is >> x >> y >> z >> w;
  const double norm = sqrt(w * w + x * x + y * y + z * z), f = 1.0 / norm;
  q = Quaternion(f * w, f * x, f * y, f * z);
  return is;
}

/* ************************************************************************* */
std::optional<std::pair<size_t, Pose3>> parseParameterSE3Offset(
    std::istream &is, const std::string &tag) {
  if (tag != "PARAMS_SE3OFFSET") return std::nullopt;

  size_t id;
  Point3 translation;
  Quaternion rotation;
  if (!(is >> id >> translation.x() >> translation.y() >> translation.z() >>
        rotation)) {
    throw std::invalid_argument("PARAMS_SE3OFFSET record is malformed");
  }
  return std::make_pair(id, Pose3(rotation, translation));
}

/* ************************************************************************* */
// parse Rot3 from roll, pitch, yaw
std::istream &operator>>(std::istream &is, Rot3 &R) {
  double yaw, pitch, roll;
  is >> roll >> pitch >> yaw; // notice order !
  R = Rot3::Ypr(yaw, pitch, roll);
  return is;
}

/* ************************************************************************* */
std::optional<std::pair<size_t, Pose3>> parseVertexPose3(std::istream &is,
                                                      const std::string &tag) {
  if (tag == "VERTEX3") {
    size_t id;
    double x, y, z;
    Rot3 R;
    is >> id >> x >> y >> z >> R;
    return std::make_pair(id, Pose3(R, {x, y, z}));
  } else if (tag == "VERTEX_SE3:QUAT") {
    size_t id;
    double x, y, z;
    Quaternion q;
    is >> id >> x >> y >> z >> q;
    return std::make_pair(id, Pose3(q, {x, y, z}));
  } else
    return std::nullopt;
}

template <>
GTSAM_EXPORT std::map<size_t, Pose3> parseVariables<Pose3>(
    const std::string &filename, size_t maxIndex) {
  return parseToMap<Pose3>(filename, parseVertexPose3, maxIndex);
}

/* ************************************************************************* */
std::optional<std::pair<size_t, Point3>> parseVertexPoint3(std::istream &is,
                                                        const std::string &tag) {
  if (tag == "VERTEX_TRACKXYZ") {
    size_t id;
    double x, y, z;
    is >> id >> x >> y >> z;
    return std::make_pair(id, Point3(x, y, z));
  } else
    return std::nullopt;
}

template <>
GTSAM_EXPORT std::map<size_t, Point3> parseVariables<Point3>(
    const std::string &filename, size_t maxIndex) {
  return parseToMap<Point3>(filename, parseVertexPoint3, maxIndex);
}

/* ************************************************************************* */
// Parse a symmetric covariance matrix (onlyupper-triangular part is stored)
std::istream &operator>>(std::istream &is, Matrix6 &m) {
  for (size_t i = 0; i < 6; i++)
    for (size_t j = i; j < 6; j++) {
      is >> m(i, j);
      m(j, i) = m(i, j);
    }
  return is;
}

/* ************************************************************************* */
template <> struct ParseMeasurement<BearingRange3D> {
  const std::map<size_t, Pose3> *offsets;

  std::optional<BinaryMeasurement<BearingRange3D>> operator()(
      std::istream &is, const std::string &tag) {
    if (tag != "EDGE_SE3_TRACKXYZ") return std::nullopt;

    size_t poseId, landmarkId, offsetId;
    Point3 kP;
    double i11, i12, i13, i22, i23, i33;
    if (!(is >> poseId >> landmarkId >> offsetId >> kP.x() >> kP.y() >>
          kP.z() >> i11 >> i12 >> i13 >> i22 >> i23 >> i33)) {
      throw std::invalid_argument("EDGE_SE3_TRACKXYZ record is malformed");
    }
    if (!offsets) {
      throw std::invalid_argument(
          "EDGE_SE3_TRACKXYZ references a missing PARAMS_SE3OFFSET");
    }
    const auto offset = offsets->find(offsetId);
    if (offset == offsets->end()) {
      throw std::invalid_argument(
          "EDGE_SE3_TRACKXYZ references a missing PARAMS_SE3OFFSET");
    }
    if (!offset->second.equals(Pose3(), 1e-9)) {
      throw std::invalid_argument(
          "EDGE_SE3_TRACKXYZ requires an identity PARAMS_SE3OFFSET");
    }
    if (!kP.allFinite()) {
      throw std::invalid_argument(
          "EDGE_SE3_TRACKXYZ measurement contains non-finite values");
    }

    const double range = kP.norm();
    if (!std::isfinite(range) || range <= 0.0) {
      throw std::invalid_argument(
          "EDGE_SE3_TRACKXYZ measurement must have positive finite range");
    }

    const Matrix3 pointInformation{{i11, i12, i13},
                                   {i12, i22, i23},
                                   {i13, i23, i33}};
    validatePoint3Information(pointInformation);

    const Unit3 bearing = Unit3::FromPoint3(kP);
    const Matrix3 J = bearingRangeToPointJacobian(bearing, range);
    const Matrix3 bearingRangeInformation =
        J.transpose() * pointInformation * J;
    validatePoint3Information(bearingRangeInformation);

    return BinaryMeasurement<BearingRange3D>(
        poseId, L(landmarkId), BearingRange3D(bearing, range),
        noiseModel::Gaussian::Information(bearingRangeInformation));
  }
};

/* ************************************************************************* */
// Pose3 measurement parser
template <> struct ParseMeasurement<Pose3> {
  // The arguments
  std::shared_ptr<Sampler> sampler;
  size_t maxIndex;
  KernelFunctionType kernelFunctionType = KernelFunctionTypeNONE;

  // The actual parser
  std::optional<BinaryMeasurement<Pose3>> operator()(std::istream &is,
                                                       const std::string &tag) {
    if (tag != "EDGE3" && tag != "EDGE_SE3:QUAT")
      return std::nullopt;

    // parse ids and optionally filter
    size_t id1, id2;
    is >> id1 >> id2;
    if (maxIndex && (id1 > maxIndex || id2 > maxIndex))
      return std::nullopt;

    Matrix6 m;
    if (tag == "EDGE3") {
      double x, y, z;
      Rot3 R;
      is >> x >> y >> z >> R >> m;
      Pose3 T12(R, {x, y, z});
      //  optionally add noise
      if (sampler)
        T12 = sampler->perturb(T12);

      const auto model = noiseModel::Gaussian::Information(m);
      return BinaryMeasurement<Pose3>(
          id1, id2, T12, wrapNoiseModel(model, kernelFunctionType, "load3D"));
    } else if (tag == "EDGE_SE3:QUAT") {
      double x, y, z;
      Quaternion q;
      is >> x >> y >> z >> q >> m;

      Pose3 T12(q, {x, y, z});
      //  optionally add noise
      if (sampler)
        T12 = sampler->perturb(T12);

      // g2o's EDGE_SE3:QUAT stores information/precision of Pose3 in t,R order, unlike GTSAM:
      Matrix6 mgtsam;
      mgtsam.block<3, 3>(0, 0) = m.block<3, 3>(3, 3); // info rotation
      mgtsam.block<3, 3>(3, 3) = m.block<3, 3>(0, 0); // info translation
      mgtsam.block<3, 3>(3, 0) = m.block<3, 3>(0, 3); // off diagonal g2o t,R -> GTSAM R,t
      mgtsam.block<3, 3>(0, 3) = m.block<3, 3>(3, 0); // off diagonal g2o R,t -> GTSAM t,R
      SharedNoiseModel model = noiseModel::Gaussian::Information(mgtsam);

      return BinaryMeasurement<Pose3>(
          id1, id2, T12, wrapNoiseModel(model, kernelFunctionType, "load3D"));
    } else
      return std::nullopt;
  }
};

/* ************************************************************************* */
// Implementation of parseMeasurements for Pose3
template <>
GTSAM_EXPORT
std::vector<BinaryMeasurement<Pose3>>
parseMeasurements(const std::string &filename,
                  const noiseModel::Diagonal::shared_ptr &model,
                  size_t maxIndex) {
  ParseMeasurement<Pose3> parse{model ? createSampler(model) : nullptr,
                                maxIndex};
  return parseToVector<BinaryMeasurement<Pose3>>(filename, parse);
}

/* ************************************************************************* */
// Implementation of parseMeasurements for Rot3, which converts from Pose3

// Extract Rot3 measurement from Pose3 measurement
static BinaryMeasurement<Rot3> convert(const BinaryMeasurement<Pose3> &p) {
  auto gaussian =
      std::dynamic_pointer_cast<noiseModel::Gaussian>(p.noiseModel());
  if (!gaussian)
    throw std::invalid_argument(
        "parseMeasurements<Rot3> can only convert Pose3 measurements "
        "with Gaussian noise models.");
  const Matrix6 M = gaussian->covariance();
  return BinaryMeasurement<Rot3>(
      p.key1(), p.key2(), p.measured().rotation(),
      noiseModel::Gaussian::Covariance(M.block<3, 3>(0, 0), true));
}

template <>
GTSAM_EXPORT
std::vector<BinaryMeasurement<Rot3>>
parseMeasurements(const std::string &filename,
                  const noiseModel::Diagonal::shared_ptr &model,
                  size_t maxIndex) {
  auto poses = parseMeasurements<Pose3>(filename, model, maxIndex);
  std::vector<BinaryMeasurement<Rot3>> result;
  result.reserve(poses.size());
  for (const auto &p : poses)
    result.push_back(convert(p));
  return result;
}

/* ************************************************************************* */
// Implementation of parseFactors for Pose3
template <>
GTSAM_EXPORT
std::vector<BetweenFactor<Pose3>::shared_ptr>
parseFactors<Pose3>(const std::string &filename,
                    const noiseModel::Diagonal::shared_ptr &model,
                    size_t maxIndex) {
  ParseFactor<Pose3> parse({model ? createSampler(model) : nullptr, maxIndex});
  return parseToVector<BetweenFactor<Pose3>::shared_ptr>(filename, parse);
}

/* ************************************************************************* */
GraphAndValues load3D(const std::string &filename) {
  return load3DWithKernel(filename, KernelFunctionTypeNONE);
}

static GraphAndValues load3DWithKernel(const std::string &filename,
                                       KernelFunctionType kernelFunctionType) {
  auto graph = std::make_shared<NonlinearFactorGraph>();
  auto initial = std::make_shared<Values>();
  std::map<size_t, Pose3> offsets;

  // Parse all vertices and parameters first so edges may precede them.
  Parser<int> parseVertex = [&](std::istream &is, const std::string &tag) {
    if (auto indexedPose = parseVertexPose3(is, tag)) {
      initial->insert(indexedPose->first, indexedPose->second);
    } else if (auto indexedLandmark = parseVertexPoint3(is, tag)) {
      initial->insert(L(indexedLandmark->first), indexedLandmark->second);
    } else if (auto indexedOffset = parseParameterSE3Offset(is, tag)) {
      offsets.emplace(indexedOffset->first, indexedOffset->second);
    }
    return 0;
  };
  parseLines(filename, parseVertex);

  // Parse factors without synthesizing any missing vertices.
  ParseFactor<Pose3> parseFactor({nullptr, 0, kernelFunctionType});
  ParseMeasurement<BearingRange3D> parseTrackMeasurement{&offsets};
  Parser<int> parseFactorLine = [&](std::istream &is, const std::string &tag) {
    if (auto factor = parseFactor(is, tag)) {
      graph->push_back(*factor);
    } else if (auto measurement = parseTrackMeasurement(is, tag)) {
      const Key poseKey = measurement->key1();
      const Key landmarkKey = measurement->key2();
      if (!initial->exists(poseKey) || !initial->exists(landmarkKey)) {
        throw std::invalid_argument(
            "EDGE_SE3_TRACKXYZ references a missing pose or landmark vertex");
      }
      try {
        initial->at<Pose3>(poseKey);
        initial->at<Point3>(landmarkKey);
      } catch (const ValuesIncorrectType &) {
        throw std::invalid_argument(
            "EDGE_SE3_TRACKXYZ requires Pose3 and Point3 vertices");
      }
      graph->emplace_shared<BearingRangeFactor<Pose3, Point3>>(
          poseKey, landmarkKey, measurement->measured(),
          measurement->noiseModel());
    }
    return 0;
  };
  parseLines(filename, parseFactorLine);

  return {graph, initial};
}

// Wrapper-friendly versions of parseFactors<Pose2> and parseFactors<Pose2>
BetweenFactorPose2s
parse2DFactors(const std::string &filename,
               const noiseModel::Diagonal::shared_ptr &model, size_t maxIndex) {
  return parseFactors<Pose2>(filename, model, maxIndex);
}

BetweenFactorPose3s
parse3DFactors(const std::string &filename,
               const noiseModel::Diagonal::shared_ptr &model, size_t maxIndex) {
  return parseFactors<Pose3>(filename, model, maxIndex);
}

} // namespace gtsam

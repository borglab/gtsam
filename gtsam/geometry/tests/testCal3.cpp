/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// testCal3.cpp checks loading the five camera intrinsics from disk.
// Written by OpenAI Codex for Tom Hundley.

#include <CppUnitLite/TestHarness.h>
#include <gtsam/geometry/Cal3.h>

#include <chrono>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <system_error>

using namespace gtsam;

namespace {
namespace fs = std::filesystem;

// Use a relative ASCII name in the test working directory. Cal3 takes a
// narrow string, and the system temporary path may not be representable.
class CalibrationDirectory {
 public:
  CalibrationDirectory() {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    const auto prefix = "gtsam-testCal3-" + std::to_string(stamp) + "-";
    std::error_code error;
    for (int i = 0; i < 100; ++i) {
      path_ = prefix + std::to_string(i);
      if (fs::create_directory(path_, error)) return;
    }
    throw std::runtime_error("Cannot create calibration test directory");
  }

  ~CalibrationDirectory() {
    std::error_code ignored;
    fs::remove(path_ / "calibration_info.txt", ignored);
    fs::remove(path_, ignored);
  }

  std::string path() const { return path_.string(); }

  void write(const std::string& contents) const {
    std::ofstream file;
    file.exceptions(std::ios::badbit | std::ios::failbit);
    file.open(path_ / "calibration_info.txt");
    file << contents;
    file.close();
  }

 private:
  fs::path path_;
};
}  // namespace

/* ************************************************************************* */
// A complete fifth value needs no trailing newline.
TEST(Cal3, LoadCalibration) {
  const CalibrationDirectory directory;
  directory.write("1 1 0 0 0");
  EXPECT(Cal3().equals(Cal3(directory.path())));
  const Cal3 expected(500.1, 501, -0.5, 320, 240);
  directory.write("500.1 501 -0.5 320 240");
  EXPECT(expected.equals(Cal3(directory.path())));
  directory.write("500.1 501\n-0.5 320 240\n");
  EXPECT(expected.equals(Cal3(directory.path())));
  directory.write("500.1 501 -0.5 320 240 # left camera\n");
  EXPECT(expected.equals(Cal3(directory.path())));
}

/* ************************************************************************* */
// Never return a partially initialized calibration when extraction fails.
TEST(Cal3, RejectIncompleteCalibration) {
  const CalibrationDirectory directory;
  CHECK_EXCEPTION(Cal3{directory.path()}, std::runtime_error);
  for (const auto* contents : {"", "500 501 -0.5 320", "500 bad 0 320 240",
                               "500 501 -0.5 320 bad",
                               "500, 501, -0.5, 320, 240"}) {
    directory.write(contents);
    CHECK_EXCEPTION(Cal3{directory.path()}, std::runtime_error);
  }
}

/* ************************************************************************* */
int main() {
  TestResult tr;
  return TestRegistry::runAllTests(tr);
}
/* ************************************************************************* */

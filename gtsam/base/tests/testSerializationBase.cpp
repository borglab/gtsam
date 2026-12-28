/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file testSerializationBase.cpp
 * @brief
 * @author Richard Roberts
 * @date Feb 7, 2012
 */

#include <gtsam/inference/Key.h>

#include <gtsam/base/ConcurrentMap.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/MatrixSerialization.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/FastList.h>
#include <gtsam/base/FastMap.h>
#include <gtsam/base/FastSet.h>
#include <gtsam/base/FastVector.h>

#include <gtsam/base/serializationTestHelpers.h>
#include <gtsam/base/std_optional_serialization.h>
#include <CppUnitLite/TestHarness.h>

#include <boost/version.hpp>

using namespace std;
using namespace gtsam;
using namespace gtsam::serializationTestHelpers;

Vector v1 = Vector2(1.0, 2.0);
Vector v2 = Vector2(3.0, 4.0);
Vector v3 = Vector2(5.0, 6.0);

/* ************************************************************************* */
TEST (Serialization, FastList) {
  FastList<Vector> list;
  list.push_back(v1);
  list.push_back(v2);
  list.push_back(v3);

  EXPECT(equality(list));
  EXPECT(equalityXML(list));
  EXPECT(equalityBinary(list));
}

/* ************************************************************************* */
TEST (Serialization, FastMap) {
  FastMap<int, Vector> map;
  map.insert(make_pair(1, v1));
  map.insert(make_pair(2, v2));
  map.insert(make_pair(3, v3));

  EXPECT(equality(map));
  EXPECT(equalityXML(map));
  EXPECT(equalityBinary(map));
}

/* ************************************************************************* */
TEST (Serialization, FastSet) {
  KeySet set;
  set.insert(1);
  set.insert(2);
  set.insert(3);

  EXPECT(equality(set));
  EXPECT(equalityXML(set));
  EXPECT(equalityBinary(set));
}

/* ************************************************************************* */
TEST (Serialization, FastVector) {
  FastVector<Vector> vector;
  vector.push_back(v1);
  vector.push_back(v2);
  vector.push_back(v3);

  EXPECT(equality(vector));
  EXPECT(equalityXML(vector));
  EXPECT(equalityBinary(vector));
}

/* ************************************************************************* */
TEST (Serialization, matrix_vector) {
  EXPECT(equality<Vector>(Vector{{1.0, 2.0, 3.0, 4.0}}));
  EXPECT(equality<Vector2>(Vector2(1.0, 2.0)));
  EXPECT(equality<Vector3>(Vector3(1.0, 2.0, 3.0)));
  EXPECT(equality<Vector6>(Vector6{1.0, 2.0, 3.0, 4.0, 5.0, 6.0}));
  EXPECT(equality<Matrix>(Matrix{{1.0, 2.0}, {3.0, 4.0}}));

  EXPECT(equalityXML<Vector>(Vector{{1.0, 2.0, 3.0, 4.0}}));
  EXPECT(equalityXML<Vector2>(Vector2(1.0, 2.0)));
  EXPECT(equalityXML<Vector3>(Vector3(1.0, 2.0, 3.0)));
  EXPECT(equalityXML<Vector6>(Vector6{1.0, 2.0, 3.0, 4.0, 5.0, 6.0}));
  EXPECT(equalityXML<Matrix>(Matrix{{1.0, 2.0}, {3.0, 4.0}}));

  EXPECT(equalityBinary<Vector>(Vector{{1.0, 2.0, 3.0, 4.0}}));
  EXPECT(equalityBinary<Vector2>(Vector2(1.0, 2.0)));
  EXPECT(equalityBinary<Vector3>(Vector3(1.0, 2.0, 3.0)));
  EXPECT(equalityBinary<Vector6>(Vector6{1.0, 2.0, 3.0, 4.0, 5.0, 6.0}));
  EXPECT(equalityBinary<Matrix>(Matrix{{1.0, 2.0}, {3.0, 4.0}}));
}

/* ************************************************************************* */
TEST (Serialization, ConcurrentMap) {

  ConcurrentMap<int, std::string> map;

  map.insert(make_pair(1, "apple"));
  map.insert(make_pair(2, "banana"));

  std::string binaryPath = "saved_map.dat";
    try {
    std::ofstream outputStream(binaryPath);
    boost::archive::binary_oarchive outputArchive(outputStream);
    outputArchive << map;
  } catch(...) {
    EXPECT(false);
  }

  // Verify that the existing map contents are replaced by the archive data
  ConcurrentMap<int, std::string> mapFromDisk;
  mapFromDisk.insert(make_pair(3, "clam"));
  EXPECT(mapFromDisk.exists(3));
  try {
    std::ifstream ifs(binaryPath);
    boost::archive::binary_iarchive inputArchive(ifs);
    inputArchive >> mapFromDisk;
  } catch(...) {
    EXPECT(false);
  }
  EXPECT(mapFromDisk.exists(1));
  EXPECT(mapFromDisk.exists(2));
  EXPECT(!mapFromDisk.exists(3));
}

/* ************************************************************************* */
namespace vector_format {

// Returns the words of a text archive after its header and library version.
std::vector<std::string> archiveWords(const std::string& archive) {
  std::istringstream stream(archive);
  std::string word;
  for (int i = 0; i < 3; ++i) stream >> word;
  std::vector<std::string> words;
  while (stream >> word) words.push_back(word);
  return words;
}

// Column vectors keep the vector format (no column count) in a file that
// includes only MatrixSerialization.h, so other files can read its archives.
TEST(Serialization, VectorFormat) {
  // Tracking level, version, size, then the 2 values.
  const Vector dynamic = Vector2(0.5, 2.0);
  EXPECT_LONGS_EQUAL(5, archiveWords(serializeToString(dynamic)).size());

  // Tracking level, version, then the 3 values, without a size.
  const Vector3 fixed(1.0, 2.0, 3.0);
  EXPECT_LONGS_EQUAL(5, archiveWords(serializeToString(fixed)).size());
}

}  // namespace vector_format
/* ************************************************************************* */

/* ************************************************************************* */
namespace nonfinite_numbers {

using Limits = std::numeric_limits<double>;

// Infinity and NaN between ordinary and extreme numbers.
const Vector kNumbers{{Limits::infinity(), 1.5, -Limits::infinity(), -2.5e-300,
                       Limits::quiet_NaN(), 0.0, -0.0, Limits::max(),
                       -Limits::min(), Limits::infinity()}};

// Whether all numbers are the same, including the signs of zero and infinity.
bool same(const Vector& a, const Vector& b) {
  if (a.size() != b.size()) return false;
  for (Eigen::Index i = 0; i < a.size(); ++i) {
    if (std::isnan(a(i)) != std::isnan(b(i))) return false;
    if (std::isnan(a(i))) continue;
    if (a(i) != b(i) || std::signbit(a(i)) != std::signbit(b(i))) return false;
  }
  return true;
}

// Every format can read back all numbers that it writes, from a string and from
// a file.
TEST(Serialization, NonfiniteNumbers) {
  Vector text, textFile, xml, xmlFile, binary;
  roundtrip(kNumbers, text);
  roundtripFile(kNumbers, textFile);
  roundtripXML(kNumbers, xml);
  roundtripXMLFile(kNumbers, xmlFile);
  roundtripBinary(kNumbers, binary);
  for (const Vector& actual : {text, textFile, xml, xmlFile, binary})
    EXPECT(same(kNumbers, actual));
}

// Visual C++ adds the kind of NaN in parentheses. Other words are still errors,
// and so is a missing separator, which could change the next number.
TEST(Serialization, WordsForNonfiniteNumbers) {
  const Vector2 expected(Limits::quiet_NaN(), 1.0);
  const std::string archive = serialize(expected);
  const auto replaceNaN = [&archive](const std::string& word) {
    std::string result = archive;
    return result.replace(result.find("nan"), 3, word);
  };
  for (const std::string word : {"-nan", "nan(ind)", "-nan(ind)", "nan(snan)"}) {
    Vector2 actual;
    deserialize(replaceNaN(word), actual);
    EXPECT(same(expected, actual));
  }
  std::vector<std::string> malformed{"nap", "in", "-", "nan(ind"};
#if BOOST_VERSION < 109300
  // Since version 1.93, Boost reads these words itself. It then also accepts a
  // second sign or a missing separator, which no archive contains.
  malformed.insert(malformed.end(), {"--1", "inf12.0", "nan0.5", "-inf.52"});
#endif
  for (const std::string& word : malformed) {
    Vector2 actual;
    CHECK_EXCEPTION(deserialize(replaceNaN(word), actual),
                    boost::archive::archive_exception);
  }
}

// A stream may hold several archives and have its own locale, here with a
// decimal comma. Reading an archive leaves that locale in place.
TEST(Serialization, NonfiniteNumbersInStream) {
  struct DecimalComma : std::numpunct<char> {
    char do_decimal_point() const override { return ','; }
  };
  const std::locale locale(std::locale::classic(), new DecimalComma);
  std::stringstream stream;
  stream.imbue(locale);
  serializeToStream(kNumbers, stream);
  serializeToStream(v1, stream);

  Vector first, second;
  deserializeFromStream(stream, first);
  EXPECT(stream.getloc() == locale);
  deserializeFromStream(stream, second);
  EXPECT(same(kNumbers, first));
  EXPECT(same(v1, second));
}

// A stream that already has its own way to read numbers keeps it.
TEST(Serialization, StreamWithItsOwnNumberReader) {
  struct TimesTen : std::num_get<char> {
    using std::num_get<char>::do_get;
    iter_type do_get(iter_type it, iter_type end, std::ios_base& stream,
                     std::ios_base::iostate& state,
                     double& value) const override {
      it = std::num_get<char>::do_get(it, end, stream, state, value);
      value *= 10.0;
      return it;
    }
  };
  std::stringstream stream;
  serializeToStream(v1, stream);
  stream.imbue(std::locale(stream.getloc(), new TimesTen));

  Vector actual;
  deserializeFromStream(stream, actual);
  EXPECT(assert_equal(Vector(10.0 * v1), actual));
}

}  // namespace nonfinite_numbers
/* ************************************************************************* */

int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */

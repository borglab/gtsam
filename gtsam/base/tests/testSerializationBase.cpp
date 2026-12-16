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
int main() { TestResult tr; return TestRegistry::runAllTests(tr); }
/* ************************************************************************* */

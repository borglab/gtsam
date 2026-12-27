set(test_link_libraries gtsam)
set(tests_excluded "")

if(GTSAM_HAVE_GEOGRAPHICLIB)
  list(APPEND test_link_libraries GeographicLib::GeographicLib)
else()
  list(APPEND tests_excluded testGPSFactor.cpp)
endif()

if (NOT GTSAM_ENABLE_BOOST_SERIALIZATION)
  list(APPEND tests_excluded testSerializationGnss.cpp)
endif()

gtsamAddTestsGlob(gnss "test*.cpp" "${tests_excluded}" "${test_link_libraries}")

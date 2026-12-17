# Install headers
file(GLOB navigation_headers "*.h")
install(FILES ${navigation_headers} DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/gtsam/navigation)

# Add all tests
add_subdirectory(tests)

# Only the standalone CarrierPhaseFactor wraps its deprecated constructor.
# The wrapper parser understands comments but does not run the C++ preprocessor.
if(NOT GTSAM_ALLOW_DEPRECATED_SINCE_V43)
  set(GNSS_LEGACY_BEGIN "/*")
  set(GNSS_LEGACY_END "*/")
endif()
configure_file(navigation_gnss.i.in navigation_gnss.i @ONLY)

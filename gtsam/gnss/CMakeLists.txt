# Install headers
file(GLOB gnss_headers "*.h")
install(FILES ${gnss_headers} DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/gtsam/gnss)

# Add all tests
add_subdirectory(tests)

# The wrapper parser does not run the C++ preprocessor. Comment out deprecated
# GNSS declarations in the generated interface when 4.3 compatibility is off.
if(NOT GTSAM_ALLOW_DEPRECATED_SINCE_V43)
  set(GNSS_LEGACY_BEGIN "/*")
  set(GNSS_LEGACY_END "*/")
endif()
configure_file(gnss.i.in gnss.i @ONLY)

# Install headers
file(GLOB gnss_headers "*.h")
install(FILES ${gnss_headers} DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/gtsam/gnss)

# Add all tests
add_subdirectory(tests)

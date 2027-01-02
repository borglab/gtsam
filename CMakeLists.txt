cmake_minimum_required(VERSION 3.22)

# Set the project name and version
project(gtwrap VERSION 1.0)

# ##############################################################################
# General configuration

include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/GtwrapUtils.cmake)
gtwrap_get_python_version(${WRAP_PYTHON_VERSION})

# Set the variables to be used for the cmake config file.
# lib/cmake/<name>/ is one of the locations find_package searches on every
# platform. The Windows layout used previously, CMake/<name>/, is not: CMake
# looks in <prefix>/CMake/ but not in a package subdirectory below it, so
# find_package(gtwrap) could never succeed there.
set(INSTALL_CMAKE_DIR lib/cmake/${PROJECT_NAME})

set(INSTALL_LIB_DIR lib/${PROJECT_NAME})
set(INSTALL_BIN_DIR bin/${PROJECT_NAME})
set(INSTALL_INCLUDE_DIR include/${PROJECT_NAME})

option(GTWRAP_ADD_DOCSTRINGS "Whether to add docstrings to the Python bindings from Doxygen-generated XML located at {project_root}/xml" OFF)
option(GTWRAP_USE_SYSTEM_PYBIND "Find and use system-installed pybind11 instead of installing the bundled copy" OFF)

# ##############################################################################
# Package Configuration

# Helper functions for generating the gtwrapConfig.cmake file correctly.
include(CMakePackageConfigHelpers)

# Configure the config file which is used for `find_package`.
configure_package_config_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/cmake/gtwrapConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/cmake/gtwrapConfig.cmake
  INSTALL_DESTINATION "${INSTALL_CMAKE_DIR}"
  PATH_VARS INSTALL_CMAKE_DIR INSTALL_LIB_DIR INSTALL_BIN_DIR
            INSTALL_INCLUDE_DIR)

# Set all the install paths
set(GTWRAP_CMAKE_INSTALL_DIR ${INSTALL_CMAKE_DIR})
set(GTWRAP_LIB_INSTALL_DIR ${INSTALL_LIB_DIR})
set(GTWRAP_BIN_INSTALL_DIR ${INSTALL_BIN_DIR})
set(GTWRAP_INCLUDE_INSTALL_DIR ${INSTALL_INCLUDE_DIR})

# ##############################################################################
# Install the package

# Install CMake scripts to the standard CMake script directory.
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/cmake/gtwrapConfig.cmake
              cmake/MatlabWrap.cmake cmake/PybindWrap.cmake
              cmake/GtwrapUtils.cmake DESTINATION "${GTWRAP_CMAKE_INSTALL_DIR}")

# Configure the include directory for matlab.h This allows the #include to be
# either gtwrap/matlab.h, wrap/matlab.h or something custom.
if(NOT DEFINED GTWRAP_INCLUDE_NAME)
  set(GTWRAP_INCLUDE_NAME
      "gtwrap"
      CACHE INTERNAL "Directory name for Matlab includes")
endif()

configure_file(${PROJECT_SOURCE_DIR}/templates/matlab_wrapper.tpl.in
               ${PROJECT_SOURCE_DIR}/gtwrap/matlab_wrapper/matlab_wrapper.tpl)

# Install the gtwrap python package as a directory so it can be found  by CMake
# for wrapping.
install(DIRECTORY gtwrap DESTINATION "${GTWRAP_LIB_INSTALL_DIR}")

# Install pybind11 so gtwrapConfig.cmake can load it when not using a system
# installation.
if(NOT GTWRAP_USE_SYSTEM_PYBIND)
  install(DIRECTORY pybind11 DESTINATION "${GTWRAP_LIB_INSTALL_DIR}")
endif()

# Install wrapping scripts as binaries to `CMAKE_INSTALL_PREFIX/bin` so they can
# be invoked for wrapping. We use DESTINATION (instead of TYPE) so we can
# support older CMake versions.
install(PROGRAMS scripts/pybind_wrap.py scripts/matlab_wrap.py
        DESTINATION "${GTWRAP_BIN_INSTALL_DIR}")

# Install the headers to `CMAKE_INSTALL_PREFIX/include/gtwrap`.
install(FILES matlab.h pybind_eigen.h
        DESTINATION "${GTWRAP_INCLUDE_INSTALL_DIR}")

string(ASCII 27 Esc)
set(gtwrap "${Esc}[1;36mgtwrap${Esc}[m")
message(STATUS "${gtwrap} Package config : ${GTWRAP_CMAKE_INSTALL_DIR}")
message(STATUS "${gtwrap} version        : ${PROJECT_VERSION}")
message(STATUS "${gtwrap} CMake path     : ${GTWRAP_CMAKE_INSTALL_DIR}")
message(STATUS "${gtwrap} library path   : ${GTWRAP_LIB_INSTALL_DIR}")
message(STATUS "${gtwrap} binary path    : ${GTWRAP_BIN_INSTALL_DIR}")
message(STATUS "${gtwrap} header path    : ${GTWRAP_INCLUDE_INSTALL_DIR}")

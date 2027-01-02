set(PROJECT_PYTHON_SOURCE_DIR ${PROJECT_SOURCE_DIR}/python)
set(GTSAM_PYTHON_BUILD_DIRECTORY ${PROJECT_BINARY_DIR}/python)

if (NOT GTSAM_BUILD_PYTHON)
    return()
endif()

# Generate setup.py.
file(READ "${PROJECT_SOURCE_DIR}/README.md" README_CONTENTS)
configure_file(${PROJECT_PYTHON_SOURCE_DIR}/setup.py.in
               ${GTSAM_PYTHON_BUILD_DIRECTORY}/setup.py)

set(WRAP_BUILD_TYPE_POSTFIXES ${GTSAM_BUILD_TYPE_POSTFIXES})

include(PybindWrap)

macro(SET_PYTHON_TARGET_PROPERTIES PYTHON_TARGET OUTPUT_NAME OUTPUT_DIRECTORY)
    set_target_properties(${PYTHON_TARGET} PROPERTIES
        INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
        INSTALL_RPATH_USE_LINK_PATH TRUE
        OUTPUT_NAME "${OUTPUT_NAME}"
        LIBRARY_OUTPUT_DIRECTORY "${OUTPUT_DIRECTORY}"
        DEBUG_POSTFIX "" # Otherwise you will have a wrong name
        RELWITHDEBINFO_POSTFIX "" # Otherwise you will have a wrong name
        MINSIZEREL_POSTFIX "" # Otherwise you will have a wrong name
        TIMING_POSTFIX "" # Otherwise you will have a wrong name
        PROFILING_POSTFIX "" # Otherwise you will have a wrong name
    )
endmacro()

############################################################
## Load the necessary files to compile the wrapper

# Load the pybind11 code

# This is required to avoid an error in modern pybind11 cmake scripts:
if(POLICY CMP0057)
    cmake_policy(SET CMP0057 NEW)
endif()

if(GTSAM_USE_SYSTEM_PYBIND)
    # try to find pybind11 on system
    find_package(pybind11 REQUIRED)
else()
    # Use bundled pybind11 version
    add_subdirectory(${PROJECT_SOURCE_DIR}/wrap/pybind11 pybind11)
endif()

# Set the wrapping script variable
set(PYBIND_WRAP_SCRIPT "${PROJECT_SOURCE_DIR}/wrap/scripts/pybind_wrap.py")

# Disable pybind11's default LTO for wrapper modules to improve link times.
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION OFF)
############################################################

add_custom_target(gtsam_header DEPENDS "${PROJECT_SOURCE_DIR}/gtsam/gtsam.i")
add_custom_target(gtsam_unstable_header DEPENDS "${PROJECT_SOURCE_DIR}/gtsam_unstable/gtsam_unstable.i")

# ignoring the non-concrete types (type aliases)
set(ignore
    gtsam::Errors
    gtsam::Point2
    gtsam::Point3
    gtsam::ISAM2ThresholdMapValue
    gtsam::FactorIndices
    gtsam::FactorIndexSet
    gtsam::IndexPairSet
    gtsam::IndexPairSetMap
    gtsam::IndexPairVector
    gtsam::BetweenFactorPose2s
    gtsam::BetweenFactorPose3s
    gtsam::BetweenFactorSL4s
    gtsam::FixedLagSmootherKeyTimestampMap
    gtsam::FixedLagSmootherKeyTimestampMapValue
    gtsam::Point2Vector
    gtsam::Point2Pairs
    gtsam::Point3Pairs
    gtsam::Pose3Pairs
    gtsam::Pose3Vector
    gtsam::Rot3Vector
    gtsam::KeyVector
    gtsam::BinaryMeasurementsPoint3
    gtsam::BinaryMeasurementsUnit3
    gtsam::BinaryMeasurementsRot3
    gtsam::DiscreteKey
    gtsam::KeyPairDoubleMap
    gtsam::gtsfm::MatchIndicesMap
    gtsam::gtsfm::KeypointsVector
    gtsam::gtsfm::SfmTrack2dVector)

# PreintegratedImuMeasurements is already the configured backend specialization.
# Skip registering that specialization a second time under its explicit name;
# gtsam.tpl adds the explicit Python name as an alias after binding completes.
if(GTSAM_LIEGROUP_PREINTEGRATION)
    list(APPEND ignore
        "gtsam::PreintegratedImuMeasurementsT<gtsam::LieGroupPreintegration>")
elseif(GTSAM_TANGENT_PREINTEGRATION)
    list(APPEND ignore
        "gtsam::PreintegratedImuMeasurementsT<gtsam::TangentPreintegration>")
else()
    list(APPEND ignore
        "gtsam::PreintegratedImuMeasurementsT<gtsam::ManifoldPreintegration>")
endif()

set(interface_headers
    ${PROJECT_SOURCE_DIR}/gtsam/gtsam.i
    ${PROJECT_SOURCE_DIR}/gtsam/base/base.i
    ${PROJECT_SOURCE_DIR}/gtsam/inference/inference.i
    ${PROJECT_SOURCE_DIR}/gtsam/discrete/discrete.i
    ${PROJECT_SOURCE_DIR}/gtsam/geometry/geometry.i
    ${PROJECT_SOURCE_DIR}/gtsam/geometry/cameras.i
    ${PROJECT_SOURCE_DIR}/gtsam/linear/linear.i
    ${PROJECT_SOURCE_DIR}/gtsam/nonlinear/values.i
    ${PROJECT_SOURCE_DIR}/gtsam/nonlinear/nonlinear.i
    ${PROJECT_SOURCE_DIR}/gtsam/nonlinear/nonlinear_continuous_time.i
    ${PROJECT_SOURCE_DIR}/gtsam/nonlinear/custom.i
    ${PROJECT_SOURCE_DIR}/gtsam/constrained/constrained.i
    ${PROJECT_SOURCE_DIR}/gtsam/certifiable/certifiable.i
    ${PROJECT_SOURCE_DIR}/gtsam/symbolic/symbolic.i
    ${PROJECT_SOURCE_DIR}/gtsam/sam/sam.i
    ${PROJECT_SOURCE_DIR}/gtsam/slam/slam.i
    ${PROJECT_SOURCE_DIR}/gtsam/slam/slam_synchronization.i
    ${PROJECT_SOURCE_DIR}/gtsam/slam/slam_smart_projection.i
    ${PROJECT_SOURCE_DIR}/gtsam/sfm/sfm.i
    ${PROJECT_SOURCE_DIR}/gtsam/hybrid/hybrid.i
    ${PROJECT_SOURCE_DIR}/gtsam/navigation/navigation.i
    ${PROJECT_SOURCE_DIR}/gtsam/navigation/navigation_geometric.i
    ${PROJECT_BINARY_DIR}/gtsam/gnss/gnss.i
    ${PROJECT_SOURCE_DIR}/gtsam/gnss/gnss_ambiguity.i
    ${PROJECT_SOURCE_DIR}/gtsam/planning/planning.i
    ${PROJECT_SOURCE_DIR}/gtsam/basis/basis.i
)

if(GTSAM_USE_MOSEK)
    list(APPEND interface_headers
        ${PROJECT_SOURCE_DIR}/gtsam/certifiable/certifiable_mosek.i
    )
    # Use pybind11's native STL conversions instead of container proxy classes.
    list(APPEND ignore
        "std::map<std::string, double>"
        "std::map<gtsam::Key, gtsam::DenseIndex>")
endif()

if(GTSAM_ENABLE_CUDA)
    list(APPEND interface_headers
        ${PROJECT_SOURCE_DIR}/gtsam/linear/cuda/cuda_linear.i
        ${PROJECT_SOURCE_DIR}/gtsam/nonlinear/cuda/cuda_nonlinear.i
        ${PROJECT_SOURCE_DIR}/gtsam/sfm/cuda/cuda_sfm.i
    )
endif()

set(GTSAM_PYTHON_TARGET gtsam_py)
set(GTSAM_PYTHON_UNSTABLE_TARGET gtsam_unstable_py)

set(GTSAM_OUTPUT_NAME "gtsam")
set(GTSAM_UNSTABLE_OUTPUT_NAME "gtsam_unstable")

if(MSVC)
    set(GTSAM_OUTPUT_NAME "gtsam_py")
    set(GTSAM_UNSTABLE_OUTPUT_NAME "gtsam_unstable_py")
endif()

pybind_wrap(${GTSAM_PYTHON_TARGET} # target
            "${interface_headers}" # interface_headers
            "gtsam.cpp" # generated_cpp
            "gtsam" # module_name
            "gtsam" # top_namespace
            "${ignore}" # ignore_classes
            ${PROJECT_PYTHON_SOURCE_DIR}/gtsam/gtsam.tpl
            gtsam # libs
            "gtsam;gtsam_header" # dependencies
            ${GTSAM_ENABLE_BOOST_SERIALIZATION} # use_boost_serialization
            BOOST_EXPORTS_FROM "${PROJECT_SOURCE_DIR}/gtsam/linear/linear.i"
            BOOST_EXPORT_NAMESPACE gtsam::noiseModel
            )

SET_PYTHON_TARGET_PROPERTIES(${GTSAM_PYTHON_TARGET} ${GTSAM_OUTPUT_NAME} "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam")

if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    # Generated pybind wrappers can trigger GCC's non-actionable psABI notes.
    target_compile_options(${GTSAM_PYTHON_TARGET} PRIVATE -Wno-psabi)
endif()

if(GTSAM_ENABLE_BOOST_SERIALIZATION)
    # Boost 1.87 emits deprecated-header pragma messages through serialization
    # internals; limit suppression to wrapper compilation.
    target_compile_definitions(${GTSAM_PYTHON_TARGET} PRIVATE BOOST_ALLOW_DEPRECATED_HEADERS)
endif()

if(WIN32)
    set_target_properties(${GTSAM_PYTHON_TARGET} PROPERTIES
        SUFFIX ".pyd"
    )
    ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_TARGET} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:${GTSAM_PYTHON_TARGET}>"
        "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam/gtsam.pyd"
    )
    ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_TARGET} POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "$<TARGET_FILE:gtsam>;$<TARGET_RUNTIME_DLLS:gtsam>"
        "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam/"
        COMMAND_EXPAND_LISTS
        VERBATIM
    )
    if(GTSAM_USE_EIGEN_MKL AND DEFINED VCPKG_INSTALLED_DIR)
        ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_TARGET} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${MKL_DLLS}"
            "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam/"
            COMMAND_EXPAND_LISTS
            VERBATIM
        )
    endif()
endif()

# Set the path for the GTSAM python module
set(GTSAM_MODULE_PATH ${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam)

# Copy all python files to build folder.
copy_directory("${CMAKE_CURRENT_SOURCE_DIR}/gtsam"
        "${GTSAM_MODULE_PATH}")

if(NOT GTSAM_ENABLE_CUDA)
    file(REMOVE
        "${GTSAM_MODULE_PATH}/tests/test_CudaGnc.py"
        "${GTSAM_MODULE_PATH}/tests/test_CudaSfm.py"
        "${GTSAM_MODULE_PATH}/tests/test_CudaSparseLevenbergMarquardt.py")
endif()

# Track Python source edits so the build tree copies stay up to date.
file(GLOB GTSAM_PYTHON_TEST_FILES "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/tests/*.py")
if(NOT GTSAM_ENABLE_CUDA)
    list(FILTER GTSAM_PYTHON_TEST_FILES EXCLUDE REGEX
        ".*/test_Cuda(Gnc|Sfm|SparseLevenbergMarquardt)\\.py$")
endif()
foreach(test_file ${GTSAM_PYTHON_TEST_FILES})
        get_filename_component(test_file_name ${test_file} NAME)
        configure_file(${test_file} "${GTSAM_MODULE_PATH}/tests/${test_file_name}" COPYONLY)
endforeach()
set(GTSAM_PYTHON_EXAMPLES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/examples")
file(GLOB_RECURSE GTSAM_PYTHON_EXAMPLE_FILES
     RELATIVE "${GTSAM_PYTHON_EXAMPLES_DIR}" CONFIGURE_DEPENDS
     "${GTSAM_PYTHON_EXAMPLES_DIR}/*.py")
foreach(example_file IN LISTS GTSAM_PYTHON_EXAMPLE_FILES)
    configure_file("${GTSAM_PYTHON_EXAMPLES_DIR}/${example_file}"
                   "${GTSAM_MODULE_PATH}/examples/${example_file}" COPYONLY)
endforeach()
file(GLOB GTSAM_PYTHON_UTIL_FILES "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/utils/*.py")
foreach(util_file ${GTSAM_PYTHON_UTIL_FILES})
        get_filename_component(util_file_name ${util_file} NAME)
        configure_file(${util_file}
                "${GTSAM_MODULE_PATH}/utils/${util_file_name}" COPYONLY)
endforeach()
file(GLOB GTSAM_PYTHON_PREAMBLE_FILES "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/preamble/*.h")
foreach(preamble_file ${GTSAM_PYTHON_PREAMBLE_FILES})
        get_filename_component(preamble_file_name ${preamble_file} NAME)
        configure_file(${preamble_file}
                "${GTSAM_MODULE_PATH}/preamble/${preamble_file_name}" COPYONLY)
endforeach()
file(GLOB GTSAM_PYTHON_SPECIALIZATION_FILES "${CMAKE_CURRENT_SOURCE_DIR}/gtsam/specializations/*.h")
foreach(specialization_file ${GTSAM_PYTHON_SPECIALIZATION_FILES})
        get_filename_component(specialization_file_name ${specialization_file} NAME)
        configure_file(${specialization_file}
                "${GTSAM_MODULE_PATH}/specializations/${specialization_file_name}" COPYONLY)
endforeach()

option(GTSAM_PYTHON_BUNDLE_DATA
       "Bundle examples/Data inside the Python package and wheel"
       ON)
if(GTSAM_PYTHON_BUNDLE_DATA)
    file(WRITE ${GTSAM_PYTHON_BUILD_DIRECTORY}/MANIFEST.in "recursive-include gtsam/Data *\n")
    file(COPY "${GTSAM_SOURCE_DIR}/examples/Data" DESTINATION "${GTSAM_MODULE_PATH}")
else()
    file(WRITE ${GTSAM_PYTHON_BUILD_DIRECTORY}/MANIFEST.in "include gtsam/data_manifest.json\n")
    file(REMOVE_RECURSE "${GTSAM_MODULE_PATH}/Data")
    execute_process(
        COMMAND "${PYTHON_EXECUTABLE}" "${PROJECT_PYTHON_SOURCE_DIR}/generate_data_manifest.py"
                "${GTSAM_SOURCE_DIR}/examples/Data" "${GTSAM_MODULE_PATH}/data_manifest.json" "${GTSAM_SOURCE_DIR}"
        RESULT_VARIABLE _gtsam_data_manifest_result)
    if(NOT _gtsam_data_manifest_result EQUAL 0)
        message(FATAL_ERROR "Failed to generate GTSAM Python example data manifest")
    endif()
endif()

# Add gtsam as a dependency to the install target
set(GTSAM_PYTHON_DEPENDENCIES ${GTSAM_PYTHON_TARGET})

set(GTSAM_PYTHON_INSTALL_EXTRA "")

# Separator used when prepending the build directory to an existing PYTHONPATH.
# This is a path-LIST separator, not a directory separator: ":" on UNIX and ";"
# elsewhere. Mirrors GTWRAP_PATH_SEPARATOR in wrap/cmake/PybindWrap.cmake.
if(UNIX)
    set(GTSAM_PATH_SEPARATOR ":")
else()
    set(GTSAM_PATH_SEPARATOR ";")
endif()

separate_arguments(PYTEST_EXTRA_ARGS_LIST UNIX_COMMAND "${PYTEST_EXTRA_ARGS}")

if(GTSAM_UNSTABLE_BUILD_PYTHON)
    set(ignore
            gtsam::Point2
            gtsam::Point3
            gtsam::ISAM2ThresholdMapValue
            gtsam::FactorIndices
            gtsam::FactorIndexSet
            gtsam::BetweenFactorPose3s
            gtsam::BetweenFactorSL4s
            gtsam::Point2Vector
            gtsam::Pose3Vector
            gtsam::KeyVector
            gtsam::BinaryMeasurementsPoint3
            gtsam::BinaryMeasurementsUnit3
            gtsam::BinaryMeasurementsRot3
            gtsam::SimWall2DVector
            gtsam::SimPolygon2DVector
            gtsam::CameraSetCal3_S2
            gtsam::CameraSetCal3Bundler
            gtsam::CameraSetCal3Unified
            gtsam::CameraSetCal3Fisheye
            gtsam::KeyPairDoubleMap
            gtsam::gtsfm::MatchIndicesMap
            gtsam::gtsfm::KeypointsVector
            gtsam::gtsfm::SfmTrack2dVector)

    pybind_wrap(${GTSAM_PYTHON_UNSTABLE_TARGET} # target
            ${PROJECT_SOURCE_DIR}/gtsam_unstable/gtsam_unstable.i # interface_header
            "gtsam_unstable.cpp" # generated_cpp
            "gtsam_unstable" # module_name
            "gtsam" # top_namespace
            "${ignore}" # ignore_classes
            ${PROJECT_PYTHON_SOURCE_DIR}/gtsam_unstable/gtsam_unstable.tpl
            gtsam_unstable # libs
            "gtsam_unstable;gtsam_unstable_header" # dependencies
            ${GTSAM_ENABLE_BOOST_SERIALIZATION} # use_boost_serialization
            )

    SET_PYTHON_TARGET_PROPERTIES(${GTSAM_PYTHON_UNSTABLE_TARGET} ${GTSAM_UNSTABLE_OUTPUT_NAME} "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable")

    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        # Generated pybind wrappers can trigger GCC's non-actionable psABI notes.
        target_compile_options(${GTSAM_PYTHON_UNSTABLE_TARGET} PRIVATE -Wno-psabi)
    endif()

    if(GTSAM_ENABLE_BOOST_SERIALIZATION)
        # linear.i supplies the noise-model headers used by both extensions.
        add_dependencies(${GTSAM_PYTHON_UNSTABLE_TARGET} pybind_wrap_gtsam)
        # Boost 1.87 emits deprecated-header pragma messages through serialization
        # internals; limit suppression to wrapper compilation.
        target_compile_definitions(${GTSAM_PYTHON_UNSTABLE_TARGET} PRIVATE BOOST_ALLOW_DEPRECATED_HEADERS)
    endif()

    set(GTSAM_UNSTABLE_MODULE_PATH ${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable)

    # Copy all python files to build folder.
    copy_directory("${CMAKE_CURRENT_SOURCE_DIR}/gtsam_unstable"
                   "${GTSAM_UNSTABLE_MODULE_PATH}")

    # Hack to get python test files copied every time they are modified
    file(GLOB GTSAM_UNSTABLE_PYTHON_TEST_FILES RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}/gtsam_unstable/" "${CMAKE_CURRENT_SOURCE_DIR}/gtsam_unstable/tests/*.py")
    foreach(test_file ${GTSAM_UNSTABLE_PYTHON_TEST_FILES})
        configure_file("${CMAKE_CURRENT_SOURCE_DIR}/gtsam_unstable/${test_file}" "${GTSAM_UNSTABLE_MODULE_PATH}/${test_file}" COPYONLY)
    endforeach()

    # Add gtsam_unstable to the install target
    list(APPEND GTSAM_PYTHON_DEPENDENCIES ${GTSAM_PYTHON_UNSTABLE_TARGET})
    if(WIN32)
        set_target_properties(${GTSAM_PYTHON_UNSTABLE_TARGET} PROPERTIES
            SUFFIX ".pyd"
        )
        ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_UNSTABLE_TARGET} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable/${GTSAM_UNSTABLE_OUTPUT_NAME}.pyd"
            "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable/gtsam_unstable.pyd"
        )
        ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_UNSTABLE_TARGET} POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_FILE:gtsam_unstable>;$<TARGET_RUNTIME_DLLS:gtsam_unstable>"
            "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable/"
            COMMAND_EXPAND_LISTS
            VERBATIM
        )
        if(GTSAM_USE_EIGEN_MKL AND DEFINED VCPKG_INSTALLED_DIR)
            ADD_CUSTOM_COMMAND(TARGET ${GTSAM_PYTHON_UNSTABLE_TARGET} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${MKL_DLLS}"
                "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable/"
                COMMAND_EXPAND_LISTS
                VERBATIM
            )
        endif()
    endif()

    add_custom_target(
        python-unstable-stubs
        COMMAND
        ${CMAKE_COMMAND} -E env
        "PYTHONPATH=${GTSAM_PYTHON_BUILD_DIRECTORY}${GTSAM_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        ${PYTHON_EXECUTABLE} -m pybind11_stubgen -o . --enum-class-locations \"KernelFunctionType|NoiseFormat:gtsam.gtsam\" --enum-class-locations \"OrderingType:gtsam.gtsam.Ordering\" --ignore-all-errors gtsam_unstable
        DEPENDS ${GTSAM_PYTHON_DEPENDENCIES} ${GTSAM_PYTHON_TEST_FILES} ${GTSAM_PYTHON_UNSTABLE_TARGET}
        WORKING_DIRECTORY "${GTSAM_PYTHON_BUILD_DIRECTORY}/"
    )

    # Add the stubgen target as a dependency to the install target
    list(APPEND GTSAM_PYTHON_INSTALL_EXTRA python-unstable-stubs)

    # Custom make command to run all GTSAM_UNSTABLE Python tests
    add_custom_target(
        python-test-unstable
        COMMAND
          ${CMAKE_COMMAND} -E env # add package to python path so no need to install
          "PYTHONPATH=${GTSAM_PYTHON_BUILD_DIRECTORY}${GTSAM_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        ${PYTHON_EXECUTABLE} -m pytest -v . ${PYTEST_EXTRA_ARGS_LIST}
        DEPENDS ${GTSAM_PYTHON_DEPENDENCIES} ${GTSAM_PYTHON_TEST_FILES}
        WORKING_DIRECTORY "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam_unstable/tests"
    )
endif()

add_custom_target(
        python-stubs
        COMMAND
          ${CMAKE_COMMAND} -E env
          "PYTHONPATH=${GTSAM_PYTHON_BUILD_DIRECTORY}${GTSAM_PATH_SEPARATOR}$ENV{PYTHONPATH}"
        ${PYTHON_EXECUTABLE} -m pybind11_stubgen -o . --enum-class-locations \"KernelFunctionType|NoiseFormat:gtsam.gtsam\" --enum-class-locations \"OrderingType:gtsam.gtsam.Ordering\" --ignore-all-errors gtsam
        DEPENDS ${GTSAM_PYTHON_DEPENDENCIES} ${GTSAM_PYTHON_TEST_FILES} ${GTSAM_PYTHON_TARGET}
        WORKING_DIRECTORY "${GTSAM_PYTHON_BUILD_DIRECTORY}/"
)

# Add the stubgen target as a dependency to the install target
list(APPEND GTSAM_PYTHON_INSTALL_EXTRA python-stubs)

# Add custom target so we can install with `make python-install`
# Note below we make sure to install with --user iff not in a virtualenv
set(GTSAM_PYTHON_INSTALL_TARGET python-install)

add_custom_target(${GTSAM_PYTHON_INSTALL_TARGET}
        COMMAND ${PYTHON_EXECUTABLE} -c "import sys, subprocess; cmd = [sys.executable, '-m', 'pip', 'install']; has_venv = hasattr(sys, 'real_prefix') or (hasattr(sys, 'base_prefix') and sys.base_prefix != sys.prefix); cmd.append('--user' if not has_venv else ''); cmd.append('.'); subprocess.check_call([c for c in cmd if c])"
        DEPENDS ${GTSAM_PYTHON_DEPENDENCIES} ${GTSAM_PYTHON_INSTALL_EXTRA}
        WORKING_DIRECTORY ${GTSAM_PYTHON_BUILD_DIRECTORY}
        VERBATIM)

# Package managers (conda-forge, pixi, spack) install into a prefix they own
# and cannot use the `python-install` target above: outside a virtualenv it
# passes --user, which installs to the user site instead of the prefix. Opt in
# to installing the Python package into CMAKE_INSTALL_PREFIX as part of the
# regular `install` target instead.
option(GTSAM_PYTHON_INSTALL_INTO_PREFIX
       "Install the Python package into CMAKE_INSTALL_PREFIX as part of `install`"
       OFF)
set(GTSAM_PYTHON_INSTALL_PREFIX "" CACHE PATH
    "Override the Python installation prefix; empty follows CMAKE_INSTALL_PREFIX")

if(GTSAM_PYTHON_INSTALL_INTO_PREFIX)
  install(CODE "
    set(_gtsam_python_prefix \"${GTSAM_PYTHON_INSTALL_PREFIX}\")
    if(_gtsam_python_prefix STREQUAL \"\")
      set(_gtsam_python_prefix \"\${CMAKE_INSTALL_PREFIX}\")
    endif()
    message(STATUS \"Installing the GTSAM Python package into \${_gtsam_python_prefix}\")
    execute_process(
      COMMAND \"${PYTHON_EXECUTABLE}\" -m pip install .
              --no-deps --no-build-isolation --no-compile
              --prefix \"\${_gtsam_python_prefix}\"
      WORKING_DIRECTORY \"${GTSAM_PYTHON_BUILD_DIRECTORY}\"
      RESULT_VARIABLE _gtsam_pip_result)
    if(NOT _gtsam_pip_result EQUAL 0)
      message(FATAL_ERROR \"Installing the GTSAM Python package failed\")
    endif()
  ")
endif()

# Custom make command to run all GTSAM Python tests
add_custom_target(
        python-test
        COMMAND
          ${CMAKE_COMMAND} -E env # add package to python path so no need to install
          "PYTHONPATH=${GTSAM_PYTHON_BUILD_DIRECTORY}${GTSAM_PATH_SEPARATOR}$ENV{PYTHONPATH}"
          ${PYTHON_EXECUTABLE} -m pytest -v . ${PYTEST_EXTRA_ARGS_LIST}
          DEPENDS ${GTSAM_PYTHON_DEPENDENCIES} ${GTSAM_PYTHON_TEST_FILES}
          WORKING_DIRECTORY "${GTSAM_PYTHON_BUILD_DIRECTORY}/gtsam/tests")

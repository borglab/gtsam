set(excluded_timings "")

gtsamAddTimingGlob("*.cpp" "${excluded_timings}" "gtsam_unstable" ${GTSAM_BUILD_TIMING_ALWAYS})

target_link_libraries(timeHybridAllDiff gtsam_timing_utils)

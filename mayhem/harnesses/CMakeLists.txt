# Builds the ceres fuzz harnesses (MODE=fuzz) or the functional self-test
# (MODE=test) against an installed ceres (CMAKE_PREFIX_PATH). Driven by
# mayhem/build.sh; compile/link flags come from CMAKE_*_FLAGS.
cmake_minimum_required(VERSION 3.28)
project(ceres_mayhem C CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(Ceres REQUIRED)
find_package(absl REQUIRED)
set(ABSL_LIBS absl::check absl::log absl::log_globals absl::log_severity)
set(MODE "fuzz" CACHE STRING "fuzz or test")
set(EXAMPLES_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../examples")

if (MODE STREQUAL "test")
  add_executable(ceres_selftest selftest.cc)
  target_include_directories(ceres_selftest PRIVATE ${EXAMPLES_DIR}/slam)
  target_link_libraries(ceres_selftest PRIVATE Ceres::ceres ${ABSL_LIBS})
  return()
endif()

set(LIB_FUZZING_ENGINE "-fsanitize=fuzzer" CACHE STRING "")
set(STANDALONE_FUZZ_MAIN "" CACHE FILEPATH "")
add_library(standalone_main OBJECT ${STANDALONE_FUZZ_MAIN})
set(LSAN_OFF_OBJ "" CACHE FILEPATH "mayhem/lsan_off.cc, compiled by build.sh")
foreach(h fuzz_solve fuzz_covariance fuzz_gradient fuzz_g2o fuzz_g2o_2d fuzz_problem_mutation)
  add_executable(${h} ${h}.cc ${LSAN_OFF_OBJ})
  target_include_directories(${h} PRIVATE ${EXAMPLES_DIR}/slam)
  target_link_libraries(${h} PRIVATE Ceres::ceres ${ABSL_LIBS})
  # SanCov on the harness TUs themselves: they compile header-only code under
  # test (examples/slam read_g2o.h, types.h operator>>, error terms, manifolds,
  # autodiff instantiations), which the instrumented libceres doesn't contain.
  target_compile_options(${h} PRIVATE -fsanitize=fuzzer-no-link)
  target_link_options(${h} PRIVATE ${LIB_FUZZING_ENGINE})
  add_executable(${h}-standalone ${h}.cc ${LSAN_OFF_OBJ} $<TARGET_OBJECTS:standalone_main>)
  target_include_directories(${h}-standalone PRIVATE ${EXAMPLES_DIR}/slam)
  target_link_libraries(${h}-standalone PRIVATE Ceres::ceres ${ABSL_LIBS})
endforeach()

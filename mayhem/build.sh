#!/usr/bin/env bash
# mayhem/build.sh — builds ceres twice and the harnesses / self-test against it:
#   1. ceres with $SANITIZER_FLAGS + SanCov + DWARF 3 -> 6 libFuzzer harnesses
#      (/mayhem/fuzz_*) and their -standalone reproducers.
#   2. ceres with normal flags and BUILD_TESTING=ON -> upstream's ceres_test()
#      gtest binaries (run by ctest in mayhem/test.sh), and
#      mayhem/build/selftest/ceres_selftest, an extra known-answer suite.
# Dependencies come from the image only (air-gapped re-run): Eigen from apt,
# abseil prebuilt under /opt/toolchains/deps/abseil-cpp-20260817 (the git
# submodule third_party/abseil-cpp is not checked out in the fork).
set -euo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${SANITIZER_FLAGS=-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer}"
: "${DEBUG_FLAGS:=-g -gdwarf-3}"
: "${CC:=clang}" ; : "${CXX:=clang++}" ; : "${LIB_FUZZING_ENGINE:=-fsanitize=fuzzer}"
: "${STANDALONE_FUZZ_MAIN:=/opt/mayhem/StandaloneFuzzTargetMain.c}"
: "${MAYHEM_JOBS:=$(nproc)}"
: "${COVERAGE_FLAGS=}"
: "${ABSL_PREFIX:=/opt/toolchains/deps/abseil-cpp-20260817}"
: "${GTEST_PREFIX:=/opt/toolchains/deps/googletest-1.16.x}"
export CC CXX

cd "$SRC"
B="$SRC/mayhem/build"   # gitignored by upstream's `build/` pattern
CERES_OPTS=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF
  -DBUILD_BENCHMARKS=OFF -DBUILD_SHARED_LIBS=OFF -DWITH_SUITESPARSE=OFF -DWITH_LAPACK=OFF
  -DWITH_EIGENSPARSE=ON -DWITH_SCHUR_SPECIALIZATIONS=OFF -DWITH_CUDA=OFF
  -DCMAKE_DISABLE_FIND_PACKAGE_benchmark=ON -DCMAKE_PREFIX_PATH="$ABSL_PREFIX")

# 1) Sanitized + coverage-instrumented ceres, then the harnesses (the fuzz
#    executables get SanCov via mayhem/harnesses/CMakeLists.txt, so the header-only
#    example code they compile in -- g2o reader, error terms -- is instrumented too).
# NDEBUG_SANITIZER: abseil turns on swisstable "generations" in sanitizer builds,
# which changes the hash-table layout; the prebuilt (uninstrumented) abseil has
# them off, so the instrumented code must too or every abseil table access is a
# false UBSan null load. ASan/UBSan stay fully on.
ABSL_ABI="-DNDEBUG_SANITIZER"
FUZZ_FLAGS="$SANITIZER_FLAGS -fsanitize=fuzzer-no-link $ABSL_ABI $DEBUG_FLAGS"
cmake -S "$SRC" -B "$B/ceres-fuzz" "${CERES_OPTS[@]}" -DBUILD_TESTING=OFF \
  -DCMAKE_INSTALL_PREFIX="$B/ceres-fuzz-install" \
  -DCMAKE_C_FLAGS="$FUZZ_FLAGS" -DCMAKE_CXX_FLAGS="$FUZZ_FLAGS" \
  -DCMAKE_C_FLAGS_RELEASE="-O1" -DCMAKE_CXX_FLAGS_RELEASE="-O1"
cmake --build "$B/ceres-fuzz" -j"$MAYHEM_JOBS"
cmake --install "$B/ceres-fuzz" >/dev/null

# LeakSanitizer off for every fuzz + standalone binary (mayhem/lsan_off.cc).
mkdir -p "$B/harness-fuzz"
$CXX $SANITIZER_FLAGS $DEBUG_FLAGS -c "$SRC/mayhem/lsan_off.cc" -o "$B/lsan_off.o"
cmake -S "$SRC/mayhem/harnesses" -B "$B/harness-fuzz" -G Ninja -DMODE=fuzz \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$B/ceres-fuzz-install;$ABSL_PREFIX" \
  -DCMAKE_C_FLAGS="$SANITIZER_FLAGS $ABSL_ABI $DEBUG_FLAGS" -DCMAKE_CXX_FLAGS="$SANITIZER_FLAGS $ABSL_ABI $DEBUG_FLAGS" \
  -DCMAKE_C_FLAGS_RELEASE="-O1" -DCMAKE_CXX_FLAGS_RELEASE="-O1" \
  -DLIB_FUZZING_ENGINE="$LIB_FUZZING_ENGINE" -DSTANDALONE_FUZZ_MAIN="$STANDALONE_FUZZ_MAIN" \
  -DLSAN_OFF_OBJ="$B/lsan_off.o"
cmake --build "$B/harness-fuzz" -j"$MAYHEM_JOBS"
for h in fuzz_solve fuzz_covariance fuzz_gradient fuzz_g2o fuzz_g2o_2d fuzz_problem_mutation; do
  cp -f "$B/harness-fuzz/$h" "$B/harness-fuzz/$h-standalone" "$SRC/"
done

# 2) Normal-flag ceres with upstream's own gtest suite (the ceres_test() binaries
#    ctest runs in mayhem/test.sh), plus the known-answer self-test. GoogleTest is
#    prebuilt in the image at the commit upstream pins as third_party/googletest
#    (the submodule is not checked out), found via find_package(GTest).
# BUILD_EXAMPLES=ON here (only) so the examples' own gtests (bal_problem,
# sqrt_information, the pose_graph_2d ones) are registered with ctest too.
cmake -S "$SRC" -B "$B/ceres-test" "${CERES_OPTS[@]}" -DBUILD_TESTING=ON -DBUILD_EXAMPLES=ON \
  -DCMAKE_PREFIX_PATH="$ABSL_PREFIX;$GTEST_PREFIX" \
  -DCMAKE_INSTALL_PREFIX="$B/ceres-test-install" \
  -DCMAKE_C_FLAGS="$COVERAGE_FLAGS" -DCMAKE_CXX_FLAGS="$COVERAGE_FLAGS"
cmake --build "$B/ceres-test" -j"$MAYHEM_JOBS"
cmake --install "$B/ceres-test" >/dev/null
cmake -S "$SRC/mayhem/harnesses" -B "$B/selftest" -G Ninja -DMODE=test \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$B/ceres-test-install;$ABSL_PREFIX" \
  -DCMAKE_CXX_FLAGS="$COVERAGE_FLAGS"
cmake --build "$B/selftest" -j"$MAYHEM_JOBS"

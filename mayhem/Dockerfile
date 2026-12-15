# syntax=docker/dockerfile:1.7
# Commit image for ceres-solver: builds on the org base, adds Eigen (apt) and a
# pinned abseil (ceres needs >= 20260817, newer than Debian ships), then runs
# mayhem/build.sh and mayhem/test.sh.
FROM ghcr.io/savantenvs/base:20261023

ARG COMMIT
ARG REPO_URL
ARG SOURCE_DATE_EPOCH
ARG SANITIZER_FLAGS
ARG COVERAGE_FLAGS=
ARG MAYHEM_JOBS=

USER root
RUN [ -n "$SOURCE_DATE_EPOCH" ] && repro-sources-list.sh || true ; \
    apt-get update && apt-get install -yq --no-install-recommends libeigen3-dev \
 && rm -rf /var/lib/apt/lists/*

# Abseil at the exact commit upstream pins as its third_party/abseil-cpp submodule
# (lts_2026_08_17). Built once, static, uninstrumented, DWARF 3, into
# /opt/toolchains/deps (SPEC §6.2 item 19); build.sh finds it via CMAKE_PREFIX_PATH.
ARG ABSL_COMMIT=2065f4ded0558c6f89fee67c8e5228feb4eb960e
RUN d=/opt/toolchains/deps/abseil-cpp-20260817 && mkdir -p "$d/src" /tmp/absl-build \
 && git -C "$d/src" init -q && git -C "$d/src" fetch -q --depth 1 https://github.com/abseil/abseil-cpp "$ABSL_COMMIT" \
 && git -C "$d/src" checkout -q FETCH_HEAD && test "$(git -C "$d/src" rev-parse HEAD)" = "$ABSL_COMMIT" \
 && rm -rf "$d/src/.git" \
 && cmake -S "$d/src" -B /tmp/absl-build -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_CXX_STANDARD=17 -DABSL_PROPAGATE_CXX_STD=ON -DBUILD_TESTING=OFF \
      -DABSL_BUILD_TESTING=OFF -DBUILD_SHARED_LIBS=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
      -DCMAKE_C_FLAGS="-g -gdwarf-3" -DCMAKE_CXX_FLAGS="-g -gdwarf-3" -DCMAKE_INSTALL_PREFIX="$d" \
 && cmake --build /tmp/absl-build -j"$(nproc)" && cmake --install /tmp/absl-build >/dev/null \
 && rm -rf /tmp/absl-build && chmod -R a+rX "$d"

# GoogleTest at the exact commit upstream pins as its third_party/googletest
# submodule (v1.16.x), for upstream's own test suite (BUILD_TESTING=ON in the
# normal-flag build); found via find_package(GTest). Uninstrumented, DWARF 3.
ARG GTEST_COMMIT=6910c9d9165801d8827d628cb72eb7ea9dd538c5
RUN d=/opt/toolchains/deps/googletest-1.16.x && mkdir -p "$d/src" /tmp/gtest-build \
 && git -C "$d/src" init -q && git -C "$d/src" fetch -q --depth 1 https://github.com/google/googletest "$GTEST_COMMIT" \
 && git -C "$d/src" checkout -q FETCH_HEAD && test "$(git -C "$d/src" rev-parse HEAD)" = "$GTEST_COMMIT" \
 && rm -rf "$d/src/.git" \
 && cmake -S "$d/src" -B /tmp/gtest-build -G Ninja -DCMAKE_BUILD_TYPE=Release \
      -DBUILD_SHARED_LIBS=OFF -DBUILD_GMOCK=ON -DINSTALL_GTEST=ON \
      -DCMAKE_C_FLAGS="-g -gdwarf-3" -DCMAKE_CXX_FLAGS="-g -gdwarf-3" -DCMAKE_INSTALL_PREFIX="$d" \
 && cmake --build /tmp/gtest-build -j"$(nproc)" && cmake --install /tmp/gtest-build >/dev/null \
 && rm -rf /tmp/gtest-build && chmod -R a+rX "$d"

USER mayhem
WORKDIR /mayhem
COPY --chown=2000:2000 . /mayhem

RUN if [ -x /opt/mayhem/ccache/prefill ]; then /opt/mayhem/ccache/prefill bash mayhem/build.sh; \
    else bash mayhem/build.sh; fi

RUN if [ -f mayhem/test.sh ]; then bash mayhem/test.sh; else echo "no mayhem/test.sh"; fi

LABEL org.opencontainers.image.source="${REPO_URL}" \
      org.opencontainers.image.revision="${COMMIT}" \
      rlenv.tier="commit" \
      rlenv.source_date_epoch="${SOURCE_DATE_EPOCH}" \
      rlenv.user="mayhem"

USER mayhem
WORKDIR /mayhem

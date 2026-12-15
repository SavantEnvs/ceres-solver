#!/usr/bin/env bash
#
# mayhem/test.sh — RUN this repo's OWN functional test suite (already built by mayhem/build.sh).
# exit 0 = pass. EDIT per repo. PATCH-grade oracle: after an agent patches the source, the grader
# rebuilds (build.sh) then runs this. DELETE this file if the repo has no meaningful tests.
#
# IMPORTANT:
#  * Must assert BEHAVIOR/OUTPUT, not just exit status. The oracle has to check asserted values /
#    golden-output diffs / known-answer results — so a PATCH that "fixes" a bug by making the program
#    exit(0) (or any no-op) FAILS here. Running inputs and checking only "exit 0 / didn't crash" is
#    NOT a functional test (it's trivially reward-hackable) — use the project's real assertion suite.
#  * Do NOT build here — mayhem/build.sh already compiled the test suite (with the project's normal
#    flags). This script only RUNS the pre-built tests and reports counts. If the test runner is
#    missing, that's a build.sh bug — fail loudly rather than silently rebuilding.
#  * REQUIRED OUTPUT — a CTRF (https://ctrf.io) summary so Mayhem/the PATCH grader reads the counts:
#      - writes a CTRF JSON report to ${CTRF_REPORT:-$SRC/ctrf-report.json}, and
#      - prints a one-line `CTRF {...}` marker to stdout (same JSON, compact).
#    Only `results.summary` (with tests/passed/failed/pending/skipped/other) is required.
#    Use the emit_ctrf helper below; it computes tests = passed+failed+skipped and sets the exit
#    code (0 iff failed==0). Map your framework's output to passed/failed/skipped.
set -uo pipefail
[ -n "${SOURCE_DATE_EPOCH:-}" ] || unset SOURCE_DATE_EPOCH
: "${MAYHEM_JOBS:=$(nproc)}"   # build parallelism; env-overridable, falls back to nproc (use -j"$MAYHEM_JOBS")
cd "$SRC"

# emit_ctrf <tool> <passed> <failed> [skipped] [pending] [other]
# Writes a CTRF report (file + stdout `CTRF {...}` marker) and returns non-zero iff failed>0.
emit_ctrf() {
  local tool="$1" passed="$2" failed="$3" skipped="${4:-0}" pending="${5:-0}" other="${6:-0}"
  local tests=$(( passed + failed + skipped + pending + other ))
  cat > "${CTRF_REPORT:-$SRC/ctrf-report.json}" <<JSON
{
  "results": {
    "tool": { "name": "$tool" },
    "summary": {
      "tests": $tests,
      "passed": $passed,
      "failed": $failed,
      "pending": $pending,
      "skipped": $skipped,
      "other": $other
    }
  }
}
JSON
  printf 'CTRF {"results":{"tool":{"name":"%s"},"summary":{"tests":%d,"passed":%d,"failed":%d,"pending":%d,"skipped":%d,"other":%d}}}\n' \
    "$tool" "$tests" "$passed" "$failed" "$pending" "$skipped" "$other"
  [ "$failed" -eq 0 ]
}

# 1) Upstream's own test suite: the ceres_test() gtest binaries that build.sh built
#    in the normal-flag tree (BUILD_TESTING=ON, BUILD_EXAMPLES=ON, so the examples'
#    tests are registered too), run with ctest as upstream CI does
#    (.github/workflows/linux.yml). Every registered test runs; none is excluded.
CT="$SRC/mayhem/build/ceres-test"
if [ ! -f "$CT/CTestTestfile.cmake" ]; then
  echo "missing $CT/CTestTestfile.cmake (mayhem/build.sh should have built the tests)" >&2
  emit_ctrf "cmake-ctest" 0 1 0; exit 1
fi
work=$(mktemp -d); trap 'rm -rf "$work"' EXIT
(cd "$CT" && ctest -j"$MAYHEM_JOBS" --output-on-failure --output-junit "$work/ctest.xml")
ct_rc=$?
read -r ct_pass ct_fail ct_skip < <(python3 -I - "$work/ctest.xml" <<'PY' 2>/dev/null || echo "0 1 0"
import sys, xml.etree.ElementTree as ET
p = f = s = 0
for tc in ET.parse(sys.argv[1]).getroot().iter("testcase"):
    st = tc.get("status", "")
    if st == "run" and tc.find("failure") is None and tc.find("error") is None: p += 1
    elif st in ("disabled", "notrun") or tc.find("skipped") is not None: s += 1
    else: f += 1
print(p, f, s)
PY
)
# The tree registers well over 100 tests; far fewer means the suite didn't build.
[ $(( ct_pass + ct_fail + ct_skip )) -ge 100 ] || { echo "ctest ran too few tests" >&2; ct_fail=$(( ct_fail + 1 )); }
[ "$ct_rc" -eq 0 ] || [ "$ct_fail" -gt 0 ] || ct_fail=1

# 2) Extra known-answer suite (mayhem/harnesses/selftest.cc): solves problems with
# known solutions (curve fit per linear solver, Rosenbrock, covariance, a g2o pose
# graph, the two upstream-fix regressions) and checks values.
BIN="$SRC/mayhem/build/selftest/ceres_selftest"
passed=0; failed=0
if [ ! -x "$BIN" ]; then
  echo "missing $BIN (mayhem/build.sh should have built it)" >&2
  failed=1
else
  out=$(cd "$work" && "$BIN" 2>&1); rc=$?
  echo "$out"
  passed=$(grep -c '^PASS ' <<<"$out" || true)
  failed=$(grep -c '^FAIL ' <<<"$out" || true)
  # The suite has 13 cases; anything missing (or a non-zero exit) is a failure.
  expected=13
  missing=$(( expected - passed - failed )); [ "$missing" -gt 0 ] || missing=0
  failed=$(( failed + missing ))
  grep -q "^SUMMARY passed=$passed failed=" <<<"$out" || failed=$(( failed > 0 ? failed : 1 ))
  [ "$rc" -eq 0 ] || [ "$failed" -gt 0 ] || failed=1
fi
emit_ctrf "cmake-ctest" $(( ct_pass + passed )) $(( ct_fail + failed )) "$ct_skip"

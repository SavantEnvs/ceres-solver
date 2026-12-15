// Process-wide, input-independent setup shared by the harnesses: silence abseil
// logging below FATAL so solver progress messages don't flood the fuzzer. This
// is set once and never changed by an input.
#ifndef CERES_MAYHEM_COMMON_INIT_H_
#define CERES_MAYHEM_COMMON_INIT_H_
#include "absl/log/globals.h"
#include "absl/base/log_severity.h"

namespace ceres_fuzz {
inline void QuietLogging() {
  absl::SetMinLogLevel(absl::LogSeverityAtLeast::kFatal);
  absl::SetStderrThreshold(absl::LogSeverityAtLeast::kFatal);
}
}  // namespace ceres_fuzz
#endif

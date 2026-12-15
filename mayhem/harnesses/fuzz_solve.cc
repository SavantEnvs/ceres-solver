// ceres::Problem + ceres::Solve over a fuzz-defined problem: parameter blocks,
// residual blocks with fuzz-chosen (possibly inf/nan/huge) coefficients, loss
// functions, manifolds, bounds and the full Solver::Options space (trust region
// and line search minimizers, every linear solver / preconditioner type).
// Reaches the preprocessors, program evaluator (infinite initial cost, commit
// 310a252), block/compressed-row jacobian writers and the linear solvers.
//
// The oversized-jacobian half of ee90f6c (> INT_MAX jacobian entries) is not
// fuzzed: ceres allocates per-block scratch of rows*cols doubles before the
// overflow check, which is far past any fuzzing memory limit. mayhem/test.sh
// covers it as a regression case instead.
#include <climits>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "common_init.h"
#include "fuzz_problem.h"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  return 0;
}

static void FuzzOptions(FuzzedDataProvider* fdp, ceres::Solver::Options* o) {
  o->max_num_iterations = fdp->ConsumeIntegralInRange<int>(0, 10);
  o->num_threads = 1;
  o->logging_type = ceres::SILENT;
  o->minimizer_progress_to_stdout = false;
  o->minimizer_type = fdp->ConsumeBool() ? ceres::TRUST_REGION : ceres::LINE_SEARCH;
  o->linear_solver_type =
      static_cast<ceres::LinearSolverType>(fdp->ConsumeIntegralInRange<int>(0, 6));
  o->preconditioner_type =
      static_cast<ceres::PreconditionerType>(fdp->ConsumeIntegralInRange<int>(0, 6));
  o->trust_region_strategy_type = fdp->ConsumeBool() ? ceres::LEVENBERG_MARQUARDT : ceres::DOGLEG;
  o->dogleg_type = fdp->ConsumeBool() ? ceres::TRADITIONAL_DOGLEG : ceres::SUBSPACE_DOGLEG;
  o->use_nonmonotonic_steps = fdp->ConsumeBool();
  o->use_inner_iterations = fdp->ConsumeBool();
  o->use_explicit_schur_complement = fdp->ConsumeBool();
  o->jacobi_scaling = fdp->ConsumeBool();
  o->use_mixed_precision_solves = fdp->ConsumeBool();
  o->max_num_refinement_iterations = fdp->ConsumeIntegralInRange<int>(0, 3);
  o->line_search_direction_type =
      static_cast<ceres::LineSearchDirectionType>(fdp->ConsumeIntegralInRange<int>(0, 3));
  o->line_search_type = fdp->ConsumeBool() ? ceres::ARMIJO : ceres::WOLFE;
  o->nonlinear_conjugate_gradient_type =
      static_cast<ceres::NonlinearConjugateGradientType>(fdp->ConsumeIntegralInRange<int>(0, 2));
  o->line_search_interpolation_type =
      static_cast<ceres::LineSearchInterpolationType>(fdp->ConsumeIntegralInRange<int>(0, 2));
  o->max_lbfgs_rank = fdp->ConsumeIntegralInRange<int>(1, 10);
  o->max_linear_solver_iterations = fdp->ConsumeIntegralInRange<int>(1, 20);
  o->check_gradients = fdp->ConsumeIntegralInRange<int>(0, 15) == 0;
  o->max_solver_time_in_seconds = 5;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  if (size < 4) return -1;
  FuzzedDataProvider fdp(data, size);

  ceres_fuzz::FuzzProblem fp;
  ceres_fuzz::BuildProblem(&fdp, &fp);
  ceres::Solver::Options options;
  FuzzOptions(&fdp, &options);
  ceres::Solver::Summary summary;
  ceres::Solve(options, fp.problem.get(), &summary);
  (void)summary.FullReport();
  return 0;
}

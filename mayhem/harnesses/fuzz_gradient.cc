// ceres::GradientProblem + GradientProblemSolver (line search minimizer):
// LBFGS/BFGS/NCG/steepest descent directions, Armijo/Wolfe line searches,
// bisection/quadratic/cubic interpolation, over a fuzz-defined smooth function
// f(x) = sum_i a_i x_i^2 + b_i x_i + c_i x_i^4 + d * prod-ish coupling terms.
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "ceres/ceres.h"
#include "common_init.h"
#include "fuzz_problem.h"

namespace {
class FuzzFunction final : public ceres::FirstOrderFunction {
 public:
  FuzzFunction(int n, FuzzedDataProvider* fdp) : n_(n), a_(n), b_(n), c_(n) {
    for (int i = 0; i < n; ++i) {
      a_[i] = ceres_fuzz::FuzzCost::Value(fdp);
      b_[i] = ceres_fuzz::FuzzCost::Value(fdp);
      c_[i] = ceres_fuzz::FuzzCost::Value(fdp);
    }
    d_ = ceres_fuzz::FuzzCost::Value(fdp);
  }
  bool Evaluate(const double* x, double* cost, double* g) const override {
    double f = 0;
    for (int i = 0; i < n_; ++i) {
      const double xn = x[(i + 1) % n_];
      f += a_[i] * x[i] * x[i] + b_[i] * x[i] + c_[i] * x[i] * x[i] * x[i] * x[i] +
           d_ * x[i] * xn;
    }
    *cost = f;
    if (g) {
      for (int i = 0; i < n_; ++i) g[i] = 0;
      for (int i = 0; i < n_; ++i) {
        const int j = (i + 1) % n_;
        g[i] += 2 * a_[i] * x[i] + b_[i] + 4 * c_[i] * x[i] * x[i] * x[i] + d_ * x[j];
        g[j] += d_ * x[i];
      }
    }
    return true;
  }
  int NumParameters() const override { return n_; }

 private:
  int n_;
  std::vector<double> a_, b_, c_;
  double d_;
};
}  // namespace

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  if (size < 4) return -1;
  FuzzedDataProvider fdp(data, size);
  const int n = fdp.ConsumeIntegralInRange<int>(1, 8);
  std::vector<double> x(n);
  for (int i = 0; i < n; ++i) x[i] = ceres_fuzz::FuzzCost::Value(&fdp);
  auto fn = std::make_unique<FuzzFunction>(n, &fdp);
  std::unique_ptr<ceres::GradientProblem> problem;
  // QuaternionManifold models unit quaternions (include/ceres/manifold.h), so it
  // is only attached at a finite x with a nonzero norm, normalised onto the
  // manifold first -- the same rule fuzz_problem.h uses for SetManifold.
  bool use_quaternion = n == 4 && fdp.ConsumeBool();
  if (use_quaternion) {
    double n2 = 0;
    for (double v : x) n2 += v * v;
    use_quaternion = n2 > 1e-200 && std::isfinite(n2);
    if (use_quaternion) {
      const double norm = std::sqrt(n2);
      for (double& v : x) v /= norm;
    }
  }
  if (use_quaternion) {
    problem = std::make_unique<ceres::GradientProblem>(
        std::move(fn), std::make_unique<ceres::QuaternionManifold>());
  } else {
    problem = std::make_unique<ceres::GradientProblem>(std::move(fn));
  }

  ceres::GradientProblemSolver::Options o;
  o.max_num_iterations = fdp.ConsumeIntegralInRange<int>(0, 20);
  o.logging_type = ceres::SILENT;
  o.minimizer_progress_to_stdout = false;
  o.max_solver_time_in_seconds = 5;
  o.line_search_direction_type =
      static_cast<ceres::LineSearchDirectionType>(fdp.ConsumeIntegralInRange<int>(0, 3));
  o.line_search_type = fdp.ConsumeBool() ? ceres::ARMIJO : ceres::WOLFE;
  o.nonlinear_conjugate_gradient_type =
      static_cast<ceres::NonlinearConjugateGradientType>(fdp.ConsumeIntegralInRange<int>(0, 2));
  o.line_search_interpolation_type =
      static_cast<ceres::LineSearchInterpolationType>(fdp.ConsumeIntegralInRange<int>(0, 2));
  o.max_lbfgs_rank = fdp.ConsumeIntegralInRange<int>(1, 10);
  o.use_approximate_eigenvalue_bfgs_scaling = fdp.ConsumeBool();
  o.min_line_search_step_size = fdp.ConsumeProbability<double>() * 1e-6;
  o.line_search_sufficient_function_decrease = fdp.ConsumeFloatingPointInRange<double>(-0.5, 1.5);
  o.max_line_search_step_contraction = fdp.ConsumeFloatingPointInRange<double>(-0.5, 1.5);
  o.min_line_search_step_contraction = fdp.ConsumeFloatingPointInRange<double>(-0.5, 1.5);
  o.line_search_sufficient_curvature_decrease = fdp.ConsumeFloatingPointInRange<double>(-0.5, 1.5);
  o.max_line_search_step_expansion = fdp.ConsumeFloatingPointInRange<double>(0.5, 20);
  o.max_num_line_search_step_size_iterations = fdp.ConsumeIntegralInRange<int>(0, 30);
  ceres::GradientProblemSolver::Summary summary;
  ceres::Solve(o, *problem, x.data(), &summary);
  (void)summary.FullReport();
  return 0;
}

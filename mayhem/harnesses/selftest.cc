// Known-answer functional suite for ceres (built with normal flags by
// mayhem/build.sh, run by mayhem/test.sh). Each case solves a problem with a
// known solution and checks the numbers, so a neutered library/binary fails.
// Output: one "PASS <name>" / "FAIL <name>: ..." line per case, then
// "SUMMARY passed=<p> failed=<f>".
#include <climits>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "ceres/ceres.h"
#include "common/read_g2o.h"
#include "common/sqrt_information.h"
#include "pose_graph_3d/pose_graph_3d_error_term.h"
#include "pose_graph_3d/types.h"

static int g_pass = 0, g_fail = 0;
static void Check(const char* name, bool ok, const std::string& why = "") {
  if (ok) { ++g_pass; std::printf("PASS %s\n", name); }
  else { ++g_fail; std::printf("FAIL %s: %s\n", name, why.c_str()); }
}
static bool Near(double a, double b, double tol) { return std::fabs(a - b) <= tol; }

struct HelloResidual {
  template <typename T> bool operator()(const T* x, T* r) const { r[0] = 10.0 - x[0]; return true; }
};

struct ExpResidual {
  ExpResidual(double x, double y) : x_(x), y_(y) {}
  template <typename T> bool operator()(const T* m, const T* c, T* r) const {
    r[0] = y_ - exp(m[0] * x_ + c[0]);
    return true;
  }
  double x_, y_;
};

struct Lin {
  template <typename T> bool operator()(const T* x, T* r) const { r[0] = 2.0 * (x[0] - 3.0); return true; }
};

class Rosenbrock final : public ceres::FirstOrderFunction {
 public:
  bool Evaluate(const double* p, double* cost, double* g) const override {
    const double x = p[0], y = p[1];
    cost[0] = (1 - x) * (1 - x) + 100 * (y - x * x) * (y - x * x);
    if (g) { g[0] = -2 * (1 - x) - 400 * x * (y - x * x); g[1] = 200 * (y - x * x); }
    return true;
  }
  int NumParameters() const override { return 2; }
};

class ZeroCost final : public ceres::CostFunction {
 public:
  ZeroCost(int r, int c) { set_num_residuals(r); mutable_parameter_block_sizes()->push_back(c); }
  bool Evaluate(double const* const*, double* res, double**) const override {
    for (int i = 0; i < num_residuals(); ++i) res[i] = 0; return true;
  }
};

class InfCost final : public ceres::SizedCostFunction<1, 1> {
 public:
  bool Evaluate(double const* const* p, double* r, double** j) const override {
    r[0] = 1e300 * (p[0][0] + 1.0);
    if (j && j[0]) j[0][0] = 1e300;
    return true;
  }
};

static ceres::Solver::Options Quiet() {
  ceres::Solver::Options o;
  o.logging_type = ceres::SILENT;
  o.num_threads = 1;
  return o;
}

int main() {
  {  // 1. hello world: min 0.5 (10 - x)^2 from x = 0.5
    double x = 0.5;
    ceres::Problem p;
    p.AddResidualBlock(new ceres::AutoDiffCostFunction<HelloResidual, 1, 1>(), nullptr, &x);
    ceres::Solver::Summary s;
    ceres::Solve(Quiet(), &p, &s);
    Check("helloworld", s.IsSolutionUsable() && Near(x, 10.0, 1e-6) && Near(s.initial_cost, 45.125, 1e-9),
          "x=" + std::to_string(x));
  }
  {  // 2. exponential curve fit, data y = exp(0.3 x + 0.1), each solver type
    const ceres::LinearSolverType types[] = {ceres::DENSE_QR, ceres::DENSE_NORMAL_CHOLESKY,
                                             ceres::SPARSE_NORMAL_CHOLESKY, ceres::DENSE_SCHUR,
                                             ceres::SPARSE_SCHUR, ceres::CGNR};
    for (auto t : types) {
      double m = 0, c = 0;
      ceres::Problem p;
      for (int i = 0; i < 40; ++i) {
        const double xi = i * 0.125;
        p.AddResidualBlock(new ceres::AutoDiffCostFunction<ExpResidual, 1, 1, 1>(xi, std::exp(0.3 * xi + 0.1)),
                           nullptr, &m, &c);
      }
      ceres::Solver::Options o = Quiet();
      o.linear_solver_type = t;
      o.max_num_iterations = 100;
      o.function_tolerance = 1e-14; o.gradient_tolerance = 1e-14; o.parameter_tolerance = 1e-14;
      ceres::Solver::Summary s;
      ceres::Solve(o, &p, &s);
      std::string name = std::string("curvefit_") + ceres::LinearSolverTypeToString(t);
      Check(name.c_str(), s.IsSolutionUsable() && Near(m, 0.3, 1e-4) && Near(c, 0.1, 1e-4),
            "m=" + std::to_string(m) + " c=" + std::to_string(c) + " " + s.message);
    }
  }
  {  // 3. Rosenbrock with the line-search gradient solver -> (1, 1)
    const ceres::LineSearchDirectionType dirs[] = {ceres::LBFGS, ceres::BFGS};
    for (auto d : dirs) {
      double x[2] = {-1.2, 1.0};
      ceres::GradientProblem problem(std::make_unique<Rosenbrock>());
      ceres::GradientProblemSolver::Options o;
      o.logging_type = ceres::SILENT;
      o.line_search_direction_type = d;
      o.max_num_iterations = 1000;
      ceres::GradientProblemSolver::Summary s;
      ceres::Solve(o, problem, x, &s);
      std::string name = std::string("rosenbrock_") + ceres::LineSearchDirectionTypeToString(d);
      Check(name.c_str(), Near(x[0], 1.0, 1e-4) && Near(x[1], 1.0, 1e-4),
            std::to_string(x[0]) + "," + std::to_string(x[1]));
    }
  }
  {  // 4. covariance of r = 2 (x - 3): J = 2 -> cov = 1/4
    double x = 0.0;
    ceres::Problem p;
    p.AddResidualBlock(new ceres::AutoDiffCostFunction<Lin, 1, 1>(), nullptr, &x);
    ceres::Solver::Summary s;
    ceres::Solve(Quiet(), &p, &s);
    ceres::Covariance::Options co;
    ceres::Covariance cov(co);
    std::vector<std::pair<const double*, const double*>> b = {{&x, &x}};
    double v = -1;
    bool ok = cov.Compute(b, &p) && cov.GetCovarianceBlock(&x, &x, &v);
    Check("covariance", ok && Near(x, 3.0, 1e-8) && Near(v, 0.25, 1e-10), std::to_string(v));
  }
  {  // 5. 3D pose graph from a g2o file: odometry edges with an offset start
    const char* path = "selftest_pose_graph.g2o";
    std::ofstream f(path);
    const std::string info = " 1 0 0 0 0 0 1 0 0 0 0 1 0 0 0 1 0 0 1 0 1\n";
    f << "VERTEX_SE3:QUAT 0 0 0 0 0 0 0 1\n"
      << "VERTEX_SE3:QUAT 1 0.5 0.2 0 0 0 0 1\n"
      << "VERTEX_SE3:QUAT 2 2.5 -0.3 0.1 0 0 0 1\n"
      << "EDGE_SE3:QUAT 0 1 1 0 0 0 0 0 1" << info
      << "EDGE_SE3:QUAT 1 2 1 0 0 0 0 0 1" << info;
    f.close();
    ceres::examples::MapOfPoses poses;
    ceres::examples::VectorOfConstraints cons;
    bool read = ceres::examples::ReadG2oFile(path, &poses, &cons);
    std::remove(path);
    bool ok = read && poses.size() == 3 && cons.size() == 2;
    if (ok) {
      ceres::Problem p;
      ceres::Manifold* qm = new ceres::EigenQuaternionManifold;
      for (auto& c : cons) {
        auto& b = poses[c.id_begin];
        auto& e = poses[c.id_end];
        p.AddResidualBlock(ceres::examples::PoseGraph3dErrorTerm::Create(
                               c.t_be, ceres::examples::SqrtInformation(c.information)),
                           nullptr, b.p.data(), b.q.coeffs().data(), e.p.data(), e.q.coeffs().data());
        p.SetManifold(b.q.coeffs().data(), qm);
        p.SetManifold(e.q.coeffs().data(), qm);
      }
      p.SetParameterBlockConstant(poses[0].p.data());
      p.SetParameterBlockConstant(poses[0].q.coeffs().data());
      ceres::Solver::Options o = Quiet();
      o.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
      o.max_num_iterations = 100;
      ceres::Solver::Summary s;
      ceres::Solve(o, &p, &s);
      ok = s.IsSolutionUsable() && Near(poses[2].p.x(), 2.0, 1e-6) && Near(poses[2].p.y(), 0.0, 1e-6) &&
           Near(poses[1].p.x(), 1.0, 1e-6) && s.final_cost < 1e-12;
    }
    Check("pose_graph_3d_g2o", ok, read ? "solve mismatch" : "read failed");
  }
  {  // 6. jacobian with > INT_MAX entries is rejected (upstream ee90f6c)
    std::vector<double> x(46345, 0.0);
    ceres::Problem p;
    p.AddResidualBlock(new ZeroCost(46341, 46345), nullptr, x.data());
    ceres::Solver::Options o = Quiet();
    o.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
    o.max_num_iterations = 1;
    ceres::Solver::Summary s;
    ceres::Solve(o, &p, &s);
    Check("large_jacobian_rejected", s.termination_type == ceres::FAILURE && !s.IsSolutionUsable(), s.message);
  }
  {  // 7. infinite initial cost fails cleanly (upstream 310a252)
    double x = 1.0;
    ceres::Problem p;
    p.AddResidualBlock(new InfCost, nullptr, &x);
    ceres::Solver::Summary s;
    ceres::Solve(Quiet(), &p, &s);
    Check("infinite_initial_cost", s.termination_type == ceres::FAILURE && x == 1.0, s.message);
  }
  std::printf("SUMMARY passed=%d failed=%d\n", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}

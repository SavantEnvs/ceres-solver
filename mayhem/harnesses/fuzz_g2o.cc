// g2o pose-graph file -> ceres pose graph problem -> Solve, as in
// examples/slam/pose_graph_3d: ReadG2oFile parses VERTEX_SE3:QUAT /
// EDGE_SE3:QUAT records, then the problem is built the way pose_graph_3d.cc's
// BuildOptimizationProblem does (autodiff PoseGraph3dErrorTerm, quaternion
// manifold, block sparse jacobian) and solved with SPARSE_NORMAL_CHOLESKY.
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "ceres/ceres.h"
#include "common/read_g2o.h"
#include "common/sqrt_information.h"
#include "common_init.h"
#include "pose_graph_3d/pose_graph_3d_error_term.h"
#include "pose_graph_3d/types.h"

using ceres::examples::Constraint3d;
using ceres::examples::MapOfPoses;
using ceres::examples::VectorOfConstraints;

static std::string g_path;

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  const char* tmp = getenv("TMPDIR");
  std::string tmpl = std::string(tmp && *tmp ? tmp : "/tmp") + "/fuzz_g2o_XXXXXX";
  int fd = mkstemp(&tmpl[0]);
  if (fd < 0) abort();
  close(fd);
  g_path = tmpl;
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  FILE* f = fopen(g_path.c_str(), "wb");
  if (!f) abort();
  fwrite(data, 1, size, f);
  fclose(f);

  MapOfPoses poses;
  VectorOfConstraints constraints;
  if (!ceres::examples::ReadG2oFile(g_path, &poses, &constraints)) return 0;
  if (constraints.empty() || poses.empty()) return 0;

  ceres::Problem problem;
  ceres::Manifold* quaternion_manifold = new ceres::EigenQuaternionManifold;
  bool used_manifold = false;
  for (const Constraint3d& c : constraints) {
    auto b = poses.find(c.id_begin);
    auto e = poses.find(c.id_end);
    // BuildOptimizationProblem CHECKs both poses exist; AddResidualBlock
    // requires distinct parameter blocks. Edges violating that are skipped.
    if (b == poses.end() || e == poses.end() || b == e) continue;
    const Eigen::Matrix<double, 6, 6> sqrt_information =
        ceres::examples::SqrtInformation(c.information);
    problem.AddResidualBlock(
        ceres::examples::PoseGraph3dErrorTerm::Create(c.t_be, sqrt_information), nullptr,
        b->second.p.data(), b->second.q.coeffs().data(), e->second.p.data(),
        e->second.q.coeffs().data());
    problem.SetManifold(b->second.q.coeffs().data(), quaternion_manifold);
    problem.SetManifold(e->second.q.coeffs().data(), quaternion_manifold);
    used_manifold = true;
  }
  if (!used_manifold) {
    delete quaternion_manifold;
    return 0;
  }
  auto start = poses.begin();
  if (problem.HasParameterBlock(start->second.p.data())) {
    problem.SetParameterBlockConstant(start->second.p.data());
    problem.SetParameterBlockConstant(start->second.q.coeffs().data());
  }

  ceres::Solver::Options options;
  options.max_num_iterations = 5;
  options.num_threads = 1;
  options.logging_type = ceres::SILENT;
  options.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;
  ceres::Solver::Summary summary;
  ceres::Solve(options, &problem, &summary);
  return 0;
}

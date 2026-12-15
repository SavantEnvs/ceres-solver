// 2D g2o pose-graph file -> examples/slam/pose_graph_2d: ReadG2oFile parses
// VERTEX_SE2 / EDGE_SE2 records, InitializeChordally computes the initial
// estimate, then the problem is built the way pose_graph_2d.cc's
// BuildOptimizationProblem does (PoseGraph2dErrorTerm, UnitComplexManifold,
// first pose constant) and solved with SPARSE_NORMAL_CHOLESKY.
#include <unistd.h>

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>

#include "ceres/ceres.h"
#include "common/read_g2o.h"
#include "common/sqrt_information.h"
#include "common_init.h"
#include "pose_graph_2d/chordal_initialization.h"
#include "pose_graph_2d/pose_graph_2d_error_term.h"
#include "pose_graph_2d/types.h"
#include "pose_graph_2d/unit_complex_manifold.h"

using ceres::examples::Constraint2d;
using ceres::examples::Pose2d;

static std::string g_path;

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  const char* tmp = getenv("TMPDIR");
  std::string tmpl = std::string(tmp && *tmp ? tmp : "/tmp") + "/fuzz_g2o_2d_XXXXXX";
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

  std::map<int, Pose2d> poses;
  std::vector<Constraint2d> constraints;
  // pose_graph_2d.cc CHECKs that the file reads; it then needs constraints.
  if (!ceres::examples::ReadG2oFile(g_path, &poses, &constraints)) return 0;
  if (constraints.empty() || poses.empty()) return 0;
  for (const Constraint2d& c : constraints) {
    // BuildOptimizationProblem CHECKs both poses exist (InitializeChordally
    // looks them up with map::at), and AddResidualBlock requires distinct
    // parameter blocks, so such graphs are rejected.
    if (!poses.count(c.id_begin) || !poses.count(c.id_end) || c.id_begin == c.id_end)
      return 0;
  }
  // pose_graph_2d.cc CHECKs that the chordal estimate exists.
  if (!ceres::examples::InitializeChordally(constraints, &poses)) return 0;
  // SetManifold CHECKs that PlusJacobian is finite at the block's current value
  // (internal/ceres/parameter_block.h), so the rotations it is attached to must
  // be finite (a yaw of inf/nan in the file gives a nan rotation).
  for (const auto& [id, pose] : poses)
    if (!pose.rotation.allFinite()) return 0;

  ceres::Problem problem;
  // Owned by problem (Problem::Options::manifold_ownership defaults to
  // TAKE_OWNERSHIP); constraints is non-empty, so it is always attached.
  ceres::Manifold* rotation_manifold = ceres::examples::UnitComplexManifold::Create();
  for (const Constraint2d& c : constraints) {
    Pose2d& b = poses[c.id_begin];
    Pose2d& e = poses[c.id_end];
    problem.AddResidualBlock(
        ceres::examples::PoseGraph2dErrorTerm::Create(
            c.x, c.y, c.rotation, ceres::examples::SqrtInformation(c.information)),
        nullptr, &b.x, &b.y, b.rotation.data(), &e.x, &e.y, e.rotation.data());
    problem.SetManifold(b.rotation.data(), rotation_manifold);
    problem.SetManifold(e.rotation.data(), rotation_manifold);
  }
  Pose2d& start = poses.begin()->second;
  if (problem.HasParameterBlock(&start.x)) {
    problem.SetParameterBlockConstant(&start.x);
    problem.SetParameterBlockConstant(&start.y);
    problem.SetParameterBlockConstant(start.rotation.data());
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

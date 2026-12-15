// ceres::Covariance::Compute + GetCovarianceBlock(InTangentSpace) over a
// fuzz-defined problem (see fuzz_problem.h): covariance_impl sparsity, DENSE_SVD
// and SPARSE_QR paths, rank-deficient handling, Problem::Evaluate.
#include <cstddef>
#include <cstdint>
#include <set>
#include <utility>
#include <vector>

#include "common_init.h"
#include "fuzz_problem.h"

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  if (size < 4) return -1;
  FuzzedDataProvider fdp(data, size);
  ceres_fuzz::FuzzProblem fp;
  ceres_fuzz::BuildProblem(&fdp, &fp);

  ceres::Covariance::Options co;
  co.num_threads = 1;
  co.algorithm_type = fdp.ConsumeBool() ? ceres::DENSE_SVD : ceres::SPARSE_QR;
  co.null_space_rank = fdp.ConsumeIntegralInRange<int>(-1, 3);
  co.min_reciprocal_condition_number = fdp.ConsumeProbability<double>() * 1e-6;
  co.apply_loss_function = fdp.ConsumeBool();

  // Covariance::Compute requires each block pair to appear once (in either
  // order); normalize to (i <= j) and dedupe.
  const int n = static_cast<int>(fp.params.size());
  std::set<std::pair<int, int>> idx;
  const int npairs = fdp.ConsumeIntegralInRange<int>(1, 6);
  for (int k = 0; k < npairs; ++k) {
    int i = fdp.ConsumeIntegralInRange<int>(0, n - 1);
    int j = fdp.ConsumeIntegralInRange<int>(0, n - 1);
    if (i > j) std::swap(i, j);
    idx.insert({i, j});
  }
  std::vector<std::pair<const double*, const double*>> blocks;
  for (const auto& p : idx)
    blocks.emplace_back(fp.params[p.first].data(), fp.params[p.second].data());

  ceres::Covariance cov(co);
  if (!cov.Compute(blocks, fp.problem.get())) return 0;
  for (const auto& p : idx) {
    const size_t si = fp.params[p.first].size(), sj = fp.params[p.second].size();
    std::vector<double> out(si * sj);
    cov.GetCovarianceBlock(fp.params[p.first].data(), fp.params[p.second].data(), out.data());
    const int ti = fp.problem->ParameterBlockTangentSize(fp.params[p.first].data());
    const int tj = fp.problem->ParameterBlockTangentSize(fp.params[p.second].data());
    std::vector<double> tout(static_cast<size_t>(ti) * tj + 1);
    cov.GetCovarianceBlockInTangentSpace(fp.params[p.first].data(),
                                         fp.params[p.second].data(), tout.data());
  }
  return 0;
}

// ceres::Problem's mutation API driven by an opcode stream: AddParameterBlock,
// AddResidualBlock, RemoveResidualBlock, RemoveParameterBlock,
// SetParameterBlockConstant/Variable, SetManifold, bounds, Problem::Evaluate
// (with residual/parameter block subsets) and short Solves between mutations,
// with Problem::Options::enable_fast_removal on or off.
//
// Every call keeps the API contract (include/ceres/problem.h); ceres CHECK-fails
// on misuse, which is caller error, not a library bug:
//  - only live residual block ids are removed or passed to Evaluate
//  - only present parameter blocks are removed, made constant/variable, bounded
//    or passed to Evaluate, each at most once per list
//  - parameter blocks in one residual block are distinct, and a slot keeps one
//    size for the whole input (re-adding with another size CHECK-fails)
//  - SetManifold CHECKs PlusJacobian at the current value (parameter_block.h),
//    so manifolds are only attached at finite values (sphere: nonzero norm)
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
#include <vector>

#include "common_init.h"
#include "fuzz_problem.h"

using ceres_fuzz::FuzzCost;

extern "C" int LLVMFuzzerInitialize(int*, char***) {
  ceres_fuzz::QuietLogging();
  return 0;
}

namespace {
constexpr int kSlots = 6;

bool Finite(const std::vector<double>& v) {
  return std::all_of(v.begin(), v.end(), [](double d) { return std::isfinite(d); });
}
}  // namespace

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size) {
  if (size < 4) return -1;
  FuzzedDataProvider fdp(data, size);

  ceres::Problem::Options popts;
  popts.enable_fast_removal = fdp.ConsumeBool();
  ceres::Problem problem(popts);

  std::vector<std::vector<double>> params(kSlots);
  for (auto& p : params) p.resize(fdp.ConsumeIntegralInRange<int>(1, 4));
  std::vector<ceres::ResidualBlockId> live;

  auto present = [&](int s) { return problem.HasParameterBlock(params[s].data()); };
  auto pick_present = [&](int* out) {
    std::vector<int> ps;
    for (int s = 0; s < kSlots; ++s)
      if (present(s)) ps.push_back(s);
    if (ps.empty()) return false;
    *out = ps[fdp.ConsumeIntegralInRange<size_t>(0, ps.size() - 1)];
    return true;
  };

  // Build phase, as a real caller does before mutating or evaluating: 1..kSlots
  // parameter blocks, then 1..4 residual blocks over them. Every input therefore
  // reaches the mutation ops with a non-empty problem. Evaluate stays reachable
  // on any state the ops produce (all residuals removed, all blocks constant,
  // ...), so nothing that crashes there is filtered.
  const int nbuild = fdp.ConsumeIntegralInRange<int>(1, kSlots);
  for (int s = 0; s < nbuild; ++s) {
    for (double& v : params[s]) v = FuzzCost::Value(&fdp);
    problem.AddParameterBlock(params[s].data(), static_cast<int>(params[s].size()));
  }
  const int nres = fdp.ConsumeIntegralInRange<int>(1, 4);
  for (int r = 0; r < nres; ++r) {
    const int np = fdp.ConsumeIntegralInRange<int>(1, std::min(3, nbuild));
    std::set<int> used;
    std::vector<int> sizes;
    std::vector<double*> ptrs;
    for (int i = 0; i < np; ++i) {
      int s = fdp.ConsumeIntegralInRange<int>(0, nbuild - 1);
      while (used.count(s)) s = (s + 1) % nbuild;
      used.insert(s);
      sizes.push_back(static_cast<int>(params[s].size()));
      ptrs.push_back(params[s].data());
    }
    const int nr = fdp.ConsumeIntegralInRange<int>(1, 4);
    live.push_back(problem.AddResidualBlock(new FuzzCost(nr, sizes, &fdp),
                                            ceres_fuzz::MakeLoss(&fdp), ptrs));
  }

  const int nops = fdp.ConsumeIntegralInRange<int>(1, 48);
  for (int op = 0; op < nops && fdp.remaining_bytes() > 0; ++op) {
    switch (fdp.ConsumeIntegralInRange<int>(0, 10)) {
      case 0: {  // AddParameterBlock (fresh values when not yet present)
        const int s = fdp.ConsumeIntegralInRange<int>(0, kSlots - 1);
        if (!present(s))
          for (double& v : params[s]) v = FuzzCost::Value(&fdp);
        problem.AddParameterBlock(params[s].data(), static_cast<int>(params[s].size()));
        break;
      }
      case 1:
      case 2: {  // AddResidualBlock over 1-3 distinct slots (added if absent)
        const int np = fdp.ConsumeIntegralInRange<int>(1, 3);
        std::set<int> used;
        std::vector<int> sizes;
        std::vector<double*> ptrs;
        for (int i = 0; i < np; ++i) {
          int s = fdp.ConsumeIntegralInRange<int>(0, kSlots - 1);
          while (used.count(s)) s = (s + 1) % kSlots;
          used.insert(s);
          sizes.push_back(static_cast<int>(params[s].size()));
          ptrs.push_back(params[s].data());
        }
        const int nr = fdp.ConsumeIntegralInRange<int>(1, 4);
        live.push_back(problem.AddResidualBlock(new FuzzCost(nr, sizes, &fdp),
                                                ceres_fuzz::MakeLoss(&fdp), ptrs));
        break;
      }
      case 3: {  // RemoveResidualBlock
        if (live.empty()) break;
        const size_t i = fdp.ConsumeIntegralInRange<size_t>(0, live.size() - 1);
        problem.RemoveResidualBlock(live[i]);
        live.erase(live.begin() + static_cast<std::ptrdiff_t>(i));
        break;
      }
      case 4: {  // RemoveParameterBlock (also removes its residual blocks)
        int s;
        if (!pick_present(&s)) break;
        std::vector<ceres::ResidualBlockId> dep;
        problem.GetResidualBlocksForParameterBlock(params[s].data(), &dep);
        problem.RemoveParameterBlock(params[s].data());
        for (auto id : dep) live.erase(std::remove(live.begin(), live.end(), id), live.end());
        break;
      }
      case 5: {  // SetParameterBlockConstant / Variable
        int s;
        if (!pick_present(&s)) break;
        if (fdp.ConsumeBool()) {
          problem.SetParameterBlockConstant(params[s].data());
        } else {
          problem.SetParameterBlockVariable(params[s].data());
        }
        break;
      }
      case 6: {  // SetManifold (or clear it)
        int s;
        if (!pick_present(&s)) break;
        double* x = params[s].data();
        const int n = static_cast<int>(params[s].size());
        const int kind = fdp.ConsumeIntegralInRange<int>(0, 3);
        if (kind == 0) {
          problem.SetManifold(x, nullptr);
          break;
        }
        if (!Finite(params[s])) break;
        if (kind == 1) {
          std::vector<int> constant;
          for (int i = 0; i < n; ++i)
            if (fdp.ConsumeBool()) constant.push_back(i);
          problem.SetManifold(x, new ceres::SubsetManifold(n, constant));
        } else if (kind == 2 && n == 4) {
          problem.SetManifold(x, new ceres::QuaternionManifold);
        } else if (kind == 3 && n >= 2) {
          double n2 = 0;
          for (double v : params[s]) n2 += v * v;
          if (n2 > 1e-200 && std::isfinite(n2))
            problem.SetManifold(x, new ceres::SphereManifold<ceres::DYNAMIC>(n));
        }
        break;
      }
      case 7: {  // bounds
        int s;
        if (!pick_present(&s)) break;
        const int i = fdp.ConsumeIntegralInRange<int>(0, static_cast<int>(params[s].size()) - 1);
        if (fdp.ConsumeBool()) {
          problem.SetParameterLowerBound(params[s].data(), i, FuzzCost::Value(&fdp));
        } else {
          problem.SetParameterUpperBound(params[s].data(), i, FuzzCost::Value(&fdp));
        }
        break;
      }
      case 8:
      case 9: {  // Evaluate, optionally over subsets of live blocks
        ceres::Problem::EvaluateOptions eo;
        eo.apply_loss_function = fdp.ConsumeBool();
        eo.num_threads = 1;
        if (fdp.ConsumeBool())
          for (auto id : live)
            if (fdp.ConsumeBool()) eo.residual_blocks.push_back(id);
        if (fdp.ConsumeBool())
          for (int s = 0; s < kSlots; ++s)
            if (present(s) && fdp.ConsumeBool()) eo.parameter_blocks.push_back(params[s].data());
        double cost = 0;
        std::vector<double> residuals, gradient;
        ceres::CRSMatrix jacobian;
        const int want = fdp.ConsumeIntegralInRange<int>(0, 7);
        problem.Evaluate(eo, &cost, (want & 1) ? &residuals : nullptr,
                         (want & 2) ? &gradient : nullptr, (want & 4) ? &jacobian : nullptr);
        break;
      }
      default: {  // short Solve
        ceres::Solver::Options o;
        o.max_num_iterations = fdp.ConsumeIntegralInRange<int>(0, 5);
        o.num_threads = 1;
        o.logging_type = ceres::SILENT;
        o.minimizer_type = fdp.ConsumeBool() ? ceres::TRUST_REGION : ceres::LINE_SEARCH;
        o.linear_solver_type =
            static_cast<ceres::LinearSolverType>(fdp.ConsumeIntegralInRange<int>(0, 6));
        o.max_solver_time_in_seconds = 5;
        ceres::Solver::Summary summary;
        ceres::Solve(o, &problem, &summary);
        break;
      }
    }
  }
  return 0;
}

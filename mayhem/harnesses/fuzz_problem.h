// Shared helper for the ceres public-API harnesses: builds a small ceres::Problem
// whose shape, values, cost coefficients, losses, manifolds and bounds all come
// from the fuzzer input. Only calls that satisfy the documented API contract are
// made (ceres CHECK-fails on misuse, which is caller error, not a library bug):
//  - parameter blocks have size > 0 and are distinct within a residual block
//  - SubsetManifold constant indices are unique and < size
//  - TolerantLoss needs a >= 0, b > 0 (all loss scales here are > 0)
//  - SetManifold CHECKs that Manifold::PlusJacobian succeeds at the block's
//    current value, so manifolds are only attached to finite-valued blocks
#ifndef CERES_MAYHEM_FUZZ_PROBLEM_H_
#define CERES_MAYHEM_FUZZ_PROBLEM_H_

#include <fuzzer/FuzzedDataProvider.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <set>
#include <vector>

#include "ceres/ceres.h"

namespace ceres_fuzz {

// Residual j of a block = a_j + sum_k c_{j,k} * x_k + q_j * x_0 * x_0 * x_last,
// where x is the concatenation of the block's parameters. Values are fuzz-chosen
// doubles (including inf/nan and huge magnitudes).
class FuzzCost final : public ceres::CostFunction {
 public:
  FuzzCost(int num_residuals, const std::vector<int>& sizes,
           FuzzedDataProvider* fdp, bool write_jacobians = true)
      : write_jacobians_(write_jacobians) {
    set_num_residuals(num_residuals);
    total_ = 0;
    for (int s : sizes) {
      mutable_parameter_block_sizes()->push_back(s);
      total_ += s;
    }
    a_.resize(num_residuals);
    q_.resize(num_residuals);
    // Coefficients are drawn sparsely to keep the input small: one fuzz value
    // per residual, broadcast with a per-index pattern.
    const size_t ncoef = write_jacobians ? static_cast<size_t>(num_residuals) * total_ : 0;
    c_.resize(ncoef);
    for (int j = 0; j < num_residuals; ++j) {
      a_[j] = Value(fdp);
      q_[j] = Value(fdp);
    }
    for (size_t i = 0; i < ncoef; ++i) {
      c_[i] = fdp->remaining_bytes() ? Value(fdp) : static_cast<double>((i % 7) + 1);
    }
  }

  static double Value(FuzzedDataProvider* fdp) {
    switch (fdp->ConsumeIntegralInRange<int>(0, 7)) {
      case 0: return 0.0;
      case 1: return 1.0;
      case 2: return -1.0;
      case 3: return fdp->ConsumeFloatingPoint<double>();
      case 4: return INFINITY;
      case 5: return std::nan("");
      case 6: return 1e154 * fdp->ConsumeProbability<double>();
      default: return fdp->ConsumeFloatingPointInRange<double>(-100.0, 100.0);
    }
  }

  bool Evaluate(double const* const* parameters, double* residuals,
                double** jacobians) const override {
    const int nr = num_residuals();
    const auto& sizes = parameter_block_sizes();
    if (!write_jacobians_) {
      // Oversized-problem mode: never reached past preprocessing in practice.
      for (int j = 0; j < nr; ++j) residuals[j] = 0.0;
      return true;
    }
    const double x0 = parameters[0][0];
    const double xl = parameters[sizes.size() - 1][sizes.back() - 1];
    for (int j = 0; j < nr; ++j) {
      double r = a_[j] + q_[j] * x0 * x0 * xl;
      int k = 0;
      for (size_t b = 0; b < sizes.size(); ++b) {
        for (int i = 0; i < sizes[b]; ++i, ++k) {
          r += c_[static_cast<size_t>(j) * total_ + k] * parameters[b][i];
        }
      }
      residuals[j] = r;
    }
    if (jacobians != nullptr) {
      const int last = static_cast<int>(sizes.size()) - 1;
      int k = 0;
      for (size_t b = 0; b < sizes.size(); ++b) {
        const int kb = k;
        k += sizes[b];
        if (jacobians[b] == nullptr) continue;
        for (int j = 0; j < nr; ++j) {
          for (int i = 0; i < sizes[b]; ++i) {
            double d = c_[static_cast<size_t>(j) * total_ + kb + i];
            if (b == 0 && i == 0) d += 2.0 * q_[j] * x0 * xl;
            if (static_cast<int>(b) == last && i == sizes[b] - 1) d += q_[j] * x0 * x0;
            jacobians[b][j * sizes[b] + i] = d;
          }
        }
      }
    }
    return true;
  }

 private:
  bool write_jacobians_;
  int total_;
  std::vector<double> a_, q_, c_;
};

inline ceres::LossFunction* MakeLoss(FuzzedDataProvider* fdp) {
  const double s = 0.01 + fdp->ConsumeFloatingPointInRange<double>(0.0, 100.0);
  switch (fdp->ConsumeIntegralInRange<int>(0, 8)) {
    case 1: return new ceres::HuberLoss(s);
    case 2: return new ceres::SoftLOneLoss(s);
    case 3: return new ceres::CauchyLoss(s);
    case 4: return new ceres::ArctanLoss(s);
    case 5: return new ceres::TolerantLoss(s, 0.01 + s);
    case 6: return new ceres::TukeyLoss(s);
    case 7: return new ceres::ScaledLoss(new ceres::CauchyLoss(s), s, ceres::TAKE_OWNERSHIP);
    default: return nullptr;
  }
}

struct FuzzProblem {
  std::vector<std::vector<double>> params;
  std::unique_ptr<ceres::Problem> problem;
};

// Builds the problem. Returns false if the input is too short to describe one.
inline bool BuildProblem(FuzzedDataProvider* fdp, FuzzProblem* out) {
  out->problem = std::make_unique<ceres::Problem>();
  ceres::Problem& problem = *out->problem;
  const int nblocks = fdp->ConsumeIntegralInRange<int>(1, 6);
  out->params.resize(nblocks);
  for (int b = 0; b < nblocks; ++b) {
    const int size = fdp->ConsumeIntegralInRange<int>(1, 6);
    out->params[b].resize(size);
    for (int i = 0; i < size; ++i) out->params[b][i] = FuzzCost::Value(fdp);
    problem.AddParameterBlock(out->params[b].data(), size);
  }
  const int nres = fdp->ConsumeIntegralInRange<int>(1, 8);
  for (int r = 0; r < nres; ++r) {
    const int nr = fdp->ConsumeIntegralInRange<int>(1, 6);
    const int np = fdp->ConsumeIntegralInRange<int>(1, std::min(3, nblocks));
    std::vector<int> idx;
    std::set<int> used;
    while (static_cast<int>(idx.size()) < np) {
      int b = fdp->ConsumeIntegralInRange<int>(0, nblocks - 1);
      while (used.count(b)) b = (b + 1) % nblocks;  // keep blocks distinct
      used.insert(b);
      idx.push_back(b);
    }
    std::vector<int> sizes;
    std::vector<double*> ptrs;
    for (int b : idx) {
      sizes.push_back(static_cast<int>(out->params[b].size()));
      ptrs.push_back(out->params[b].data());
    }
    problem.AddResidualBlock(new FuzzCost(nr, sizes, fdp), MakeLoss(fdp), ptrs);
  }
  for (int b = 0; b < nblocks; ++b) {
    double* x = out->params[b].data();
    const int size = static_cast<int>(out->params[b].size());
    const bool finite = std::all_of(out->params[b].begin(), out->params[b].end(),
                                    [](double v) { return std::isfinite(v); });
    int choice = fdp->ConsumeIntegralInRange<int>(0, 7);
    if (!finite && choice >= 2 && choice <= 5) choice = 0;
    switch (choice) {
      case 1:
        problem.SetParameterBlockConstant(x);
        break;
      case 2: {
        std::vector<int> constant;
        for (int i = 0; i < size; ++i)
          if (fdp->ConsumeBool()) constant.push_back(i);
        problem.SetManifold(x, new ceres::SubsetManifold(size, constant));
        break;
      }
      case 3:
        if (size == 4) problem.SetManifold(x, new ceres::QuaternionManifold);
        break;
      case 4:
        if (size == 4) problem.SetManifold(x, new ceres::EigenQuaternionManifold);
        break;
      case 5:
        // A point on the sphere manifold must have a nonzero, finite norm.
        if (size >= 2) {
          double n2 = 0;
          for (int i = 0; i < size; ++i) n2 += x[i] * x[i];
          if (n2 > 1e-200 && std::isfinite(n2))
            problem.SetManifold(x, new ceres::SphereManifold<ceres::DYNAMIC>(size));
        }
        break;
      case 6: {
        const int i = fdp->ConsumeIntegralInRange<int>(0, size - 1);
        problem.SetParameterLowerBound(x, i, FuzzCost::Value(fdp));
        if (fdp->ConsumeBool()) problem.SetParameterUpperBound(x, i, FuzzCost::Value(fdp));
        break;
      }
      default:
        break;
    }
  }
  return true;
}

}  // namespace ceres_fuzz

#endif  // CERES_MAYHEM_FUZZ_PROBLEM_H_

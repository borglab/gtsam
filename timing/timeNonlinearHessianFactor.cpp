/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// timeNonlinearHessianFactor.cpp
// Compare normal equations for a synthetic curve fit by GTSAM contributors.

#include <gtsam/linear/HessianFactor.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/nonlinear/NonlinearHessianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <algorithm>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace gtsam;

// Fit y = a*x + b*x*x using uniformly spaced samples of a cubic.
class CurveFactor : public NonlinearHessianFactor {
 public:
  explicit CurveFactor(size_t count)
      : NonlinearHessianFactor({0}), count_(count) {}

  size_t dim() const override { return count_; }

  double evaluateHessian(const Values& values,
                         SymmetricBlockMatrix* system) const override {
    Matrix2 hessian = Matrix2::Zero();
    Vector2 gradient = Vector2::Zero();
    double cost = 0.0;
    visit(values, [&](size_t, const Vector2& row, double residual) {
      cost += residual * residual;
      if (system) {
        hessian.noalias() += row * row.transpose();
        gradient += row * residual;
      }
    });
    if (system) {
      system->setDiagonalBlock(0, hessian);
      system->setOffDiagonalBlock(0, 1, gradient);
    }
    return cost;
  }

  HessianFactor fromRows(const Values& values) const {
    Matrix rows(count_, 2);
    Vector rhs(count_);
    visit(values, [&](size_t i, const Vector2& row, double residual) {
      rows.row(i) = row.transpose();
      rhs(i) = -residual;
    });
    return HessianFactor(JacobianFactor(0, rows, rhs));
  }

 private:
  size_t count_;

  template <typename Visitor>
  void visit(const Values& values, Visitor visitor) const {
    const Vector2 coefficients = values.at<Vector2>(0);
    for (size_t i = 0; i < count_; ++i) {
      const double x = static_cast<double>(i) / count_;
      const Vector2 row{x, x * x};
      visitor(i, row, row.dot(coefficients) - x * x * x);
    }
  }
};

template <typename Function>
double medianMicros(int repetitions, Function run) {
  std::vector<double> samples;
  for (int trial = 0; trial < 7; ++trial) {
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < repetitions; ++i) run();
    const auto elapsed = std::chrono::steady_clock::now() - start;
    samples.push_back(
        std::chrono::duration<double, std::micro>(elapsed).count() / repetitions);
  }
  std::sort(samples.begin(), samples.end());
  return samples[samples.size() / 2];
}
}  // namespace

int main() {
  gtsam::Values values;
  values.insert(0, gtsam::Vector2{0.2, 0.3});
  std::cout << "samples,rows_to_hessian_us,direct_us,max_abs_difference\n";
  for (int count : {64, 4096, 65536}) {
    const CurveFactor factor(count);
    const auto rows = factor.fromRows(values).augmentedInformation();
    const auto direct = factor.linearize(values)->augmentedInformation();
    if (!rows.isApprox(direct, 1e-10)) {
      throw std::runtime_error("Inconsistent augmented information matrices");
    }
    const int repetitions = 1000000 / count;
    const double fromRows =
        medianMicros(repetitions, [&] { factor.fromRows(values); });
    const double accumulated =
        medianMicros(repetitions, [&] { factor.linearize(values); });
    std::cout << count << ',' << fromRows << ',' << accumulated << ','
              << (rows - direct).cwiseAbs().maxCoeff() << '\n';
  }
}

#include "carla_plan/path_smoothing.hpp"

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <cmath>
#include <stdexcept>

namespace carla_plan {

Polyline resample_polyline(const std::vector<double>& xs, const std::vector<double>& ys,
                           double step) {
  if (xs.size() != ys.size() || xs.size() < 2) {
    throw std::invalid_argument("resample_polyline: need >= 2 points, equal-length xs/ys");
  }
  if (!(step > 0.0)) throw std::invalid_argument("resample_polyline: step must be > 0");

  std::vector<double> cum(xs.size(), 0.0);
  for (std::size_t i = 1; i < xs.size(); ++i) {
    cum[i] = cum[i - 1] + std::hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
  }
  const double total = cum.back();
  if (total <= 0.0) throw std::invalid_argument("resample_polyline: zero-length polyline");

  const std::size_t nseg = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(total / step)));
  const double h = total / static_cast<double>(nseg);
  Polyline out;
  out.first.reserve(nseg + 1);
  out.second.reserve(nseg + 1);
  std::size_t seg = 0;
  for (std::size_t k = 0; k <= nseg; ++k) {
    const double t = (k == nseg) ? total : k * h;
    while (seg + 2 < cum.size() && cum[seg + 1] < t) ++seg;
    const double len = cum[seg + 1] - cum[seg];
    const double a = len > 0.0 ? (t - cum[seg]) / len : 0.0;
    out.first.push_back(xs[seg] + a * (xs[seg + 1] - xs[seg]));
    out.second.push_back(ys[seg] + a * (ys[seg + 1] - ys[seg]));
  }
  return out;
}

Polyline smooth_polyline(const std::vector<double>& xs, const std::vector<double>& ys,
                         double smoothing_length, double step) {
  if (smoothing_length < 0.0) throw std::invalid_argument("smooth_polyline: length must be >= 0");
  Polyline r = resample_polyline(xs, ys, step);
  const int n = static_cast<int>(r.first.size());
  if (n < 4 || smoothing_length == 0.0) return r;

  const double h = std::hypot(r.first[1] - r.first[0], r.second[1] - r.second[0]);
  const double lam = std::pow(smoothing_length / h, 4);
  constexpr double kPin = 1e10;  // huge data weight on the endpoints = pinned

  // A = W + lam * D2^T D2   (symmetric positive definite, 5 nonzero diagonals)
  using Trip = Eigen::Triplet<double>;
  std::vector<Trip> trips;
  trips.reserve(static_cast<std::size_t>(n) * 10);
  for (int i = 0; i < n; ++i) trips.emplace_back(i, i, (i == 0 || i == n - 1) ? kPin : 1.0);
  const double c[3] = {1.0, -2.0, 1.0};
  for (int row = 0; row + 2 < n; ++row) {
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) trips.emplace_back(row + a, row + b, lam * c[a] * c[b]);
  }
  Eigen::SparseMatrix<double> A(n, n);
  A.setFromTriplets(trips.begin(), trips.end());  // duplicate entries are summed

  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(A);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("smooth_polyline: factorization failed");
  }
  Eigen::VectorXd bx(n), by(n);
  for (int i = 0; i < n; ++i) {
    const double w = (i == 0 || i == n - 1) ? kPin : 1.0;
    bx[i] = w * r.first[i];
    by[i] = w * r.second[i];
  }
  const Eigen::VectorXd sx = solver.solve(bx), sy = solver.solve(by);
  return {std::vector<double>(sx.data(), sx.data() + n),
          std::vector<double>(sy.data(), sy.data() + n)};
}

}  // namespace carla_plan

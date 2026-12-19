#pragma once

#include <utility>
#include <vector>

namespace carla_plan {

using Polyline = std::pair<std::vector<double>, std::vector<double>>;  // (xs, ys)

// Resample a polyline at uniform arc-length spacing (<= step), keeping both endpoints.
Polyline resample_polyline(const std::vector<double>& xs, const std::vector<double>& ys,
                           double step);

// Whittaker (bending-energy) smoother: resample at `step`, then per coordinate solve
//   min  sum (y_i - x_i)^2 + lambda * sum (y_i - 2 y_{i+1} + y_{i+2})^2,  endpoints pinned,
// with lambda = (smoothing_length / spacing)^4. Removes kinks shorter than ~smoothing_length
// while barely shrinking curves (inward shift ~ L^4 / R^3). smoothing_length = 0 -> resample only.
Polyline smooth_polyline(const std::vector<double>& xs, const std::vector<double>& ys,
                         double smoothing_length, double step = 1.0);

}  // namespace carla_plan

#include "carla_plan/polynomial.hpp"

#include <Eigen/Dense>
#include <stdexcept>

namespace carla_plan {

double PolyTrajectory::x(double t) const {
  return c_[0] + t * (c_[1] + t * (c_[2] + t * (c_[3] + t * (c_[4] + t * c_[5]))));
}
double PolyTrajectory::dx(double t) const {
  return c_[1] + t * (2 * c_[2] + t * (3 * c_[3] + t * (4 * c_[4] + t * 5 * c_[5])));
}
double PolyTrajectory::ddx(double t) const {
  return 2 * c_[2] + t * (6 * c_[3] + t * (12 * c_[4] + t * 20 * c_[5]));
}
double PolyTrajectory::dddx(double t) const { return 6 * c_[3] + t * (24 * c_[4] + t * 60 * c_[5]); }

double PolyTrajectory::squared_jerk_integral() const {
  // jerk(t) = j0 + j1 t + j2 t^2  ->  integral of jerk^2 over [0, T]
  const double j0 = 6 * c_[3], j1 = 24 * c_[4], j2 = 60 * c_[5], T = T_;
  const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  return j0 * j0 * T + j0 * j1 * T2 + (j1 * j1 + 2 * j0 * j2) * T3 / 3.0 + j1 * j2 * T4 / 2.0 +
         j2 * j2 * T5 / 5.0;
}

PolyTrajectory quintic(double x0, double v0, double a0, double x1, double v1, double a1, double T) {
  if (!(T > 0.0)) throw std::invalid_argument("quintic: T must be > 0");
  const double T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
  Eigen::Matrix3d A;
  A << T3, T4, T5,
       3 * T2, 4 * T3, 5 * T4,
       6 * T, 12 * T2, 20 * T3;
  const Eigen::Vector3d b(x1 - (x0 + v0 * T + 0.5 * a0 * T2), v1 - (v0 + a0 * T), a1 - a0);
  const Eigen::Vector3d c = A.fullPivLu().solve(b);
  return PolyTrajectory({x0, v0, 0.5 * a0, c[0], c[1], c[2]}, T);
}

PolyTrajectory quartic(double x0, double v0, double a0, double v1, double a1, double T) {
  if (!(T > 0.0)) throw std::invalid_argument("quartic: T must be > 0");
  const double T2 = T * T, T3 = T2 * T;
  Eigen::Matrix2d A;
  A << 3 * T2, 4 * T3,
       6 * T, 12 * T2;
  const Eigen::Vector2d b(v1 - (v0 + a0 * T), a1 - a0);
  const Eigen::Vector2d c = A.fullPivLu().solve(b);
  return PolyTrajectory({x0, v0, 0.5 * a0, c[0], c[1], 0.0}, T);
}

}  // namespace carla_plan

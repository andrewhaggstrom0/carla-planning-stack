#include "carla_plan/mpc.hpp"

#include <osqp.h>

#include <Eigen/Sparse>
#include <algorithm>
#include <chrono>
#include <cmath>

#include "carla_plan/geometry.hpp"

namespace carla_plan {

namespace {
using SpMat = Eigen::SparseMatrix<OSQPFloat, Eigen::ColMajor, OSQPInt>;
using Trip = Eigen::Triplet<OSQPFloat, OSQPInt>;
}  // namespace

MpcOutput MpcController::compute(const ReferencePath& path, const SpeedProfile* prof,
                                 double rear_x, double rear_y, double yaw, double v, double s_lo,
                                 double s_hi) {
  const auto t0 = std::chrono::steady_clock::now();
  const int N = p_.horizon;
  const double L = vp_.wheelbase, dt = p_.dt;

  MpcOutput out;
  const Frenet f = path.to_frenet(rear_x, rear_y, s_lo, s_hi);
  out.s = f.s;
  out.ey = f.d;
  out.epsi = wrap_angle(yaw - path.heading(f.s));

  // ---- preview along the horizon: speed, curvature, feedforward steer, ZOH model -------------
  std::vector<double> vk(N), dff(N), b1(N), b2(N);
  double s = f.s;
  for (int k = 0; k < N; ++k) {
    const double vplan = (k == 0 || prof == nullptr) ? v : prof->speed(s);
    vk[k] = std::max(p_.v_min, vplan);
    const double kappa = path.curvature(s);
    dff[k] = std::atan(L * kappa) + p_.understeer_gain * vk[k] * vk[k] * kappa;
    const double c = 1.0 + (L * kappa) * (L * kappa);
    const double b = vk[k] * c / L;           // e_psi' = b * (delta - delta_ff)
    b2[k] = b * dt;                           // ZOH of the double integrator
    b1[k] = vk[k] * b * dt * dt / 2.0;
    s += vk[k] * dt;
  }

  // ---- decision vector z = [x_1 .. x_N (2 each), delta_0 .. delta_{N-1}] ---------------------
  const int nx = 2 * N, n = 3 * N;
  auto X = [](int k) { return 2 * (k - 1); };  // index of x_k (k = 1..N)
  auto U = [nx](int k) { return nx + k; };     // index of delta_k (k = 0..N-1)

  // Cost 1/2 z'Pz + q'z with P = 2 * (weights); only the upper triangle goes to OSQP.
  std::vector<Trip> pt;
  Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1> q = Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>::Zero(n);
  for (int k = 1; k <= N; ++k) {
    const double w = (k == N) ? p_.q_terminal : 1.0;
    pt.emplace_back(X(k), X(k), 2.0 * w * p_.q_ey);
    pt.emplace_back(X(k) + 1, X(k) + 1, 2.0 * w * p_.q_epsi);
  }
  for (int k = 0; k < N; ++k) {
    pt.emplace_back(U(k), U(k), 2.0 * p_.r_delta);
    q[U(k)] += -2.0 * p_.r_delta * dff[k];
    pt.emplace_back(U(k), U(k), 2.0 * p_.r_rate);  // (delta_k - delta_{k-1})^2, diag part of k
    if (k == 0) {
      q[U(0)] += -2.0 * p_.r_rate * prev_delta_;
    } else {
      pt.emplace_back(U(k - 1), U(k - 1), 2.0 * p_.r_rate);
      pt.emplace_back(U(k - 1), U(k), -2.0 * p_.r_rate);  // upper triangle only
    }
  }
  SpMat P(n, n);
  P.setFromTriplets(pt.begin(), pt.end());
  P.makeCompressed();

  // Constraints l <= A z <= u
  const int m = 2 * N + N + N;  // dynamics, steer box, steer rate
  std::vector<Trip> at;
  Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1> lo(m), hi(m);
  int row = 0;
  for (int k = 0; k < N; ++k) {
    // x_{k+1} - A x_k - B delta_k = -B delta_ff_k  (x_0 known -> moved to the right side)
    const double a12 = vk[k] * dt;
    double r0 = -b1[k] * dff[k], r1 = -b2[k] * dff[k];
    at.emplace_back(row, X(k + 1), 1.0);
    at.emplace_back(row + 1, X(k + 1) + 1, 1.0);
    if (k == 0) {
      r0 += out.ey + a12 * out.epsi;
      r1 += out.epsi;
    } else {
      at.emplace_back(row, X(k), -1.0);
      at.emplace_back(row, X(k) + 1, -a12);
      at.emplace_back(row + 1, X(k) + 1, -1.0);
    }
    at.emplace_back(row, U(k), -b1[k]);
    at.emplace_back(row + 1, U(k), -b2[k]);
    lo[row] = hi[row] = r0;
    lo[row + 1] = hi[row + 1] = r1;
    row += 2;
  }
  for (int k = 0; k < N; ++k, ++row) {
    at.emplace_back(row, U(k), 1.0);
    lo[row] = -vp_.max_steer;
    hi[row] = vp_.max_steer;
  }
  for (int k = 0; k < N; ++k, ++row) {
    at.emplace_back(row, U(k), 1.0);
    if (k == 0) {
      const double r = p_.max_steer_rate * p_.ctrl_dt;
      lo[row] = prev_delta_ - r;
      hi[row] = prev_delta_ + r;
    } else {
      at.emplace_back(row, U(k - 1), -1.0);
      lo[row] = -p_.max_steer_rate * dt;
      hi[row] = p_.max_steer_rate * dt;
    }
  }
  SpMat A(m, n);
  A.setFromTriplets(at.begin(), at.end());
  A.makeCompressed();

  // ---- solve ---------------------------------------------------------------------------------
  OSQPSettings* settings = OSQPSettings_new();
  settings->verbose = 0;
  settings->polishing = 1;
  settings->eps_abs = 1e-5;
  settings->eps_rel = 1e-5;
  OSQPCscMatrix* Pc = OSQPCscMatrix_new(n, n, P.nonZeros(), P.valuePtr(), P.innerIndexPtr(), P.outerIndexPtr());
  OSQPCscMatrix* Ac = OSQPCscMatrix_new(m, n, A.nonZeros(), A.valuePtr(), A.innerIndexPtr(), A.outerIndexPtr());
  OSQPSolver* solver = nullptr;
  const OSQPInt flag = osqp_setup(&solver, Pc, q.data(), Ac, lo.data(), hi.data(), m, n, settings);
  if (flag == 0 && osqp_solve(solver) == 0 &&
      (solver->info->status_val == OSQP_SOLVED || solver->info->status_val == OSQP_SOLVED_INACCURATE)) {
    out.solved = true;
    const OSQPFloat* z = solver->solution->x;
    out.delta = z[U(0)];
    out.deltas.resize(N);
    out.pred_ey.resize(N);
    for (int k = 0; k < N; ++k) {
      out.deltas[k] = z[U(k)];
      out.pred_ey[k] = z[X(k + 1)];
    }
  } else {  // fallback: feedforward, rate-limited from the previous command
    const double r = p_.max_steer_rate * p_.ctrl_dt;
    out.delta = std::clamp(dff[0], prev_delta_ - r, prev_delta_ + r);
  }
  osqp_cleanup(solver);
  OSQPCscMatrix_free(Ac);
  OSQPCscMatrix_free(Pc);
  OSQPSettings_free(settings);

  out.delta = std::clamp(out.delta, -vp_.max_steer, vp_.max_steer);
  prev_delta_ = out.delta;
  out.steer = out.delta / vp_.max_steer;
  out.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return out;
}

}  // namespace carla_plan

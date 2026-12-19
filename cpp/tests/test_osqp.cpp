#include <gtest/gtest.h>
#include <osqp.h>

// OSQP's own demo QP: min 1/2 x'Px + q'x  s.t.  x1 + x2 = 1,  0 <= x_i <= 0.7.  Answer (0.3, 0.7).
// Matrices are CSC (compressed sparse column), P upper-triangular.
TEST(Osqp, SolvesDemoProblem) {
  OSQPFloat P_x[3] = {4.0, 1.0, 2.0};
  OSQPInt P_i[3] = {0, 0, 1};
  OSQPInt P_p[3] = {0, 1, 3};
  OSQPFloat q[2] = {1.0, 1.0};
  OSQPFloat A_x[4] = {1.0, 1.0, 1.0, 1.0};
  OSQPInt A_i[4] = {0, 1, 0, 2};
  OSQPInt A_p[3] = {0, 2, 4};
  OSQPFloat l[3] = {1.0, 0.0, 0.0};
  OSQPFloat u[3] = {1.0, 0.7, 0.7};

  OSQPSettings* settings = OSQPSettings_new();
  settings->verbose = 0;
  settings->polishing = 1;
  OSQPCscMatrix* P = OSQPCscMatrix_new(2, 2, 3, P_x, P_i, P_p);
  OSQPCscMatrix* A = OSQPCscMatrix_new(3, 2, 4, A_x, A_i, A_p);
  OSQPSolver* solver = nullptr;

  ASSERT_EQ(osqp_setup(&solver, P, q, A, l, u, 3, 2, settings), 0);
  ASSERT_EQ(osqp_solve(solver), 0);
  EXPECT_EQ(solver->info->status_val, OSQP_SOLVED);
  EXPECT_NEAR(solver->solution->x[0], 0.3, 1e-4);
  EXPECT_NEAR(solver->solution->x[1], 0.7, 1e-4);

  osqp_cleanup(solver);
  OSQPCscMatrix_free(A);
  OSQPCscMatrix_free(P);
  OSQPSettings_free(settings);
}

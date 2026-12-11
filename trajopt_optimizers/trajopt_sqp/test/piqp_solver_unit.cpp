/**
 * @file piqp_solver_unit.cpp
 * @brief Tests the row partition, setup reuse and status handling of PIQPSolver
 *
 * @author Roelof Oomen
 * @date September 24, 2026
 *
 * @copyright Copyright (c) 2026, Roelof Oomen
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */
#include <trajopt_common/macros.h>
TRAJOPT_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <limits>
#include <vector>
TRAJOPT_IGNORE_WARNINGS_POP

#include <trajopt_ifopt/core/eigen_types.h>
#include <trajopt_sqp/piqp_solver.h>

using trajopt_sqp::PIQPSolver;
using trajopt_sqp::QPSolverStatus;

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kTol = 1e-4;

/** @brief Build a row-major matrix from triplets, keeping explicitly given zeros as stored entries */
trajopt_ifopt::Jacobian makeMatrix(Eigen::Index rows,
                                   Eigen::Index cols,
                                   const std::vector<Eigen::Triplet<double>>& triplets)
{
  trajopt_ifopt::Jacobian matrix(rows, cols);
  matrix.setFromTriplets(triplets.begin(), triplets.end());
  return matrix;
}

/**
 * @brief Minimize x'x + g'x subject to l <= A x <= u
 * @return Whether the solve succeeded; the solution is written to x
 */
bool solveQP(PIQPSolver& solver,
             const Eigen::VectorXd& g,
             const trajopt_ifopt::Jacobian& A,
             const Eigen::VectorXd& l,
             const Eigen::VectorXd& u,
             Eigen::VectorXd& x)
{
  const Eigen::Index n = g.size();
  trajopt_ifopt::Jacobian hessian(n, n);
  hessian.setIdentity();

  solver.clear();
  solver.init(n, A.rows());
  solver.updateHessianMatrix(hessian);
  solver.updateGradient(g);
  solver.updateLinearConstraintsMatrix(A);
  solver.updateBounds(l, u);
  const bool solved = solver.solve();
  x = solver.getSolution();
  return solved;
}

/** @brief Minimize (x0 - 2)^2 + (x1 - 2)^2 subject to x0 + x1 <= 1, which is solved by (0.5, 0.5) */
bool solveSumBoundedQP(PIQPSolver& solver)
{
  const auto A = makeMatrix(1, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 } });
  Eigen::VectorXd x;
  return solveQP(
      solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Matrix<double, 1, 1>(-kInf), Eigen::Matrix<double, 1, 1>(1.0), x);
}
}  // namespace

TEST(PIQPSolverUnit, EqualityRow)  // NOLINT
{
  PIQPSolver solver;
  const auto A = makeMatrix(1, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(
      solver, Eigen::Vector2d::Zero(), A, Eigen::Matrix<double, 1, 1>(2.0), Eigen::Matrix<double, 1, 1>(2.0), x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(1.0, 1.0), kTol));
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kInitialized);
}

TEST(PIQPSolverUnit, TwoSidedInequalityRow)  // NOLINT
{
  // Unconstrained optimum (2, 2) violates x0 + x1 <= 1
  PIQPSolver solver;
  const auto A = makeMatrix(1, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(
      solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Matrix<double, 1, 1>(-1.0), Eigen::Matrix<double, 1, 1>(1.0), x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(0.5, 0.5), kTol));
}

TEST(PIQPSolverUnit, NegativeCoefficientBoundRows)  // NOLINT
{
  // -2 x0 in [-2, 10] means x0 in [-5, 1]; -x1 <= 1 means x1 >= -1
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, -2.0 }, { 1, 1, -1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(
      solveQP(solver, Eigen::Vector2d(-4.0, 4.0), A, Eigen::Vector2d(-2.0, -kInf), Eigen::Vector2d(10.0, 1.0), x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(1.0, -1.0), kTol));
}

TEST(PIQPSolverUnit, StoredZeroCoefficients)  // NOLINT
{
  // Stored zeros do not change the solution: row 0 stores only a zero, row 1 a zero next to its coefficient of x1
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, 0.0 }, { 1, 0, 0.0 }, { 1, 1, 1.0 } });
  ASSERT_EQ(A.nonZeros(), 3);
  Eigen::VectorXd x;
  ASSERT_TRUE(
      solveQP(solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Vector2d(-1.0, -kInf), Eigen::Vector2d(1.0, 1.0), x));
  EXPECT_TRUE(x.allFinite());
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(2.0, 1.0), kTol));
}

TEST(PIQPSolverUnit, LoneStoredZeroAtRangeEnd)  // NOLINT
{
  // A row storing only a zero holds for every x when zero lies in its range, also at an end of it
  const auto A = makeMatrix(1, 2, { { 0, 0, 0.0 } });
  for (const Eigen::Vector2d& range : { Eigen::Vector2d(0.0, 1.0), Eigen::Vector2d(-1.0, 0.0) })
  {
    PIQPSolver solver;
    Eigen::VectorXd x;
    ASSERT_TRUE(solveQP(solver,
                        Eigen::Vector2d(-4.0, -4.0),
                        A,
                        Eigen::Matrix<double, 1, 1>(range[0]),
                        Eigen::Matrix<double, 1, 1>(range[1]),
                        x));
    EXPECT_TRUE(x.isApprox(Eigen::Vector2d(2.0, 2.0), kTol));
  }
}

TEST(PIQPSolverUnit, LoneStoredZeroOutsideRangeFails)  // NOLINT
{
  // 0 * x0 in [1, 2] holds for no x
  PIQPSolver solver;
  const auto A = makeMatrix(1, 2, { { 0, 0, 0.0 } });
  Eigen::VectorXd x;
  EXPECT_FALSE(solveQP(
      solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Matrix<double, 1, 1>(1.0), Eigen::Matrix<double, 1, 1>(2.0), x));
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kFailed);
  EXPECT_EQ(solver.solver().result().info.status, piqp::Status::PIQP_PRIMAL_INFEASIBLE);
}

TEST(PIQPSolverUnit, FreeRows)  // NOLINT
{
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 }, { 1, 0, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(
      solveQP(solver, Eigen::Vector2d(-4.0, 2.0), A, Eigen::Vector2d(-kInf, -1e40), Eigen::Vector2d(kInf, 1e40), x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(2.0, -1.0), kTol));
}

TEST(PIQPSolverUnit, IntersectingBoundRows)  // NOLINT
{
  // x0 <= 3 and 2 x0 <= 2 on the same variable: the tighter one binds
  PIQPSolver solver;
  const auto A = makeMatrix(2, 1, { { 0, 0, 1.0 }, { 1, 0, 2.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(
      solver, Eigen::Matrix<double, 1, 1>(-4.0), A, Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(3.0, 2.0), x));
  EXPECT_NEAR(x[0], 1.0, kTol);
}

TEST(PIQPSolverUnit, DisjointBoundRowsFail)  // NOLINT
{
  // x0 >= 2 and x0 <= 1 on the same variable
  PIQPSolver solver;
  const auto A = makeMatrix(2, 1, { { 0, 0, -1.0 }, { 1, 0, 1.0 } });
  Eigen::VectorXd x;
  EXPECT_FALSE(solveQP(
      solver, Eigen::Matrix<double, 1, 1>::Zero(), A, Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(-2.0, 1.0), x));
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kFailed);
}

TEST(PIQPSolverUnit, ResolveAfterBoundsChange)  // NOLINT
{
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(
      solveQP(solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(1.0, 3.0), x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(1.0, 2.0), kTol));

  // Loosen the bound row and turn the second row into an equality
  solver.updateBounds(Eigen::Vector2d(-kInf, 2.5), Eigen::Vector2d(1.5, 2.5));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(1.25, 1.25), kTol));

  // The bound row becomes an equality too; no row enters or leaves the inequalities
  solver.updateBounds(Eigen::Vector2d(0.5, 2.5), Eigen::Vector2d(0.5, 2.5));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(0.5, 2.0), kTol));
}

TEST(PIQPSolverUnit, BoundsOnlyChangeKeepsTheSetup)  // NOLINT
{
  // A bound row on x0, a two-sided row on x0 + x1 and an equality on x2
  PIQPSolver solver;
  const auto A = makeMatrix(3, 3, { { 0, 0, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 }, { 2, 2, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(solver,
                      Eigen::Vector3d(-4.0, -4.0, 0.0),
                      A,
                      Eigen::Vector3d(-kInf, -kInf, 1.0),
                      Eigen::Vector3d(1.0, 3.0, 1.0),
                      x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector3d(1.0, 2.0, 1.0), kTol));
  EXPECT_FALSE(solver.reusedSetup());

  // Every row keeps its kind
  solver.updateBounds(Eigen::Vector3d(-kInf, -kInf, 2.0), Eigen::Vector3d(0.5, 2.0, 2.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector3d(0.5, 1.5, 2.0), kTol));
}

TEST(PIQPSolverUnit, NewGradientSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));

  // Unconstrained optimum (2, 0) violates x0 + x1 <= 1
  solver.updateGradient(Eigen::Vector2d(-4.0, 0.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(1.5, -0.5), kTol));
}

TEST(PIQPSolverUnit, NewHessianSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));

  // Minimize x0^2 + 3 x1^2 - 4 x0 - 4 x1
  solver.updateHessianMatrix(makeMatrix(2, 2, { { 0, 0, 1.0 }, { 1, 1, 3.0 } }));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(0.75, 0.25), kTol));
}

TEST(PIQPSolverUnit, NewConstraintMatrixSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));

  // x0 + 2 x1 <= 1
  solver.updateLinearConstraintsMatrix(makeMatrix(1, 2, { { 0, 0, 1.0 }, { 0, 1, 2.0 } }));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(1.0, 0.0), kTol));
}

TEST(PIQPSolverUnit, InfeasibleProblemFails)  // NOLINT
{
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 } });
  Eigen::VectorXd x;
  EXPECT_FALSE(solveQP(solver, Eigen::Vector2d::Zero(), A, Eigen::Vector2d(3.0, -kInf), Eigen::Vector2d(kInf, 1.0), x));
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kFailed);

  // A later successful solve clears the failure; the first row is now free
  solver.updateBounds(Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(kInf, 1.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kInitialized);
}

TEST(PIQPSolverUnit, DenseKKTSolverFails)  // NOLINT
{
  // The sparse backend rejects PIQP's own default KKT solver at setup
  PIQPSolver solver;
  solver.settings.kkt_solver = piqp::KKTSolver::dense_cholesky;
  const auto A = makeMatrix(1, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 } });
  Eigen::VectorXd x;
  EXPECT_FALSE(solveQP(
      solver, Eigen::Vector2d::Zero(), A, Eigen::Matrix<double, 1, 1>(2.0), Eigen::Matrix<double, 1, 1>(2.0), x));
  EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kFailed);

  // Only the settings and the bounds change
  solver.settings.kkt_solver = piqp::KKTSolver::sparse_ldlt;
  solver.updateBounds(Eigen::Matrix<double, 1, 1>(4.0), Eigen::Matrix<double, 1, 1>(4.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(2.0, 2.0), kTol));
}

TEST(PIQPSolverUnit, FailedSolveKeepsTheSetup)  // NOLINT
{
  // x0 + x1 >= 3 contradicts x0 + x1 <= 1
  PIQPSolver solver;
  const auto A = makeMatrix(2, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_FALSE(
      solveQP(solver, Eigen::Vector2d(-4.0, -4.0), A, Eigen::Vector2d(3.0, -kInf), Eigen::Vector2d(kInf, 1.0), x));

  // Loosen the first row without changing its kind
  solver.updateBounds(Eigen::Vector2d(0.0, -kInf), Eigen::Vector2d(kInf, 1.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(0.5, 0.5), kTol));
}

TEST(PIQPSolverUnit, KeptSetupFollowsBoundsBecomingFiniteOrInfinite)  // NOLINT
{
  // Bound rows on x0 and x1 around a row on x0 + x1; the unconstrained optimum is (2, 2)
  PIQPSolver solver;
  const auto A = makeMatrix(3, 2, { { 0, 0, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 }, { 2, 1, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(solver,
                      Eigen::Vector2d(-4.0, -4.0),
                      A,
                      Eigen::Vector3d(-kInf, -10.0, -kInf),
                      Eigen::Vector3d(1.0, kInf, kInf),
                      x));
  EXPECT_TRUE(x.isApprox(Eigen::Vector2d(1.0, 2.0), kTol));

  // x0 swaps its upper bound for a lower one and the middle row gains an upper bound
  solver.updateBounds(Eigen::Vector3d(3.0, -10.0, -kInf), Eigen::Vector3d(kInf, 3.2, kInf));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(3.0, 0.2), kTol));

  // x0 becomes free, the middle row loses its lower bound and x1 gains an upper bound
  solver.updateBounds(Eigen::Vector3d(-kInf, -kInf, -kInf), Eigen::Vector3d(kInf, 3.2, 0.5));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(2.0, 0.5), kTol));
}

TEST(PIQPSolverUnit, InitSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));

  solver.init(2, 1);
  solver.updateBounds(Eigen::Matrix<double, 1, 1>(-kInf), Eigen::Matrix<double, 1, 1>(2.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(1.0, 1.0), kTol));
}

TEST(PIQPSolverUnit, DisjointBoundRowsLeaveTheSetupUsable)  // NOLINT
{
  // -x0 <= 2 and x0 <= 1; the unconstrained optimum is 2
  PIQPSolver solver;
  const auto A = makeMatrix(2, 1, { { 0, 0, -1.0 }, { 1, 0, 1.0 } });
  Eigen::VectorXd x;
  ASSERT_TRUE(solveQP(
      solver, Eigen::Matrix<double, 1, 1>(-4.0), A, Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(2.0, 1.0), x));
  solver.updateBounds(Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(2.0, 0.5));
  ASSERT_TRUE(solver.solve());
  ASSERT_TRUE(solver.reusedSetup());

  // x0 >= 2 and x0 <= 1
  solver.updateBounds(Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(-2.0, 1.0));
  EXPECT_FALSE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());

  solver.updateBounds(Eigen::Vector2d(-kInf, -kInf), Eigen::Vector2d(2.0, 1.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_NEAR(solver.getSolution()[0], 1.0, kTol);
}

TEST(PIQPSolverUnit, SolveAfterRejectedSettingsSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));

  solver.settings.max_iter = 0;
  solver.updateBounds(Eigen::Matrix<double, 1, 1>(-kInf), Eigen::Matrix<double, 1, 1>(2.0));
  ASSERT_FALSE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());

  solver.settings.max_iter = 250;
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(1.0, 1.0), kTol));
}

TEST(PIQPSolverUnit, EnablingDerivativesSetsUpAgain)  // NOLINT
{
  PIQPSolver solver;
  ASSERT_TRUE(solveSumBoundedQP(solver));
  EXPECT_EQ(solver.inequalityRows(), std::vector<Eigen::Index>{ 0 });
  EXPECT_TRUE(solver.equalityRows().empty());

  // A bounds-only change would keep the setup, but PIQP reads enable_derivatives only at setup
  solver.settings.enable_derivatives = true;
  solver.updateBounds(Eigen::Matrix<double, 1, 1>(-kInf), Eigen::Matrix<double, 1, 1>(1.0));
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.reusedSetup());

  // x0 + x1 <= u is active at (u / 2, u / 2): raising u by one moves the solution by (0.5, 0.5)
  const Eigen::Matrix<double, 1, 1> dh_u(1.0);
  ASSERT_EQ(solver.solver().jvp(piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                Eigen::Ref<const Eigen::VectorXd>(dh_u)),
            piqp::Status::PIQP_SOLVED);
  EXPECT_TRUE(solver.solver().jvp_result().x.isApprox(Eigen::Vector2d(0.5, 0.5), kTol));

  // With the setting unchanged, a bounds-only change keeps the setup and the derivatives
  solver.updateBounds(Eigen::Matrix<double, 1, 1>(-kInf), Eigen::Matrix<double, 1, 1>(0.5));
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.reusedSetup());
  EXPECT_TRUE(solver.getSolution().isApprox(Eigen::Vector2d(0.25, 0.25), kTol));
  ASSERT_EQ(solver.solver().jvp(piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                piqp::nullopt,
                                Eigen::Ref<const Eigen::VectorXd>(dh_u)),
            piqp::Status::PIQP_SOLVED);
  EXPECT_TRUE(solver.solver().jvp_result().x.isApprox(Eigen::Vector2d(0.5, 0.5), kTol));
}

TEST(PIQPSolverUnit, SizesAreThoseOfInit)  // NOLINT
{
  PIQPSolver solver;
  EXPECT_EQ(solver.numVars(), 0);
  EXPECT_EQ(solver.numConstraints(), 0);

  ASSERT_TRUE(solver.init(3, 5));
  EXPECT_EQ(solver.numVars(), 3);
  EXPECT_EQ(solver.numConstraints(), 5);

  // A solve leaves the sizes as its own init() set them
  ASSERT_TRUE(solveSumBoundedQP(solver));
  EXPECT_EQ(solver.numVars(), 2);
  EXPECT_EQ(solver.numConstraints(), 1);

  ASSERT_TRUE(solver.clear());
  EXPECT_EQ(solver.numVars(), 0);
  EXPECT_EQ(solver.numConstraints(), 0);
}

namespace
{
/**
 * @brief Rows of every kind for the active-set tests, over x in R^4
 * @details Row 0 is an equality, rows 1 and 2 inequalities, rows 3 to 5 variable bounds, row 4 with a negative
 * coefficient. With kGradientA the solution holds rows 0, 2 (upper) and 3 (upper); with kGradientB rows 0, 3 (upper)
 * and 4 (lower, so x3 at its upper bound).
 */
trajopt_ifopt::Jacobian activeSetMatrix()
{
  return makeMatrix(6,
                    4,
                    { { 0, 0, 1.0 },
                      { 0, 1, 1.0 },
                      { 0, 2, 1.0 },
                      { 0, 3, 1.0 },
                      { 1, 0, 1.0 },
                      { 1, 1, -1.0 },
                      { 2, 2, 1.0 },
                      { 2, 3, 2.0 },
                      { 3, 0, 1.0 },
                      { 4, 3, -1.0 },
                      { 5, 1, 1.0 } });
}
const Eigen::Vector4d kGradientA(-2.0, 1.0, -1.0, -3.0);
const Eigen::Vector4d kGradientB(-3.0, -2.0, 0.0, -4.0);

Eigen::VectorXd activeSetLower()
{
  Eigen::VectorXd l(6);
  l << 1.0, -kInf, -1.0, -0.2, -0.4, -2.0;
  return l;
}

Eigen::VectorXd activeSetUpper()
{
  Eigen::VectorXd u(6);
  u << 1.0, 0.1, 0.5, 0.3, 0.05, 2.0;
  return u;
}

/** @brief Set up a solver with the active-set rows and the given gradient, without solving */
void setUpActiveSetQP(PIQPSolver& solver, const Eigen::VectorXd& g)
{
  trajopt_ifopt::Jacobian hessian(4, 4);
  hessian.setIdentity();
  solver.clear();
  solver.init(4, 6);
  solver.updateHessianMatrix(hessian);
  solver.updateGradient(g);
  solver.updateLinearConstraintsMatrix(activeSetMatrix());
  solver.updateBounds(activeSetLower(), activeSetUpper());
}

/** @brief The solution of PIQP alone at tight tolerances */
Eigen::VectorXd referenceSolution(const Eigen::VectorXd& g,
                                  const trajopt_ifopt::Jacobian& A,
                                  const Eigen::VectorXd& l,
                                  const Eigen::VectorXd& u)
{
  PIQPSolver reference;
  reference.settings.eps_abs = 1e-10;
  reference.settings.eps_rel = 1e-12;
  Eigen::VectorXd x;
  EXPECT_TRUE(solveQP(reference, g, A, l, u, x));
  return x;
}

constexpr double kActiveSetTol = 1e-6;
}  // namespace

TEST(PIQPSolverUnit, ActiveSetPredictionIsOffByDefault)  // NOLINT
{
  PIQPSolver solver;
  setUpActiveSetQP(solver, kGradientA);
  ASSERT_TRUE(solver.solve());
  solver.updateGradient(kGradientA * 1.01);
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.usedActiveSet());
}

TEST(PIQPSolverUnit, ActiveSetReproducesPIQP)  // NOLINT
{
  for (const Eigen::Vector4d& g : { kGradientA, kGradientB })
  {
    PIQPSolver solver;
    solver.active_set_prediction = true;
    setUpActiveSetQP(solver, g);
    ASSERT_TRUE(solver.solve());
    EXPECT_FALSE(solver.usedActiveSet());  // nothing to predict from yet

    // A nearby QP with the same binding rows: one KKT solve, the same solution as PIQP
    const Eigen::Vector4d g2 = g + Eigen::Vector4d(0.01, -0.02, 0.015, 0.005);
    solver.updateGradient(g2);
    ASSERT_TRUE(solver.solve());
    EXPECT_TRUE(solver.usedActiveSet());
    EXPECT_TRUE(solver.getSolution().isApprox(
        referenceSolution(g2, activeSetMatrix(), activeSetLower(), activeSetUpper()), kActiveSetTol));
    EXPECT_EQ(solver.getSolverStatus(), QPSolverStatus::kInitialized);
  }
}

TEST(PIQPSolverUnit, ActiveSetFollowsMovedBounds)  // NOLINT
{
  // A trust region shrinking or a held bound moving changes only the bounds
  PIQPSolver solver;
  solver.active_set_prediction = true;
  setUpActiveSetQP(solver, kGradientB);
  ASSERT_TRUE(solver.solve());

  Eigen::VectorXd l = activeSetLower();
  Eigen::VectorXd u = activeSetUpper();
  u[3] = 0.25;   // the held bound on x0
  l[4] = -0.35;  // the held bound on x3, through a negative coefficient
  solver.updateBounds(l, u);
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.usedActiveSet());
  EXPECT_TRUE(solver.getSolution().isApprox(referenceSolution(kGradientB, activeSetMatrix(), l, u), kActiveSetTol));
}

TEST(PIQPSolverUnit, ActiveSetChangeFallsBackToPIQP)  // NOLINT
{
  PIQPSolver solver;
  solver.active_set_prediction = true;
  setUpActiveSetQP(solver, kGradientA);
  ASSERT_TRUE(solver.solve());

  // kGradientB releases row 2 and holds row 4: the prediction fails its check and PIQP solves
  solver.updateGradient(kGradientB);
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.usedActiveSet());
  EXPECT_TRUE(solver.getSolution().isApprox(
      referenceSolution(kGradientB, activeSetMatrix(), activeSetLower(), activeSetUpper()), kActiveSetTol));

  // PIQP's solution predicts the new binding rows
  solver.updateGradient(kGradientB * 1.01);
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.usedActiveSet());
  EXPECT_TRUE(solver.getSolution().isApprox(
      referenceSolution(kGradientB * 1.01, activeSetMatrix(), activeSetLower(), activeSetUpper()), kActiveSetTol));
}

TEST(PIQPSolverUnit, ActiveSetReleasedRowFallsBackToPIQP)  // NOLINT
{
  // Raising the held upper bound of row 2 far enough releases it: its multiplier turns negative
  PIQPSolver solver;
  solver.active_set_prediction = true;
  setUpActiveSetQP(solver, kGradientA);
  ASSERT_TRUE(solver.solve());

  Eigen::VectorXd u = activeSetUpper();
  u[2] = 5.0;
  solver.updateBounds(activeSetLower(), u);
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.usedActiveSet());
  EXPECT_TRUE(solver.getSolution().isApprox(referenceSolution(kGradientA, activeSetMatrix(), activeSetLower(), u),
                                            kActiveSetTol));
}

TEST(PIQPSolverUnit, ActiveSetWithRedundantRows)  // NOLINT
{
  // Two copies of the binding inequality: the KKT system is singular without its regularization, and its
  // multipliers are not unique, but the solution is
  const trajopt_ifopt::Jacobian A = makeMatrix(2, 2, { { 0, 0, 1.0 }, { 0, 1, 1.0 }, { 1, 0, 1.0 }, { 1, 1, 1.0 } });
  const Eigen::Vector2d l(-kInf, -kInf);
  const Eigen::Vector2d u(1.0, 1.0);
  const Eigen::Vector2d g(-4.0, -4.0);

  PIQPSolver solver;
  solver.active_set_prediction = true;
  trajopt_ifopt::Jacobian hessian(2, 2);
  hessian.setIdentity();
  solver.init(2, 2);
  solver.updateHessianMatrix(hessian);
  solver.updateGradient(g);
  solver.updateLinearConstraintsMatrix(A);
  solver.updateBounds(l, u);
  ASSERT_TRUE(solver.solve());

  const Eigen::Vector2d g2(-4.1, -3.9);
  solver.updateGradient(g2);
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.getSolution().isApprox(referenceSolution(g2, A, l, u), kActiveSetTol));
}

TEST(PIQPSolverUnit, ActiveSetWithNoBindingRows)  // NOLINT
{
  // The unconstrained minimum is feasible: the prediction holds no row, and the KKT system is P alone
  PIQPSolver solver;
  solver.active_set_prediction = true;
  const Eigen::Vector4d g(0.1, -0.1, 0.05, 0.0);
  Eigen::VectorXd l = activeSetLower();
  Eigen::VectorXd u = activeSetUpper();
  l[0] = -kInf;  // drop the equality so that nothing binds
  u[0] = kInf;
  setUpActiveSetQP(solver, g);
  solver.updateBounds(l, u);
  ASSERT_TRUE(solver.solve());

  solver.updateGradient(g * 2.0);
  ASSERT_TRUE(solver.solve());
  EXPECT_TRUE(solver.usedActiveSet());
  EXPECT_TRUE(solver.getSolution().isApprox(-g, kActiveSetTol));  // minimizer of x'x + 2 g'x
}

TEST(PIQPSolverUnit, ActiveSetSkippedWithDerivatives)  // NOLINT
{
  // PIQP's derivatives describe its own last solve, so the KKT solve must not replace it
  PIQPSolver solver;
  solver.active_set_prediction = true;
  solver.settings.enable_derivatives = true;
  setUpActiveSetQP(solver, kGradientA);
  ASSERT_TRUE(solver.solve());
  solver.updateGradient(kGradientA * 1.01);
  ASSERT_TRUE(solver.solve());
  EXPECT_FALSE(solver.usedActiveSet());
}

TEST(PIQPSolverUnit, ActiveSetClearedByInit)  // NOLINT
{
  PIQPSolver solver;
  solver.active_set_prediction = true;
  setUpActiveSetQP(solver, kGradientA);
  ASSERT_TRUE(solver.solve());

  // A problem of another size: no prediction carries over
  ASSERT_TRUE(solveSumBoundedQP(solver));
  EXPECT_FALSE(solver.usedActiveSet());
}
